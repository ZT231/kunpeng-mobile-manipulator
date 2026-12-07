/**
 * servo_bus.c  —  幻尔总线舵机驱动 + 温度轮询/阈值保护
 * 配套 servo_bus.h；STM32F407VET6 + HAL + FreeRTOS
 *
 * 协议（LX-224 手册核对）：
 *   0x55 0x55 | ID | LEN | CMD | PARAM... | CHK
 *   LEN = 3 + 参数个数；CHK = ~(ID+LEN+CMD+PARAM...) 逐字节累加取反
 *   115200 8N1，半双工单线
 *
 * 【上板顺序】
 *   1) SB_Init(&h);
 *   2) SB_DumpRaw(&h, 0);        // 抓原始字节，确认帧长/校验对得上
 *   3) SB_ScanIDs(ids, 6);       // 二手件先查 ID 冲突
 *   4) SB_SelfTest(&h, 30000);   // 30s 空载建温度基线
 *   5) 10ms 任务里 SB_Tick10ms(&h)
 *
 * 【温度策略】（2026-12-02 起 70 才开始降档）
 *   <70℃ 100% / 70~74℃ 70% / 75~79℃ 40% / ≥80℃ 锁停
 *   回差：WARN 退到 65℃、HOT 退到 70℃；锁停后回落 <55℃ 且保持 30s 才能 SB_ClearFault() 复位
 *
 * 【位置安全（J1 HTS-35H 实测）】
 *   无机械限位：0~1000=240° 控制行程；1000~1200 越程余量（真实读数，实测最高 1198）；
 *   越过 ~1200 是轨道缺口，回读变负数（0xFFFF=-1）。驱动层：
 *     命令目标钳到 10~990（SB_POS_SAFE_MIN/MAX）；J3 另按 SB_J3_POS_MAX=940 收紧，J4 另按 SB_J4_POS_MIN=100 收紧。
 *     回读按有符号 16 位解析，0~1200 可信，负数（缺口）作废、保持上一有效值，
 *     在线状态不受影响（有应答就是在线，缺口不算掉线）。
 *
 * 【单侧逼近背隙补偿（J5 HTS-20H 实测背隙 3.6°=15 单位）】
 *   该单轴舵机换向到位会差约 15 单位（从下逼近 492、从上逼近 506）。
 *   SB_MovePos 对开启补偿的关节做两段式：先越过目标 24 单位，再反向慢速逼近，
 *   保证每次都从同一侧啮合，回差被吃掉。越过量必须 > 背隙，否则齿轮翻不到另一侧。
 *   补偿是阻塞两段式，只在单关节 SB_MovePos 生效；SB_MoveAll 走原路径不补偿，
 *   避免破坏多轴同步（J5 要精确到位时单独调 SB_MovePos）。
 */
#include "servo_bus.h"
#include <stdio.h>
#include <string.h>

/* ================= 内部状态 ================= */
#define SB_TX_TIMEOUT_MS   5U
#define SB_RX_TIMEOUT_MS   30U   /* 与 servo_check.py 的 read 超时一致；舵机应答+总线回程留足余量 */
#define SB_FRAME_MAX       16U

static UART_HandleTypeDef *s_uart = NULL;
static GPIO_TypeDef       *s_de_port = NULL;
static uint16_t            s_de_pin = 0U;
static void              (*s_hook)(const char *line) = NULL;
static uint8_t             s_scale = SB_SCALE_NORMAL;
static osMutexId_t         s_bus_lock = NULL;   /* 总线互斥锁，见 SB_SetBusLock */

/* 中止探针：由 arm_robot.c 注册（判断「当前运动是否已被 $ARM,STOP 作废」）。
 * 只有 J5 两段式的长等待会查它；NULL 时行为与旧版完全一致（不引入回归）。
 * 🔴 它必须是「纯读、不阻塞、不取锁」的小函数：会被 10ms 一次地从忙等循环里调用。 */
static uint8_t           (*s_abort_probe)(void) = NULL;

/* ================= 底层 ================= */

static void sb_de_tx(void)
{
#if !SB_USE_HW_HALFDUPLEX
    if (s_de_port) HAL_GPIO_WritePin(s_de_port, s_de_pin, GPIO_PIN_SET);
#endif
}

static void sb_de_rx(void)
{
#if !SB_USE_HW_HALFDUPLEX
    if (s_de_port) HAL_GPIO_WritePin(s_de_port, s_de_pin, GPIO_PIN_RESET);
#endif
}

#if SB_CHK_MODE != SB_CHK_NONE
/* 幻尔默认：从 ID 开始逐字节累加，然后取反（按字节） */
static uint8_t sb_chk(const uint8_t *buf, uint8_t n)
{
    uint8_t i, s = 0U;
    for (i = 0U; i < n; i++) { s = (uint8_t)(s + buf[i]); }
    return (uint8_t)(~s);
}
#endif

/* 组帧发送（**不加锁**）：LEN = 3 + plen。
 * 🔴 只有 sb_send / sb_query 在**持有总线锁**时调用它：舵机总线是半双工单总线，
 *    「谁发谁收」，发到一半被别的任务插一帧，就会把舵机的回包冲掉。
 * 换向余量只在有 DE 方向脚（裸 RS485 收发器）时才做 —— 接 Waveshare 转接板不需要，
 * 而白等那 1ms 正好会把紧跟其后的舵机回包整段吞掉（见函数内注释）。 */
static int sb_send_nl(uint8_t id, uint8_t cmd, const uint8_t *par, uint8_t plen)
{
    uint8_t f[SB_FRAME_MAX];
    uint8_t n = 0U, i, lenv;
    HAL_StatusTypeDef st;

    if (!s_uart || !s_uart->Instance) return SB_ERR_PARAM;
    if ((uint16_t)plen + 6U > SB_FRAME_MAX) return SB_ERR_PARAM;

    lenv = (uint8_t)(plen + 3U);

    f[n++] = SB_HEAD0;
    f[n++] = SB_HEAD1;
    f[n++] = id;
    f[n++] = lenv;
    f[n++] = cmd;
    for (i = 0U; i < plen; i++) { f[n++] = par[i]; }
#if SB_CHK_MODE != SB_CHK_NONE
    f[n] = sb_chk(&f[2], lenv);
    n++;
#endif

    sb_de_tx();
    /* 发之前先把 RX 侧可能残留的字节清空：上一次超时的残字节若留到这次，
       会被当成帧头，把整帧解析带偏（表现为偶发 ERR,6、重发又好）。
       必须循环清 —— 只读一个字节的话，残留 8 字节时还剩 7 个照样能骗过状态机；
       guard 限次是防 RX 线被一直拉低时这里死转。 */
    {
        USART_TypeDef *ures = s_uart->Instance;
        uint8_t guard = 0U;
        while (((ures->SR & USART_SR_RXNE) != 0U) && (guard < 16U)) {
            (void)ures->DR;
            guard++;
        }
        if ((ures->SR & USART_SR_ORE) != 0U) { (void)ures->DR; }
    }

    st = HAL_UART_Transmit(s_uart, f, n, SB_TX_TIMEOUT_MS);
    sb_de_rx();

#if !SB_USE_HW_HALFDUPLEX
    /* 🔴 换向余量只对裸 RS485 收发器成立（DE 由 GPIO 控制，切回接收要时间）。
       接 Waveshare 转接板时 s_de_port = NULL，这里的 HAL_Delay(1) 纯粹是在给回包挖坑：
       转接板 + 舵机的完整回包约 0.7~2ms 内就到齐，正好整段落进这 1ms 的无人值守窗口，
       DR 只留得下第一个字节（0x55），其余 7 个被 ORE 溢出冲掉。
       2026-11-28 $ARM,RAW 实测正是 n=1、内容 55 —— 只收到帧头第一个字节。 */
    if (s_de_port) HAL_Delay(1);
#endif

    return (st == HAL_OK) ? SB_OK : SB_ERR_TX;
}

/* 单帧发送（自带锁）：移动类命令用（发完就完，不需要等回包）。 */
static int sb_send(uint8_t id, uint8_t cmd, const uint8_t *par, uint8_t plen)
{
    int r;

    if (s_bus_lock) (void)osMutexAcquire(s_bus_lock, osWaitForever);
    r = sb_send_nl(id, cmd, par, plen);
    if (s_bus_lock) (void)osMutexRelease(s_bus_lock);
    return r;
}

/* 收响应（**不加锁**）：参数个数 = LEN - 3。整段接收状态机由调用者持锁执行（sb_query）。 */
static int sb_recv_nl(uint8_t want_id, uint8_t want_cmd,
                      uint8_t *data, uint8_t data_max, uint8_t *data_len)
{
    uint8_t st = 0U;               /* 0=找帧头1 1=找帧头2 2=ID 3=LEN 4=CMD 5=DATA 6=CHK */
    uint8_t id = 0U, lenv = 0U, cmd = 0U, got = 0U, par = 0U;
    uint8_t sum = 0U, chk = 0U;
    uint32_t t0;
    USART_TypeDef *u;
    int result = SB_ERR_RX;

    if (!s_uart || !s_uart->Instance) return SB_ERR_PARAM;
    u = s_uart->Instance;

    t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < SB_RX_TIMEOUT_MS) {
        uint8_t c;

        /* 🔴 必须直接轮询 SR/DR，不能调 HAL_UART_Receive(s_uart,&c,1U,1U)：
           115200 下字节间隔只有 8.68µs，而 HAL 阻塞读每收 1 个字节都要走一遍
           __HAL_LOCK → 关 RXNEIE/PEIE/EIE → 置 BUSY_RX → 等标志 → UART_EndRxTransfer 复位
           的完整流程，开销逼近甚至超过字节间隔；这期间后一个字节已经到达、DR 没被读走，
           直接 ORE 溢出丢掉 —— 即使躲过换向窗口，逐字节读也会把 8 字节的帧读成 1~2 字节。
           寄存器直读只有几条指令，能稳定跟上连续 8 字节。
           2026-11-28 实测：HAL 版只收到 n=1（0x55），换成寄存器直读后 8 字节全收。 */
        if ((u->SR & USART_SR_RXNE) != 0U) {
            c = (uint8_t)u->DR;        /* 读 SR 之后再读 DR，RXNE 与 ORE 一并清掉 */
        } else {
            if ((u->SR & USART_SR_ORE) != 0U) { (void)u->DR; }  /* 单独 ORE 也必须读 DR 清除，否则 RXNE 永不再置位 */
            continue;
        }

        switch (st) {
        case 0U:
            if (c == SB_HEAD0) st = 1U;
            break;
        case 1U:
            if (c == SB_HEAD1)      st = 2U;
            else if (c == SB_HEAD0) st = 1U;
            else                    st = 0U;
            break;
        case 2U:
            id = c; sum = c; st = 3U;
            break;
        case 3U:
            lenv = c;
            if (lenv < 3U || lenv > 12U) {
                st = 0U; id = 0U; lenv = 0U; cmd = 0U; got = 0U; par = 0U; sum = 0U;
                break;
            }
            sum = (uint8_t)(sum + c);
            par = (uint8_t)(lenv - 3U);
            st = 4U;
            break;
        case 4U:
            cmd = c;
            sum = (uint8_t)(sum + c);
            got = 0U;
            st = (par == 0U) ? 6U : 5U;
            break;
        case 5U:
            if (data && got < data_max) data[got] = c;
            got++;
            sum = (uint8_t)(sum + c);
            if (got >= par) st = 6U;
            break;
        case 6U:
            chk = c;
#if SB_CHK_MODE != SB_CHK_NONE
        {
            uint8_t calc = (uint8_t)(~(uint8_t)sum);
            if (chk != calc) {
                st = 0U; id = 0U; lenv = 0U; cmd = 0U; got = 0U; par = 0U; sum = 0U;
                break;
            }
        }
#endif
            if (data_len) *data_len = got;
            /* got>0：读类命令的回包必带数据。转接板半双工总线会把本地 TX 回显到 RX，
               回显帧与命令帧同 ID 同 CMD 但 LEN=3（无数据），必须跳过、继续等真回包。 */
            if (id == want_id && cmd == want_cmd && got > 0U) { result = SB_OK; }
            st = 0U; id = 0U; lenv = 0U; cmd = 0U; got = 0U; par = 0U; sum = 0U;
            break;
        default:
            st = 0U;
            break;
        }

        if (result == SB_OK) break;
    }

    return result;
}

/* 一问一答：**整段事务只加一次锁**（组帧发送 + 等回包 + 换向都在锁内）。
 * 🔴 以前是 sb_send() 加锁、放开、再 sb_recv() 加锁 —— 两次加锁之间有空档，
 *    ArmTask 的轮询/别的任务刚好能挤进去发一帧，把本命令的回包顶掉。
 *    症状就是「偶发 ERR,6，重发又好」，最容易在 $ARM,READ 六轴连读那 180ms 里撞上。 */
static int sb_query(uint8_t id, uint8_t cmd,
                    const uint8_t *par, uint8_t plen,
                    uint8_t *data, uint8_t data_max, uint8_t *data_len)
{
    int r;

    if (s_bus_lock) (void)osMutexAcquire(s_bus_lock, osWaitForever);
    r = sb_send_nl(id, cmd, par, plen);
    if (r == SB_OK) r = sb_recv_nl(id, cmd, data, data_max, data_len);
    if (s_bus_lock) (void)osMutexRelease(s_bus_lock);
    return r;
}

/* ---- 位置解析与有效性（无机械限位机种的死区防护） ---- */

/* 位置按有符号 16 位解释：0xFFFF 就是 -1（舵机转进轨道缺口后的回读） */
static int16_t sb_parse_pos16(const uint8_t *d)
{
    return (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
}

/* 回读有效性：0~1200 是真实读数（0~1000 控制行程、1000~1200 越程余量）；
   负值 = 轨道缺口（死区），作废、保持上一有效值 */
static int sb_pos_valid(int16_t p)
{
    return (p >= 0 && p <= (int16_t)SB_POS_READ_MAX);
}

/* ================= 降速折算 ================= */
static uint16_t sb_scale_time(uint16_t time_ms)
{
    uint32_t v;
    if (s_scale == SB_SCALE_HOLD) return 0xFFFFU;
    if (time_ms == 0U)            return 0U;
    v = ((uint32_t)time_ms * 100U) / (uint32_t)s_scale;
    return (v > 60000U) ? (uint16_t)60000U : (uint16_t)v;
}

/* ================= 上报 ================= */
static void sb_report(const SB_Handle *h)
{
    char buf[96];
    if (!s_hook) return;
    (void)snprintf(buf, sizeof(buf),
                   "$EVT,BUS,ST=%u,T=%u,%u,%u,%u,%u,%u,V=%u",
                   (unsigned)h->st,
                   (unsigned)h->j[0].temp, (unsigned)h->j[1].temp,
                   (unsigned)h->j[2].temp, (unsigned)h->j[3].temp,
                   (unsigned)h->j[4].temp, (unsigned)h->j[5].temp,
                   (unsigned)h->j[0].vin_mv);
    s_hook(buf);
}

/* ================= 轮询 ================= */
static void sb_poll_once(SB_Handle *h, uint8_t read_vin)
{
    uint8_t i;
    for (i = 0U; i < SB_JOINT_NUM; i++) {
        SB_Joint *j = &h->j[i];
        uint8_t d[4], len = 0U;

        /* 位置：CMD 28，返回 2 字节；按有符号解析，负值（轨道缺口）作废 */
        len = 0U;
        if (sb_query(j->id, SB_CMD_POS_READ, NULL, 0U, d, sizeof(d), &len) == SB_OK && len >= 2U) {
            int16_t p = sb_parse_pos16(d);
            j->online = 1U;             /* 有应答就是在线，缺口不算掉线 */
            if (sb_pos_valid(p)) {
                j->pos = (uint16_t)p;   /* 无效读数不覆盖，保持上一有效值 */
                j->err_cnt = 0U;
            }
        } else if (j->err_cnt < 250U) {
            j->err_cnt++;
            if (j->err_cnt >= SB_ERR_MAX) { j->online = 0U; }
        }

        /* 温度：CMD 26，返回 1 字节 ℃ */
        len = 0U;
        if (sb_query(j->id, SB_CMD_TEMP_READ, NULL, 0U, d, sizeof(d), &len) == SB_OK && len >= 1U) {
            j->temp = d[0];
            j->online = 1U;
            if (j->temp > j->peak_temp) j->peak_temp = j->temp;
        }

        /* 电压：CMD 27，返回 2 字节 mV */
        if (read_vin) {
            len = 0U;
            if (sb_query(j->id, SB_CMD_VIN_READ, NULL, 0U, d, sizeof(d), &len) == SB_OK && len >= 2U) {
                j->vin_mv = (uint16_t)(d[0] | ((uint16_t)d[1] << 8));
            }
        }
    }
}

/* ================= 温度状态机 ================= */
static void sb_temp_fsm(SB_Handle *h)
{
    uint8_t i, mx = 0U, any_online = 0U;

    for (i = 0U; i < SB_JOINT_NUM; i++) {
        if (h->j[i].online) {
            any_online = 1U;
            if (h->j[i].temp > mx) mx = h->j[i].temp;
        }
    }
    if (!any_online) return;       /* 全掉线：保持档位，让上层报错 */

    switch (h->st) {
    case SB_TEMP_NORMAL:
        if (mx >= SB_T_FAULT)           h->st = SB_TEMP_FAULT;
        else if (mx >= SB_T_HOT)        h->st = SB_TEMP_HOT;
        else if (mx >= SB_T_NORMAL_MAX) h->st = SB_TEMP_WARN;
        break;
    case SB_TEMP_WARN:
        if (mx >= SB_T_FAULT)          h->st = SB_TEMP_FAULT;
        else if (mx >= SB_T_HOT)       h->st = SB_TEMP_HOT;
        else if (mx < SB_T_WARN_EXIT)  h->st = SB_TEMP_NORMAL;
        break;
    case SB_TEMP_HOT:
        if (mx >= SB_T_FAULT)               h->st = SB_TEMP_FAULT;
        else if (mx < SB_T_HOT_EXIT)        h->st = SB_TEMP_WARN;
        break;
    case SB_TEMP_FAULT:
        if (mx < SB_T_RECOVER) {
            if (h->cool_ms < 600000U) h->cool_ms += SB_POLL_PERIOD_MS;
        } else {
            h->cool_ms = 0U;
        }
        break;
    default:
        h->st = SB_TEMP_NORMAL;
        break;
    }

    switch (h->st) {
    case SB_TEMP_NORMAL: s_scale = SB_SCALE_NORMAL; h->fault = 0U; break;
    case SB_TEMP_WARN:   s_scale = SB_SCALE_WARN;   h->fault = 0U; break;
    case SB_TEMP_HOT:    s_scale = SB_SCALE_HOT;    h->fault = 0U; break;
    case SB_TEMP_FAULT:  s_scale = SB_SCALE_HOLD;   h->fault = 1U; break;
    default:             s_scale = SB_SCALE_NORMAL; h->fault = 0U; break;
    }
    h->speed_scale = s_scale;
}

/* ================= 对外 ================= */

/* 主动上报钩子：传进来的行**自带 '$'、且不带 *CK**，一律以 "$EVT,BUS,..." / "$EVT,DBG,..." 开头。
 * 🔴 为什么强制 EVT 前缀：协议 v2 规定「链路上的行只有三类 —— OK...（成功应答）、
 *    ERR,<code>,<回显>（失败应答）、EVT,...（主动上报）」。上报若是 BUS,~/DBG,~ 这种
 *    普通 token，主机的宽松匹配（未登记命令一律认）就会把一条温度上报当成自己命令的应答。
 *    加 EVT 前缀后，任何主机都能一眼判定「这不是应答、不许认领」。
 * 🔴 钩子的写法要求：**原样写串口**（HAL_UART_Transmit 到 proto 注册的口，或走独立的打印通道）。
 *    绝不能把这条线交给 proto_send_frame —— 那会给它再加一个 '$' 和 *CK，变成 "$$EVT,..."，
 *    主机的 '$' 重同步会把前半截切出来，行就废了。本工程默认不注册钩子（s_hook==NULL
 *    时上报直接返回），所以现在链路上不会出现 EVT 行；要接温度遥测时按上面两条写。 */
void SB_SetReportHook(void (*fn)(const char *line))
{
    s_hook = fn;
}

void SB_SetBusLock(osMutexId_t lock)
{
    s_bus_lock = lock;
}

void SB_SetAbortProbe(uint8_t (*fn)(void))
{
    s_abort_probe = fn;   /* 纯函数指针赋值，调度器启动前调用也安全 */
}

void SB_Init(SB_Handle *h)
{
    uint8_t i;
    static const uint16_t home[SB_JOINT_NUM] = SB_HOME_POS_LIST;

    if (!h) return;
    memset(h, 0, sizeof(SB_Handle));

    s_uart = &SB_UART_HANDLE;
    s_de_port = SB_DE_PORT;
    s_de_pin = SB_DE_PIN;
    s_scale = SB_SCALE_NORMAL;
    sb_de_rx();

    for (i = 0U; i < SB_JOINT_NUM; i++) {
        h->j[i].id = (uint8_t)(i + 1U);
        h->j[i].pos_min = SB_POS_SAFE_MIN;   /* 通用安全限位 10~990 */
        h->j[i].pos_max = SB_POS_SAFE_MAX;   /* 新结构到货后按实测再收紧 */
        h->j[i].target = home[i];            /* 上电目标 = 六轴零位 */
        h->j[i].pos = home[i];
        h->j[i].bl_en = 0U;
        h->j[i].bl_dir = 1;
    }
    /* J3 小臂：2026-12-04 实测前伸堵转，上限从通用 990 收到 940（零位 289 起余 651 单位≈156.2°） */
    h->j[2].pos_max = SB_J3_POS_MAX;

    /* J4 腕俯仰：支架结构在 <90 时堵转，2026-12-03 实测把下限收到 100 */
    h->j[3].pos_min = SB_J4_POS_MIN;

    /* J6 夹爪：300=全张 / 681=全闭（2026-12-01 换齿位后实测软限位），盖掉上面的通用 10~990 */
    h->j[5].pos_min = SB_J6_POS_MIN;
    h->j[5].pos_max = SB_J6_POS_MAX;

    /* J5(index 4) 用 HTS-20H，实测背隙 3.6°(15 单位)，默认开启单侧逼近补偿 */
    h->j[4].bl_en = 1U;
    h->j[4].bl_dir = 1;
    h->st = SB_TEMP_NORMAL;
    h->speed_scale = SB_SCALE_NORMAL;
}

int SB_ReadPos(SB_Handle *h, uint8_t joint, uint16_t *pos)
{
    uint8_t d[4], len = 0U;
    int16_t p;
    if (!h || joint >= SB_JOINT_NUM || !pos) return SB_ERR_PARAM;
    if (sb_query(h->j[joint].id, SB_CMD_POS_READ, NULL, 0U, d, sizeof(d), &len) != SB_OK || len < 2U)
        return SB_ERR_RX;
    p = sb_parse_pos16(d);
    if (!sb_pos_valid(p))
        return SB_ERR_POS_RANGE;    /* 死区读数：不覆盖 *pos，也不更新档案 */
    *pos = (uint16_t)p;
    h->j[joint].pos = *pos;
    return SB_OK;
}

int SB_ReadTemp(SB_Handle *h, uint8_t joint, uint8_t *temp)
{
    uint8_t d[4], len = 0U;
    if (!h || joint >= SB_JOINT_NUM || !temp) return SB_ERR_PARAM;
    if (sb_query(h->j[joint].id, SB_CMD_TEMP_READ, NULL, 0U, d, sizeof(d), &len) != SB_OK || len < 1U)
        return SB_ERR_RX;
    *temp = d[0];
    h->j[joint].temp = *temp;
    if (*temp > h->j[joint].peak_temp) h->j[joint].peak_temp = *temp;
    return SB_OK;
}

int SB_ReadVin(SB_Handle *h, uint8_t joint, uint16_t *vin_mv)
{
    uint8_t d[4], len = 0U;
    if (!h || joint >= SB_JOINT_NUM || !vin_mv) return SB_ERR_PARAM;
    if (sb_query(h->j[joint].id, SB_CMD_VIN_READ, NULL, 0U, d, sizeof(d), &len) != SB_OK || len < 2U)
        return SB_ERR_RX;
    *vin_mv = (uint16_t)(d[0] | ((uint16_t)d[1] << 8));
    h->j[joint].vin_mv = *vin_mv;
    return SB_OK;
}

int SB_ReadID(uint8_t id_on_bus, uint8_t *real_id)
{
    uint8_t d[4], len = 0U;
    if (!real_id) return SB_ERR_PARAM;
    if (sb_query(id_on_bus, SB_CMD_ID_READ, NULL, 0U, d, sizeof(d), &len) != SB_OK || len < 1U)
        return SB_ERR_RX;
    *real_id = d[0];
    return SB_OK;
}

/* 目标钳位（唯一实现）：安全软限位 10~990 优先，再按各轴 pos_min/pos_max（J3=10~940、J4=100~990、J6=300~681）。
   sb_move_raw / SB_MovePos / SB_ClampPos 都走这里，避免三份钳位逻辑各写一遍后跑偏。 */
static uint16_t sb_clamp(const SB_Joint *j, uint16_t pos)
{
    if (pos < SB_POS_SAFE_MIN) pos = SB_POS_SAFE_MIN;
    if (pos > SB_POS_SAFE_MAX) pos = SB_POS_SAFE_MAX;
    if (pos < j->pos_min) pos = j->pos_min;
    if (pos > j->pos_max) pos = j->pos_max;
    return pos;
}

uint16_t SB_ClampPos(const SB_Handle *h, uint8_t joint, uint16_t pos)
{
    if (!h || joint >= SB_JOINT_NUM) return pos;
    return sb_clamp(&h->j[joint], pos);
}

/* 原始单点移动（不含背隙补偿）：软限位钳位 + 降速折算 + 发送 */
static int sb_move_raw(SB_Joint *j, uint16_t pos, uint16_t time_ms)
{
    uint8_t par[4];
    uint16_t t;
    int r;

    /* 安全软限位优先：绝不主动开进电位器死区（0 以下即缺口） */
    pos = sb_clamp(j, pos);

    t = sb_scale_time(time_ms);
    if (t == 0xFFFFU) return SB_ERR_FAULT_LOCK;

    par[0] = (uint8_t)(pos & 0xFFU);
    par[1] = (uint8_t)(pos >> 8);
    par[2] = (uint8_t)(t & 0xFFU);
    par[3] = (uint8_t)(t >> 8);

    r = sb_send(j->id, SB_CMD_MOVE, par, 4U);   /* 移动命令无回包 */
    if (r == SB_OK) {
        j->target = pos;
        if (j->cyc_cnt < 65000U) j->cyc_cnt++;
    }
    return r;
}

int SB_MovePos(SB_Handle *h, uint8_t joint, uint16_t pos, uint16_t time_ms)
{
    SB_Joint *j;
    uint16_t over;
    int r;

    if (!h || joint >= SB_JOINT_NUM) return SB_ERR_PARAM;
    if (h->fault)                    return SB_ERR_FAULT_LOCK;
    j = &h->j[joint];

    /* 🔴 下发前先问一次中止探针：$ARM,STOP 可能正好落在「arm_run_job 检查代数之后、
       真正发帧之前」这一小段窗口里。这里挡住，就一帧都不发 —— 否则第一段越过帧照样会
       把已经停住的舵机再推一次（停了又动）。探针为 NULL（未注入）时行为完全不变。 */
    if (s_abort_probe != NULL && s_abort_probe() != 0U) return SB_ERR_ABORT;

    /* 先钳位目标，保证 overshoot 计算基于合法值（防 uint16 回绕） */
    pos = sb_clamp(j, pos);

    /* 单侧逼近背隙补偿：先越过目标、再反向逼近。
     * 越过量必须 > 背隙（J5 实测 15 单位），否则反向时齿轮翻不到另一侧齿面。 */
    if (j->bl_en) {
        if (j->bl_dir >= 0) {
            /* 从上逼近（最终负向）：先走到目标上方 */
            over = pos + SB_BL_OVERSHOOT;
            if (over > SB_POS_SAFE_MAX) over = SB_POS_SAFE_MAX;
            if (over > j->pos_max) over = j->pos_max;   /* 轴级上限更严时以轴为准（如 J3=940） */
        } else {
            /* 从下逼近（最终正向）：先走到目标下方 */
            over = (pos > SB_BL_OVERSHOOT) ? (uint16_t)(pos - SB_BL_OVERSHOOT) : SB_POS_SAFE_MIN;
            if (over < j->pos_min) over = j->pos_min;   /* 轴级下限更严时以轴为准（如 J4=100） */
            if (over < j->pos_min) over = j->pos_min;   /* 轴级下限更严时以轴为准（如 J4=100） */
        }
        r = sb_move_raw(j, over, time_ms);
        if (r != SB_OK) return r;
        /* 等越过点到位。这里刻意用 HAL_Delay 而不是 osDelay：
         *   · 驱动层不依赖调度器 —— SB_MovePos 可能在调度器启动前被调试代码调用，
         *     那时 osDelay 会落到 osKernelGetState 的断言上直接停板；
         *   · 此刻**不持总线锁**（sb_move_raw 自己收发完就放锁了），
         *     所以协议任务的 $ARM,STOP/READ 期间照样能拿到 USART3；
         *   · 高优先级任务仍能抢占忙等的 ArmTask（tick 由 TIM6 正常走）。
         * 代价只是 Idle 任务这段时间不跑；本工程无 IWDG、无 Idle hook，无实际影响。
         * 业务层的等待（arm_robot.c）一律用 osDelay。
         * 🔴 等待时长必须用折算后的 t_wait，不能直接用 time_ms：过温降速（s_scale<100）时
         *    舵机实际按 time_ms*100/s_scale 分配的时间走完这段，用原始 time_ms 会等不够、
         *    提前发反向逼近帧，J5 会在两帧之间来回蹭、最后不到位。 */
        {
            uint16_t t_wait = sb_scale_time(time_ms);
            uint32_t waited_ms = 0U;
            uint32_t total;

            /* 0xFFFF 表示已锁停（sb_move_raw 里已拦过，这里再判是为了不让它变成 65s 死等） */
            if (t_wait == 0xFFFFU) return SB_ERR_FAULT_LOCK;
            total = (uint32_t)t_wait + SB_BL_SETTLE_MS;

            /* 🔴 切成 10ms 一片，每片查一次中止探针（$ARM,STOP 会让代数变化）。
             * 为什么必须切片：这段时间 ArmTask 是忙等的，若 STOP 已经到、它却等满了
             * 才发第二段，反向逼近帧会把已经停住的 J5 再推一次 —— 典型的「停了又动」。
             * 命中探针就放弃第二段，返回 SB_ERR_ABORT（映射成 4=被中断，不是故障）。 */
            while (waited_ms < total)
            {
                uint32_t step = ((total - waited_ms) > 10U) ? 10U : (total - waited_ms);
                HAL_Delay(step);
                waited_ms += step;
                if (s_abort_probe != NULL && s_abort_probe() != 0U) return SB_ERR_ABORT;
            }
        }
        return sb_move_raw(j, pos, SB_BL_FINAL_MS);  /* 反向慢速逼近目标 */
    }

    return sb_move_raw(j, pos, time_ms);
}

int SB_MoveFast(SB_Handle *h, uint8_t joint, uint16_t pos, uint16_t time_ms)
{
    if (!h || joint >= SB_JOINT_NUM) return SB_ERR_PARAM;
    if (h->fault)                    return SB_ERR_FAULT_LOCK;
    /* 钳位/降速折算都在 sb_move_raw 里；这里刻意不走背隙补偿：
     * 补偿要 HAL_Delay(ms+150) 等越过点到位，拖动跟随 20ms 一帧会被彻底打断。 */
    return sb_move_raw(&h->j[joint], pos, time_ms);
}

int SB_MoveAll(SB_Handle *h, const uint16_t pos[SB_JOINT_NUM], uint16_t time_ms)
{
    uint8_t i;
    int r;
    if (!h || !pos) return SB_ERR_PARAM;
    if (h->fault)   return SB_ERR_FAULT_LOCK;

    /* 半双工总线，逐颗下发；同一 time_ms 让它们尽量同步起停。
     * 不做单侧逼近补偿：补偿是阻塞两段式，插在循环里会破坏多轴同步；
     * J5 要精确到位时单独调 SB_MovePos。
     * 🔴 每颗之前查一次中止探针：$ARM,STOP 落下后，**剩下的轴一帧都不该再收到移动命令**
     *    （否则六轴循环里后几轴会「停了又动」）。命中就返回 SB_ERR_ABORT，
     *    由 arm_robot.c 映射成 ERR,4（被中断），已发出的那几轴由 STOP 的停帧负责停住。
     *    探针为 NULL（未注入）时行为完全不变。 */
    for (i = 0U; i < SB_JOINT_NUM; i++) {
        if (s_abort_probe != NULL && s_abort_probe() != 0U) return SB_ERR_ABORT;
        r = sb_move_raw(&h->j[i], pos[i], time_ms);
        if (r != SB_OK) return r;
    }
    return SB_OK;
}

int SB_MoveStop(SB_Handle *h, uint8_t joint)
{
    if (!h || joint >= SB_JOINT_NUM) return SB_ERR_PARAM;
    return sb_send(h->j[joint].id, SB_CMD_MOVE_STOP, NULL, 0U);
}

/* 力矩卸载/装载（CMD 31 SERVO_LOAD_OR_UNLOAD_WRITE，参数 1 字节：0=卸力 1=上力）。
 *
 * 🔴 用途：手掰标定。舵机带位置环时，手掰会被位置环顶住 —— 输出轴不动、电机持续
 *    大电流，既掰不动也发热，还可能崩齿。卸力之后输出轴自由，CMD 28 位置读取照常，
 *    于是「人手掰到极限 + 程序定时读位置」才成立。
 * 🔴 安全：卸力瞬间重力就把臂拉下来（J2 最狠）。调用方必须先扶住，或让臂处于低位。
 * 🔴 写命令、无回包：返回 SB_OK 只代表帧发出去了，不保证舵机真的卸了。
 *    要确认，用 SB_ReadPos 看手掰时读数会不会跟着变（卸力后一定变）。 */
int SB_SetLoad(SB_Handle *h, uint8_t joint, uint8_t enable)
{
    uint8_t par;
    if (!h || joint >= SB_JOINT_NUM) return SB_ERR_PARAM;
    if (!h->j[joint].online) return SB_ERR_OFFLINE;   /* 离线就别假装发出去了 */
    par = enable ? 1U : 0U;
    return sb_send(h->j[joint].id, SB_CMD_LOAD_UNLOAD, &par, 1U);
}

/* 这里**故意没有** SB_MoveResume：
 * CMD 11 (SERVO_MOVE_START) 只负责「执行 CMD 7 预置的动作」，本工程从不下发 CMD 7，
 * 单独发 CMD 11 是空触发；而且它是写命令、无回包，返回码只能证明「帧发出去了」，
 * 六轴全掉线也会「成功」。停下来的臂要再动，走 arm_robot.c 的 RESUME：用当前位置重新规划轨迹。 */

void SB_Tick10ms(SB_Handle *h)
{
    uint8_t read_vin;

    if (!h) return;
    h->tick_ms += 10U;

    if ((h->tick_ms - h->poll_ms) >= SB_POLL_PERIOD_MS) {
        h->poll_ms = h->tick_ms;
        read_vin = ((h->tick_ms - h->vin_ms) >= SB_VIN_PERIOD_MS) ? 1U : 0U;
        if (read_vin) h->vin_ms = h->tick_ms;

        sb_poll_once(h, read_vin);
        sb_temp_fsm(h);
        sb_report(h);
    }
    /* 一轮约 12~18 帧、阻塞 25~35ms，建议放独立 FreeRTOS 任务，别和电机 PID 挤一起 */
}

SB_TempState SB_GetTempState(const SB_Handle *h)
{
    return h ? h->st : SB_TEMP_FAULT;
}

uint8_t SB_GetSpeedScale(const SB_Handle *h)
{
    return h ? h->speed_scale : SB_SCALE_HOLD;
}

uint8_t SB_GetPeakTemp(const SB_Handle *h, uint8_t joint)
{
    if (!h || joint >= SB_JOINT_NUM) return 0U;
    return h->j[joint].peak_temp;
}

int SB_ClearFault(SB_Handle *h)
{
    uint8_t i;
    if (!h) return SB_ERR_PARAM;
    if (!h->fault) return SB_OK;

    for (i = 0U; i < SB_JOINT_NUM; i++) {
        if (h->j[i].online && h->j[i].temp >= SB_T_RECOVER) return SB_ERR_FAULT_LOCK;
    }
    if (h->cool_ms < SB_T_RECOVER_HOLD_MS) return SB_ERR_FAULT_LOCK;

    h->fault = 0U;
    h->st = SB_TEMP_WARN;          /* 先回 70% 档 */
    h->cool_ms = 0U;
    s_scale = SB_SCALE_WARN;
    h->speed_scale = s_scale;
    return SB_OK;
}

void SB_SelfTest(SB_Handle *h, uint32_t duration_ms)
{
    uint32_t t0;
    uint16_t sum[SB_JOINT_NUM];
    uint8_t  mx[SB_JOINT_NUM];
    uint16_t n = 0U;
    uint8_t  i;

    if (!h) return;
    memset(sum, 0, sizeof(sum));
    memset(mx, 0, sizeof(mx));

    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < duration_ms) {
        for (i = 0U; i < SB_JOINT_NUM; i++) {
            uint8_t t = 0U;
            if (SB_ReadTemp(h, i, &t) == SB_OK) {
                sum[i] = (uint16_t)(sum[i] + t);
                if (t > mx[i]) mx[i] = t;
            }
        }
        n++;
        HAL_Delay(SB_POLL_PERIOD_MS);
    }

    if (n == 0U) n = 1U;
    for (i = 0U; i < SB_JOINT_NUM; i++) {
        h->j[i].base_temp = (uint8_t)(sum[i] / n);
        h->j[i].peak_temp = mx[i];
    }

    if (s_hook) {
        char buf[96];
        (void)snprintf(buf, sizeof(buf),
                       "$EVT,BUS,BOOT,base=%u,%u,%u,%u,%u,%u,peak=%u,%u,%u,%u,%u,%u",
                       (unsigned)h->j[0].base_temp, (unsigned)h->j[1].base_temp,
                       (unsigned)h->j[2].base_temp, (unsigned)h->j[3].base_temp,
                       (unsigned)h->j[4].base_temp, (unsigned)h->j[5].base_temp,
                       (unsigned)mx[0], (unsigned)mx[1], (unsigned)mx[2],
                       (unsigned)mx[3], (unsigned)mx[4], (unsigned)mx[5]);
        s_hook(buf);
    }
}

int SB_ScanIDs(int *ids, uint8_t max_num)
{
    uint8_t id;
    int found = 0;

    if (!ids || max_num == 0U) return 0;
    for (id = 1U; id <= 20U && found < (int)max_num; id++) {
        uint8_t d[4], len = 0U;
        /* 用 ID_READ 而不是 TEMP_READ：发错 ID 时不会有别的舵机代替应答 */
        if (sb_query(id, SB_CMD_ID_READ, NULL, 0U, d, sizeof(d), &len) == SB_OK && len >= 1U) {
            ids[found++] = (int)id;
        }
    }
    return found;
}

int SB_SetID(uint8_t old_id, uint8_t new_id)
{
    uint8_t par = new_id;
    return sb_send(old_id, SB_CMD_ID_WRITE, &par, 1U);
}

int SB_SetBacklash(SB_Handle *h, uint8_t joint, uint8_t enable, int8_t dir)
{
    if (!h || joint >= SB_JOINT_NUM) return SB_ERR_PARAM;
    h->j[joint].bl_en = enable ? 1U : 0U;
    h->j[joint].bl_dir = (dir >= 0) ? 1 : -1;
    return SB_OK;
}

int SB_WriteAngleOffset(uint8_t id, int8_t offset)
{
    uint8_t par;
    if (offset > 125) offset = 125;
    if (offset < -125) offset = -125;
    par = (uint8_t)offset;
    return sb_send(id, SB_CMD_ANGLE_OFFSET_WRITE, &par, 1U);
}

int SB_ReadAngleOffset(uint8_t id, int8_t *offset)
{
    uint8_t d[4], len = 0U;
    if (!offset) return SB_ERR_PARAM;
    if (sb_query(id, SB_CMD_ANGLE_OFFSET_READ, NULL, 0U, d, sizeof(d), &len) != SB_OK || len < 1U)
        return SB_ERR_RX;
    *offset = (int8_t)d[0];
    return SB_OK;
}

int SB_ResetAngleOffset(uint8_t id)
{
    /* 无独立复位命令：写 0 即复位（2026-11-26 实测确认 17=写、19=读） */
    return SB_WriteAngleOffset(id, 0);
}

int SB_WriteTempLimit(uint8_t id, uint8_t temp_c)
{
    uint8_t par;
    /* 写入是掉电保存的，而且舵机的过温动作是「卸力」——臂会直接掉下来。
       协议范围 50~100℃，但**绝不能写到本固件锁停点（SB_T_FAULT=80）及以下**：
       那样内部保护会先于固件接管，在臂还托着重物时撒手。
       🔴 本工程正常运行从不调用本函数（出厂 85℃ 就是我们要的）；保留它只为换用别的舵机时用。 */
    if (temp_c < 50U)  temp_c = 50U;
    if (temp_c > 100U) temp_c = 100U;
    if (temp_c <= SB_T_FAULT) return SB_ERR_PARAM;
    par = temp_c;
    return sb_send(id, SB_CMD_TEMP_LIMIT_WRITE, &par, 1U);
}

int SB_WriteAngleLimit(uint8_t id, uint16_t min_pos, uint16_t max_pos)
{
    uint8_t par[4];
    /* 写入是掉电保存的，钳到安全限位，防止把死区写进舵机内部 */
    if (min_pos < SB_POS_SAFE_MIN) min_pos = SB_POS_SAFE_MIN;
    if (max_pos > SB_POS_SAFE_MAX) max_pos = SB_POS_SAFE_MAX;
    if (min_pos > max_pos) return SB_ERR_PARAM;
    par[0] = (uint8_t)(min_pos & 0xFFU);
    par[1] = (uint8_t)(min_pos >> 8);
    par[2] = (uint8_t)(max_pos & 0xFFU);
    par[3] = (uint8_t)(max_pos >> 8);
    return sb_send(id, SB_CMD_ANGLE_LIMIT_WRITE, par, 4U);
}

int SB_WriteVinLimit(uint8_t id, uint16_t min_mv, uint16_t max_mv)
{
    uint8_t par[4];
    if (min_mv > max_mv) return SB_ERR_PARAM;
    par[0] = (uint8_t)(min_mv & 0xFFU);
    par[1] = (uint8_t)(min_mv >> 8);
    par[2] = (uint8_t)(max_mv & 0xFFU);
    par[3] = (uint8_t)(max_mv >> 8);
    return sb_send(id, SB_CMD_VIN_LIMIT_WRITE, par, 4U);
}

int SB_Sniff(SB_Handle *h, uint8_t joint, uint16_t window_ms,
             uint8_t *buf, uint8_t buf_max, uint8_t *got)
{
    uint8_t id;
    uint32_t t0;
    USART_TypeDef *u;
    int r;

    if (!h || joint >= SB_JOINT_NUM) return SB_ERR_PARAM;
    if (!buf || !got || buf_max == 0U) return SB_ERR_PARAM;
    if (!s_uart || !s_uart->Instance) return SB_ERR_PARAM;   /* 串口还没初始化就直接读寄存器 = 空指针 */
    id = h->j[joint].id;
    *got = 0U;

    /* 整段事务持锁：发帧和收字节必须在同一个窗口里，中间被 ArmTask 的轮询插一帧，
       收到的就成了别人的回包/回显，结论就假了。 */
    if (s_bus_lock) (void)osMutexAcquire(s_bus_lock, osWaitForever);
    r = sb_send_nl(id, SB_CMD_POS_READ, NULL, 0U);   /* 发 CMD28 触发这一轴回包 */
    if (r == SB_OK) {
        u = s_uart->Instance;
        t0 = HAL_GetTick();
        while ((HAL_GetTick() - t0) < window_ms && *got < buf_max) {
            /* 🔴 这里刻意不走 sb_recv_nl 的帧状态机：不过滤帧头、不校验 CHK、不比对 ID。
               目的只有一个 —— 把 RX 引脚上真实出现的字节，一个不落地搬到上层。
               「有没有字节」和「字节对不对」是两个不同的问题，ERR,6 把它们混成了一个。
               同样必须寄存器直读（理由见 sb_recv_nl）：用 HAL 逐字节读本身就丢字节，
               拿它当探针会把「探针太慢」误判成「线上没数据」。 */
            if ((u->SR & USART_SR_RXNE) != 0U) {
                buf[(*got)++] = (uint8_t)u->DR;
            } else if ((u->SR & USART_SR_ORE) != 0U) {
                (void)u->DR;
            }
        }
    }
    if (s_bus_lock) (void)osMutexRelease(s_bus_lock);
    return r;
}

int SB_DumpRaw(SB_Handle *h, uint8_t joint)
{
    uint8_t id, d[4], len = 0U;
    uint32_t t0;
    char line[64];
    int n;

    if (!h || joint >= SB_JOINT_NUM) return SB_ERR_PARAM;
    if (!s_uart || !s_uart->Instance) return SB_ERR_PARAM;   /* 串口没初始化就进寄存器轮询 = 空指针 */
    id = h->j[joint].id;

    n = sb_send(id, SB_CMD_POS_READ, NULL, 0U);
    if (s_hook) {
        (void)snprintf(line, sizeof(line), "$EVT,DBG,TX id=%u cmd=%u,%d", (unsigned)id,
                       (unsigned)SB_CMD_POS_READ, n);
        s_hook(line);
    }

    /* 20ms 内把收到的每个字节按十六进制打出来，对照手册逐字节比。
       同样寄存器直读：HAL 逐字节读本身就跟不上 115200，会把「读得慢」当成「线上没字节」。 */
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 20U) {
        USART_TypeDef *u = s_uart->Instance;
        if ((u->SR & USART_SR_RXNE) != 0U) {
            uint8_t c = (uint8_t)u->DR;
            if (s_hook) {
                (void)snprintf(line, sizeof(line), "$EVT,DBG,RX 0x%02X", (unsigned)c);
                s_hook(line);
            }
        } else if ((u->SR & USART_SR_ORE) != 0U) {
            (void)u->DR;
        }
    }

    len = 0U;
    if (sb_query(id, SB_CMD_POS_READ, NULL, 0U, d, sizeof(d), &len) == SB_OK) {
        int16_t p = (len >= 2U) ? sb_parse_pos16(d) : 0;
        if (s_hook) {
            (void)snprintf(line, sizeof(line), "$EVT,DBG,OK id=%u n=%u pos=%d%s",
                           (unsigned)id, (unsigned)len, (int)p,
                           sb_pos_valid(p) ? "" : " (DEADZONE)");
            s_hook(line);
        }
        return sb_pos_valid(p) ? SB_OK : SB_ERR_POS_RANGE;
    }
    return SB_ERR_RX;
}
