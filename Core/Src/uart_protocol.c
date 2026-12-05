#include "uart_protocol.h"
#include "chassis.h"
#include "arm_robot.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>

/* print_lock 定义于 freertos.c：任务层共享，保护 huart1 上的 printf/响应发送互斥，
 * 避免 PrintTask 周期打印与 ProtocolTask 发送响应帧按字符交错。 */
extern osMutexId_t print_lock;

/*
 * UART 指令协议（v2）
 *
 * 帧格式（两种等价写法，二选一）：
 *   A) 严格模式：$<CMD>[,<ARG>...]*<CK><CR><LF>
 *      CK 为 CMD 字段（$ 与 * 之间）所有字节的 XOR，2 位大写十六进制。
 *   B) 免校验模式：$<CMD>[,<ARG>...]<CR><LF>
 *      整帧不含 '*' 即视为免校验，直接执行（供串口助手手工敲命令，免去手算 XOR）。
 *      ⚠ 免校验帧必须带回车换行才判帧结束，否则不响应；也失去传输错误检测能力。
 *      带 '*' 的帧仍按 A) 严格校验，两种写法并存、互不影响。
 *
 * 回帧归属（v2 的核心，v1 没有这条）：
 *   一条链路上可能同时有多个控制源（网页 / 语音网关 / 串口助手 / ESP32）。
 *   回帧必须能唯一归属到「哪条命令」，否则别人命令的失败会被当成自己的结果 ——
 *   典型后果：臂正在正常运动，网页却显示「被中断」。
 *   因此：
 *     · $OK[,<数据>]        成功；带数据的 OK 用子命令名做标识（OK,ARM,J,… / OK,POS,… / OK,ODOM,…）
 *     · $ERR,<code>,<命令原文>  失败，并把请求原文回显出来；主机按「回显 == 我发的」认领
 *       （原文里的 '$'、'*'、不可打印字符会被剔除，长度按帧预算截断）
 *     · $EVT,...            主动上报（温度/调试），**永不是应答**，任何主机都不得把它当命令结果
 *
 * 请求示例：
 *   $PING*XX\r\n                     或 $PING\r\n
 *   $CAR,VEL,0.2,0,0*XX\r\n          (底盘前进 0.2m/s，500ms 心跳式)
 *   $CAR,VEL,0.2,0,0,800*XX\r\n      (前进 0.2m/s，800ms 后自动停)
 *   $CAR,STOP*XX\r\n                或 $CAR,STOP\r\n
 *   $CAR,ODOM*XX\r\n                 (回 $OK,ODOM,x_mm,y_mm,yaw_deg,online*XX)
 *   $CAR,RESET*XX\r\n
 *   $CAR,RAW,10,0,0,0*XX\r\n     (开环 10% 只转 A 轮，台架逐轮核对转向/接线；500ms 自动收油)
 *   $CAR,WHEEL*XX\r\n                (回 $OK,WHEEL,tA,sA,dA,...,tD,sD,dD*XX，单位 mm/s、‰)
 *   $CAR,ENC*XX\r\n                  (回 $OK,ENC,a,b,c,d*XX，原始累计计数，标定 3960 用)
 *   $CAR,GAIN,700,900,0*XX\r\n       (在线改 KP/KI/KD，不写 Flash)
 *   $CAR,CLRFAULT*XX\r\n             (清堵转故障并重新使能 STBY)
 *   $ARM,POS,475,514,289,677,465,681*XX\r\n   (六轴同步到零位，位置单位 0~1000；J3/J4/J5/J6 为 2026-12-01 第二次换齿位后零位)
 *   $ARM,J,5,500,800*XX\r\n          (只动 J5 到 500，800ms；J5 自动走背隙补偿)
 *   $ARM,JD,5,500*XX\r\n             (拖动跟随：只登记目标立即回 OK,ARM,JD,5,500，不验证；
 *                                    固件 20ms 一帧、限速 400 单位/s 跟过去，供网页滑杆)
 *   $ARM,HOME*XX\r\n                 (六轴回零位)
 *   $ARM,READ*XX\r\n                 (回 $OK,POS,p1..p6)
 *   $ARM,TEMP*XX\r\n                 (回 $OK,TEMP,t1..t6，℃)
 *   $ARM,VIN*XX\r\n                  (回 $OK,VIN,v1..v6，mV；夹爪堵转时会被拉低)
 *   $ARM,RAW,3,200*XX\r\n            (回 $OK,RAW,id=,n=,tx=,<hex>：窗口内 RX 上的原始字节，排障用)
 *   $ARM,SOFF,3*XX\r\n               (读 J3 舵机内部角度偏差，回 $OK,SOFF,3,<偏差>)
 *   $ARM,SOFF,3,-125*XX\r\n          (写 J3 角度偏差 -125~125，掉电保存，改完须同步 HOME_POS_LIST 与 pos_zero)
 *   $ARM,STOP*XX\r\n                 (六轴原地停，回 $OK,ARM,STOP；**不是**可续走的「暂停」)
 *   $ARM,RESUME*XX\r\n               (从当前位置重新规划，走回最近一次 POS/HOME 的目标；没有再回 ,0)
 *   $ARM,CLRFAULT*XX\r\n             (清过温锁停，回 $OK,ARM,CLR)
 *   $PROTO,VER*XX\r\n                (回 $OK,PROTO,VER,2 —— 用来确认板子里是 v2 固件)
 *   $PROTO,NC,1*6A\r\n / $PROTO,NC,0*6B\r\n  (免校验总开关：开 / 关，只写 RAM)
 * 响应格式（固件发出的帧始终带校验码，不受免校验模式影响）：
 *   $OK[,<数据>]*XX\r\n
 *   $ERR,<code>[,<请求原文>]*XX\r\n
 *     错误码（本项目统一）：
 *       1=帧/校验错误  2=未知命令  3=参数错误  4=状态禁止/作业未完成/被 $ARM,STOP 中断
 *       5=设备故障(FAULT)/过温锁停/读数落在轨道死区
 *       6=舵机总线无应答（离线/线断/供电/转接板）  7=舵机在线但位置没动（堵转/命令没进总线）
 */

#define PROTO_BUF_SIZE   64U
#define PROTO_TX_SIZE    96U
#define PROTO_UART_MAX   2U

/* 【免校验模式总开关】—— 这条是「便利 vs 安全边界」的取舍旋钮（见 docs 第七节 / 第十节③）。
 *   1 = 开启（默认）：整帧没有 '*' 就直接执行，串口助手敲完回车即可，不用手算 XOR。
 *   0 = 关闭：只认带 *CK 的严格帧，免校验帧一律回 ERR,1。
 * 什么时候该关：命令写进脚本/产线流程、或串口线长/干扰大（线噪拼出一条
 * "$ARM,J,1,900\r\n" 也能被执行，这是免校验模式唯一的真实风险）。
 * 改成 0 不影响其它任何代码，只改帧解析的分支。 */
#ifndef PROTO_ALLOW_NOCHECK
#define PROTO_ALLOW_NOCHECK   1
#endif

static const char HEX_DIGITS[] = "0123456789ABCDEF";

/* 多控制源：最多 2 个串口（USART1=PC/OrangePi，USART2=蓝牙）。
   USART3（PB10=TX / PB11=RX）自 2026-11-26 起改为机械臂总线舵机专用（servo_bus.c 阻塞收发），
   不注册进本协议栈，也不走中断。 */
static UART_HandleTypeDef *proto_huarts[PROTO_UART_MAX];
static uint8_t proto_uart_count = 0U;
/* 响应发回目标：解析每一帧前由 proto_parse_buffer 切到该帧的来源口（谁命令谁收响应） */
static UART_HandleTypeDef *proto_tx_huart = NULL;

/* 正在解析的命令原文（供 $ERR 回显）。
 * 🔴 为什么必须有：$ERR,4 以前只带错误码，多控制源时（网页 / 语音网关 / 串口助手 / ESP32）
 *    谁都可能把别人的 ERR,4 认成自己的结果 —— 明明在正常运动，界面却显示「被中断」。
 *    现在每条错误都回 $ERR,<code>,<命令原文>，主机按「回显 == 我发的」归属，别人发的自然不认。
 * 🔴 嵌套（臂阻塞期间的帧泵：外层 POS → ARM_Exec → arm_wait_job → pump → 内层 STOP）
 *    由 proto_parse_buffer 保存/恢复，保证外层命令的 ERR 回显的仍是外层自己。
 * 只存 RAM、不含 '*'（帧定界符在 proto_send_err_raw 里再剔一次，双保险）。 */
static char proto_cur_cmd[PROTO_BUF_SIZE];

/* 周期遥测打印开关（默认关闭） */
static uint8_t stream_log_enabled = 0U;

/* 单字节中断接收缓冲（每个串口独立，避免互踩） */
static uint8_t rx_byte[PROTO_UART_MAX];
/* 若 TX 占用 HAL Lock 导致接收重启失败，置位后由主循环重试 */
static volatile uint8_t rx_restart_pending[PROTO_UART_MAX];

/* 待发响应帧缓冲与标志。
 * proto_send_frame 仅由 ProtocolTask 命令解析调用，只负责"入队"（写缓冲+置位），
 * 真正发送放在 UartProto_Process() 内，避免阻塞 IO。
 * 双缓冲：tx_buf 为活动槽（发送中），tx_buf2 为备用槽（tx_busy 时写入）。
 * 发完活动槽后自动搬运备用槽，确保连发命令的每条应答都不丢失。 */
static uint8_t tx_buf[PROTO_TX_SIZE];
static uint16_t tx_len = 0U;
static volatile uint8_t tx_pending = 0U;
static volatile uint8_t tx_busy = 0U;
static UART_HandleTypeDef *tx_huart = NULL;    /* 活动槽的应答目标（入队时快照） */
static uint8_t tx_buf2[PROTO_TX_SIZE];
static uint16_t tx_len2 = 0U;
static volatile uint8_t tx_pending2 = 0U;
static UART_HandleTypeDef *tx_huart2 = NULL;   /* 备用槽的应答目标（入队时快照） */

/* 帧接收缓冲区与状态。
 * ISR 只负责收字节成帧；收满后压入**环形帧队列**，由 ProtocolTask 取走解析分发
 * ——命令处理不在中断上下文执行。
 *
 * 【为什么必须是队列，不是以前那种「单帧 hold + ready 位」】
 * 单帧缓冲遇到「协议任务正阻塞在 $ARM 的等验证里」时，旧帧还没被取走就丢新帧：
 * 运动中发来的 $ARM,STOP 直接消失，底盘 500ms 心跳 $CAR,VEL 连续丢 60 次 → 看门狗刹停。
 * 队列 + 泵（UartProto_PumpDuringArm）让 STOP 与心跳能在这段阻塞里被处理掉。
 * 深度 4：臂动作期间只有心跳 + 偶发 STOP，20ms 一泵，4 格够用且只占 256B RAM。 */
#define PROTO_FRAME_Q   4U

static uint8_t frame_buf[PROTO_BUF_SIZE];
static uint8_t frame_len = 0U;
static uint8_t frame_active = 0U;   /* 0=等待'$'，1=收集中 */

static uint8_t  frame_q[PROTO_FRAME_Q][PROTO_BUF_SIZE];
static uint16_t frame_q_len[PROTO_FRAME_Q];
static UART_HandleTypeDef *frame_q_src[PROTO_FRAME_Q];
static volatile uint8_t frame_q_head = 0U;   /* ISR 写（入队） */
static volatile uint8_t frame_q_tail = 0U;   /* 任务读（出队） */

/* 帧来源串口：收帧时随帧记录，解析时再把应答目标切到该口。
   不能只用「最后收到 '$' 的串口」——PC 与蓝牙前后脚发命令时，
   上一条应答会被发到后一个口。 */
static UART_HandleTypeDef *frame_src = NULL;

/* ---------- 发送辅助 ---------- */

/* 发送一帧（入队）：payload 为 '$' 与 '*ck' 之间的内容（如 "OK,PONG"）。
 * 由 ProtocolTask 调用（命令解析已移入任务，不再从 ISR 调用）：
 * 不阻塞、不发送，只写入缓冲交给 UartProto_Process / UartProto_PumpDuringArm 发送。
 * 双缓冲策略：主槽「占用中」（有待发帧 tx_pending 或正在发 tx_busy）时写备用槽，
 * 主循环发完活动槽后自动搬运 —— 两条应答连着入队不会互相覆盖（覆盖 = 第一条的主机白等超时）。
 * 🔴 入队时把「当前应答目标口」一起快照进槽：臂阻塞期间的帧泵（$ARM,STOP）会
 *    临时改掉全局 proto_tx_huart；若不快照，外层那条 POS 的回帧就会被发到 STOP 的口，
 *    而不是发命令的口 —— PC 与蓝牙多源时直接回错口。 */
static void proto_send_frame(const char *payload)
{
    uint8_t ck = 0U;
    uint16_t len;
    uint16_t i;
    uint8_t *buf;
    uint16_t *plen;
    UART_HandleTypeDef **phuart;

    if (payload == NULL) return;

    len = (uint16_t)strlen(payload);
    if ((uint16_t)(len + 6U) >= PROTO_TX_SIZE) return;

    /* 🔴 占用判据是「有待发 或 正在发」，不能只看 tx_busy：
       一次把队列排空时（连发命令 / 多控制源同时发）两条应答会连着入队，
       此时 tx_busy 还是 0，只看它就会把第一条覆盖掉 —— 那台的命令必然假超时。
       tx_busy 仍要算：正在发送的那一槽也不能被写。 */
    if (tx_pending != 0U || tx_busy != 0U)
    {
        if (tx_pending2 != 0U) return;   /* 两槽都满，丢弃（队列深度 4 + 每条解析完即发，实际到不了） */
        buf = tx_buf2;
        plen = &tx_len2;
        phuart = &tx_huart2;
    }
    else
    {
        buf = tx_buf;
        plen = &tx_len;
        phuart = &tx_huart;
    }

    *phuart = proto_tx_huart;            /* 快照目标：之后 proto_tx_huart 再变也不影响这一帧 */

    for (i = 0U; i < len; i++) ck ^= (uint8_t)payload[i];

    buf[0] = '$';
    for (i = 0U; i < len; i++) buf[1U + i] = (uint8_t)payload[i];
    buf[1U + len] = '*';
    buf[2U + len] = HEX_DIGITS[(ck >> 4) & 0x0FU];
    buf[3U + len] = HEX_DIGITS[ck & 0x0FU];
    buf[4U + len] = '\r';
    buf[5U + len] = '\n';

    *plen = (uint16_t)(len + 6U);
    /* 按「实际写入的那一槽」置位，不能用 tx_busy 反推：
       主槽待发（tx_pending=1）而 tx_busy=0 时选的是备用槽，用 tx_busy 判会去置 tx_pending，
       备用槽永远发不出去（应答丢失 + 槽里留脏数据）。 */
    if (buf == tx_buf2) tx_pending2 = 1U;
    else               tx_pending  = 1U;
}

/* 错误回帧：$ERR,<code>[,<请求原文>]。
 * 为什么带原文：见 proto_cur_cmd 的注释 —— 没有它，多控制源时回帧无法归属。
 * 原文处理三条：
 *   ① 遇到 '*' 或 '$' 立即停（它们是帧定界符，不能让回显把它们带出来）；
 *   ② 不可打印字符（<0x20 或 >0x7E）丢掉，避免把二进制噪声原样回吐；
 *   ③ 总长压到 proto_send_frame 的预算内（payload ≤ 89，留 ",*CK\r\n"），
 *      超了就截断而不是让整帧被 proto_send_frame 丢弃（丢帧会让主机白等到超时）。
 * raw 传 NULL / raw_len=0 时退化成 v1 的 "$ERR,<code>"，行为与旧版一致。 */
static void proto_send_err_raw(uint8_t code, const char *raw, uint16_t raw_len)
{
    char line[PROTO_TX_SIZE];
    uint16_t n;
    uint16_t i;
    uint16_t limit;

    n = (uint16_t)snprintf(line, sizeof(line), "ERR,%u", (unsigned)code);
    if (n >= (uint16_t)(sizeof(line) - 1U)) return;   /* 理论上到不了：错误码只有 1~2 位 */

    limit = (uint16_t)(PROTO_TX_SIZE - 7U);           /* payload 上限 89（89+6=95 < 96） */
    if (raw != NULL && raw_len > 0U)
    {
        line[n++] = ',';
        for (i = 0U; i < raw_len && n < limit; i++)
        {
            unsigned char c = (unsigned char)raw[i];
            if (c == '*' || c == '$') break;           /* 帧定界符：后面是 CK 段，到此为止 */
            if (c < 0x20U || c > 0x7EU) continue;
            line[n++] = (char)c;
        }
        while (n > 0U && line[n - 1U] == ',') n--;     /* 末尾逗号会让主机分字段时多出一段 */
    }
    line[n] = '\0';
    proto_send_frame(line);
}

/* 用「正在解析的那条命令」作回显（命令处理函数统一走这一条）。 */
static void proto_send_err(uint8_t code)
{
    proto_send_err_raw(code, proto_cur_cmd, (uint16_t)strlen(proto_cur_cmd));
}

/* ---------- 帧完成保留（ISR → 任务交接） ---------- */

/* ISR 收完一帧后调用：把整帧（连结尾 '\0' 一起）压入环形队列。
 * 队满时丢**新帧**，不覆盖旧帧：旧帧是已经收全的合法命令，覆盖它等于吞掉一条命令；
 * 丢新帧时主机会看到应答超时，是诚实的。深度 4 配合 20ms 一泵，实际不会满。
 * 🔴 这是中断上下文：不关中断（本来就在中断里），只保证「先写数据、最后写 head」。 */
static void frame_complete(void)
{
    uint8_t next = (uint8_t)((frame_q_head + 1U) % PROTO_FRAME_Q);
    uint16_t i;

    if (next == frame_q_tail) return;   /* 队满，丢新帧 */

    for (i = 0U; i <= frame_len; i++) frame_q[frame_q_head][i] = frame_buf[i];
    frame_q_len[frame_q_head] = frame_len;
    frame_q_src[frame_q_head] = frame_src;
    frame_q_head = next;                /* 最后一步才让任务看见这一格有效 */
}

/* 出队一帧（任务侧调用）：空返回 0；成功把内容拷到 buf、长度写 *plen、来源写 *src。
 * 🔴 拷贝与 tail 推进必须在同一段临界区：ISR 随时会在 head 上写下一帧，
 *    单生产者单消费者环形队列的 tail 只能在临界区内前进。64B 拷贝约 2~3µs。 */
static uint8_t proto_q_pop(char *buf, uint16_t *plen, UART_HandleTypeDef **src)
{
    uint32_t primask;
    uint16_t i;
    uint8_t tail = frame_q_tail;

    primask = __get_PRIMASK();
    __disable_irq();
    if (tail == frame_q_head)
    {
        __set_PRIMASK(primask);
        return 0U;
    }
    for (i = 0U; i <= frame_q_len[tail]; i++) buf[i] = (char)frame_q[tail][i];
    *plen = frame_q_len[tail];
    *src = frame_q_src[tail];
    frame_q_tail = (uint8_t)((tail + 1U) % PROTO_FRAME_Q);
    __set_PRIMASK(primask);
    return 1U;
}

/* ---------- 解析辅助 ---------- */

static uint8_t hex_to_nib(uint8_t c)
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
    if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (uint8_t)(c - 'a' + 10);
    return 0U;
}

static uint8_t is_hex(uint8_t c)
{
    return ((c >= '0' && c <= '9') ||
            (c >= 'A' && c <= 'F') ||
            (c >= 'a' && c <= 'f')) ? 1U : 0U;
}

/* 从 pp 指向的位置解析一个十进制无符号整数，跳过前导空格/逗号。
 * 成功返回 1，并把 pp 推进到该数字之后；失败返回 0。 */
static int parse_uint(const char **pp, uint32_t *val)
{
    const char *p = *pp;
    uint32_t v = 0U;
    int any = 0;

    while (*p == ' ' || *p == ',') p++;

    if (*p < '0' || *p > '9') return 0;

    while (*p >= '0' && *p <= '9')
    {
        uint32_t digit = (uint32_t)(*p - '0');
        /* 溢出检查：先判再乘，避免 999999999999 回绕成一个小数后通过量程。
           UINT32_MAX 的十进制是 4294967295，这里用等价的安全条件。 */
        if (v > ((0xFFFFFFFFU - digit) / 10U)) return 0;
        v = v * 10U + digit;
        p++;
        any = 1;
    }

    *val = v;
    *pp = p;
    return any;
}

/* 从 pp 指向的位置解析一个十进制浮点数（可选符号 + 可选小数点，
 * 不支持科学计数法/十六进制）。成功返回 1 并把 pp 推进到数字之后；失败返回 0。
 * 用于底盘 $CAR,VEL 的 vx/vy/wz 参数（m/s、rad/s）。 */
static int parse_float(const char **pp, float *val)
{
    const char *p = *pp;
    float sign = 1.0f;
    float v = 0.0f;      /* 整数部分 */
    float frac = 0.0f;   /* 小数部分累加 */
    float scale = 0.1f;  /* 小数位权：0.1 / 0.01 / 0.001 ... */
    int any = 0;

    while (*p == ' ' || *p == ',') p++;

    if (*p == '-') { sign = -1.0f; p++; }
    else if (*p == '+') { p++; }

    while (*p >= '0' && *p <= '9')
    {
        v = v * 10.0f + (float)(*p - '0');
        p++;
        any = 1;
    }

    if (*p == '.')
    {
        p++;
        while (*p >= '0' && *p <= '9')
        {
            frac += (float)(*p - '0') * scale;
            scale *= 0.1f;
            p++;
            any = 1;
        }
    }

    if (!any) return 0;

    *val = sign * (v + frac);
    *pp = p;
    return 1;
}

/* ---------- 命令处理 ---------- */

static void cmd_ping(void)
{
    proto_send_frame("OK,PONG");
}

static void cmd_log(const char *arg)
{
    uint32_t v = 0U;

    if (!parse_uint(&arg, &v) || v > 1U)
    {
        proto_send_err(3U);
        return;
    }

    UartProto_SetStreamLog((uint8_t)v);
    proto_send_frame("OK");
}

/* ==================== 底盘命令 $CAR,... ==================== */

/**
  * @brief  $CAR,VEL,<vx>,<vy>,<wz>[,<ms>] —— 底盘速度（麦轮逆解）。
  *         vx/vy 单位 m/s（+前 / +右）、wz 单位 rad/s（+逆时针俯视）。
  *         给 ms 且 >0：跑 ms 后自动停；不给 ms 或 ms=0：持续跑，
  *         固件 500ms 收不到新 VEL 会自动刹停（心跳式安全看门狗）。
  *         本地仲裁量程：|vx|,|vy| ≤ 1.0m/s、|wz| ≤ 5.0rad/s、ms ≤ 60000。
  */
static void cmd_car_vel(const char *arg)
{
    float vx, vy, wz;
    uint32_t ms = 0U;
    int has_ms;

    if (!parse_float(&arg, &vx)) { proto_send_err(3U); return; }
    if (!parse_float(&arg, &vy)) { proto_send_err(3U); return; }
    if (!parse_float(&arg, &wz)) { proto_send_err(3U); return; }

    if (vx < -1.0f || vx > 1.0f ||
        vy < -1.0f || vy > 1.0f ||
        wz < -5.0f || wz > 5.0f)
    {
        proto_send_err(3U);
        return;
    }

    has_ms = parse_uint(&arg, &ms);
    if (has_ms && ms > 60000U) { proto_send_err(3U); return; }
    if (!(vx == vx) || !(vy == vy) || !(wz == wz)) { proto_send_err(3U); return; }

    /* 底盘未初始化/已锁堵转故障：如实回 ERR,5，绝不用 OK 装成功。 */
    if (!g_chassis.online) { proto_send_err(5U); return; }

    if (has_ms && ms > 0U)
    {
        if (CHS_SetVelocityMs(&g_chassis, vx, vy, wz, ms) != CHS_OK)
        {
            proto_send_err(5U);
            return;
        }
    }
    else
    {
        if (CHS_SetVelocity(&g_chassis, vx, vy, wz) != CHS_OK)
        {
            proto_send_err(5U);
            return;
        }
    }

    proto_send_frame("OK");
}

/**
  * @brief  $CAR,STOP —— 立即刹停底盘。
  */
static void cmd_car_stop(void)
{
    (void)CHS_Stop(&g_chassis);
    proto_send_frame("OK");
}

/**
  * @brief  $CAR,ODOM —— 回读里程计与在线状态。
  * @note   回 $OK,ODOM,<x_mm>,<y_mm>,<yaw_deg>,<online>*CK（编码器积分值，取整）。
  */
static void cmd_car_odom(void)
{
    char buf[64];
    float x, y, yaw;

    CHS_GetOdometry(&g_chassis, &x, &y, &yaw);
    /* 回帧统一以 OK 开头（v2 规则：首 token 只有 OK / ERR / EVT 三种），
       这样主机才能「先判形态、再判归属」；旧版这里是裸 ODOM, 开头，属唯一例外。 */
    (void)snprintf(buf, sizeof(buf), "OK,ODOM,%ld,%ld,%ld,%u",
                   (long)x, (long)y, (long)yaw, (unsigned)g_chassis.online);
    proto_send_frame(buf);
}

/**
  * @brief  $CAR,RESET —— 里程计清零（x/y/yaw 归 0，不清编码器累计计数）。
  */
static void cmd_car_reset(void)
{
    CHS_ResetOdometry(&g_chassis);
    proto_send_frame("OK");
}

/**
  * @brief  $CAR,RAW,<a>,<b>,<c>,<d> —— 开环占空比直驱（台架接线/转向核对）。
  *         范围 ±30（单位 %），负值反转；对应 A 左前/B 右前/C 左后/D 右后。
  *         注意：RAW 是「原始」占空比，不乘 WDIR，方便逐轮看电机真实转向。
  *         500ms 内没有新的 RAW 会自动收油（与 VEL 同一个看门狗）。
  */
static void cmd_car_raw(const char *arg)
{
    float a, b, c, d;

    if (!parse_float(&arg, &a) || !parse_float(&arg, &b) ||
        !parse_float(&arg, &c) || !parse_float(&arg, &d))
    {
        proto_send_err(3U);
        return;
    }

    if (!(a == a) || !(b == b) || !(c == c) || !(d == d))
    {
        proto_send_err(3U);
        return;
    }

    if (a < -30.0f || a > 30.0f || b < -30.0f || b > 30.0f ||
        c < -30.0f || c > 30.0f || d < -30.0f || d > 30.0f)
    {
        proto_send_err(3U);
        return;
    }

    if (!g_chassis.online) { proto_send_err(5U); return; }

    if (CHS_SetPwmRaw(&g_chassis,
                      (int8_t)a, (int8_t)b, (int8_t)c, (int8_t)d) != CHS_OK)
    {
        proto_send_err(5U);
        return;
    }

    proto_send_frame("OK");
}

/**
  * @brief  $CAR,WHEEL —— 四轮遥测：目标/实测（mm/s）+ 最近下发占空比（‰）。
  *         回 $OK,WHEEL,tA,sA,dA,tB,sB,dB,tC,sC,dC,tD,sD,dD*CK（共 12 个整数）。
  *         调 PID 时用它看「目标有没有跟上、哪一轮拖后腿」。
  *         🔴 首 token 必须是 OK：v2 规定应答只有 OK... / ERR,<code>,<回显> 两种形态，
  *            上位机先判形态再判归属 —— 裸 "WHEEL,..." 会被整条丢掉，表现为假超时。
  */
static void cmd_car_wheel(void)
{
    char    buf[96];
    int     n = 0;
    uint8_t i;

    n = snprintf(buf, sizeof(buf), "OK,WHEEL");
    if (n < 0 || n >= (int)sizeof(buf)) { proto_send_err(5U); return; }

    for (i = 0U; i < CHS_W_NUM; i++)
    {
        float   tgt = 0.0f;
        float   spd = 0.0f;
        int16_t duty = 0;
        int     w;
        size_t  rem = sizeof(buf) - (size_t)n;   /* 剩余空间，必须是正数（上面已判 n < sizeof） */

        CHS_GetWheelState(&g_chassis, i, &tgt, &spd, &duty);

        /* 不用 %f（MicroLIB 浮点 printf 不可用），统一放大成 mm/s 整数 */
        w = snprintf(buf + n, rem, ",%d,%d,%d",
                     (int)(tgt * 1000.0f), (int)(spd * 1000.0f), (int)duty);
        /* w >= rem 表示这一段被截断：宁可回错误码，也不发一条字段残缺的 OK,WHEEL
           （截断后上位机会把缺字段的那几轮读成 0，看着像「轮子不转」）。
           按底盘速度上限折算，四轮 12 个整数最长约 68 字节，96 字节buffer 实际到不了这里。 */
        if (w < 0 || (size_t)w >= rem) { proto_send_err(5U); return; }
        n += w;
    }

    proto_send_frame(buf);
}

/**
  * @brief  $CAR,ENC —— 四路编码器原始累计计数（上电以来，未乘方向宏）。
  *         回 $OK,ENC,a,b,c,d*CK。台架标定用：手转某轮正好一圈，看该路是否
  *         增加 3960（11 线 × 90 减速比 × 4 倍频）；对不上就改 CHS_ENC_LINES。
  *         首 token 是 OK，理由同 cmd_car_wheel（v2 形态规则）。
  */
static void cmd_car_enc(void)
{
    char buf[64];

    (void)snprintf(buf, sizeof(buf), "OK,ENC,%ld,%ld,%ld,%ld",
                   (long)g_chassis.w[CHS_W_A].enc_total,
                   (long)g_chassis.w[CHS_W_B].enc_total,
                   (long)g_chassis.w[CHS_W_C].enc_total,
                   (long)g_chassis.w[CHS_W_D].enc_total);
    proto_send_frame(buf);
}

/**
  * @brief  $CAR,GAIN,<kp>,<ki>,<kd> —— 在线改速度环增益（不写 Flash，重启恢复宏）。
  *         调参顺序：KP/KI 先 0 只留前馈 → 加 KP 到不抖 → 加 KI 消静差。
  */
static void cmd_car_gain(const char *arg)
{
    float kp, ki, kd;

    if (!parse_float(&arg, &kp) || !parse_float(&arg, &ki) || !parse_float(&arg, &kd))
    {
        proto_send_err(3U);
        return;
    }
    if (!(kp == kp) || !(ki == ki) || !(kd == kd)) { proto_send_err(3U); return; }

    if (kp < 0.0f || kp > 5000.0f ||
        ki < 0.0f || ki > 5000.0f ||
        kd < 0.0f || kd > 2000.0f)
    {
        proto_send_err(3U);
        return;
    }

    if (!g_chassis.online) { proto_send_err(5U); return; }

    if (CHS_SetGains(&g_chassis, kp, ki, kd) != CHS_OK)
    {
        proto_send_err(3U);
        return;
    }

    proto_send_frame("OK");
}

/**
  * @brief  $CAR,CLRFAULT —— 清锁存堵转故障并重新使能 STBY。
  *         清完后车不会自己动，必须重新下发 VEL；故障没清就别回 OK。
  */
static void cmd_car_clrfault(void)
{
    if (CHS_ClearFault(&g_chassis) != CHS_OK)
    {
        proto_send_err(5U);
        return;
    }

    proto_send_frame("OK");
}

/**
  * @brief  $CAR,<子命令> —— 底盘命令分发：
  *         VEL / STOP / ODOM / RESET / RAW / WHEEL / ENC / GAIN / CLRFAULT。
  */
static void cmd_car(const char *arg)
{
    char sub[12];
    uint8_t i = 0U;
    const char *p = arg;

    while (*p != '\0' && *p != ',' && i < (sizeof(sub) - 1U))
    {
        sub[i++] = *p++;
    }
    sub[i] = '\0';
    if (*p == ',') p++;      /* p 指向子命令参数 */

    if (strcmp(sub, "VEL") == 0)
        cmd_car_vel(p);
    else if (strcmp(sub, "STOP") == 0)
        cmd_car_stop();
    else if (strcmp(sub, "ODOM") == 0)
        cmd_car_odom();
    else if (strcmp(sub, "RESET") == 0)
        cmd_car_reset();
    else if (strcmp(sub, "RAW") == 0)
        cmd_car_raw(p);
    else if (strcmp(sub, "WHEEL") == 0)
        cmd_car_wheel();
    else if (strcmp(sub, "ENC") == 0)
        cmd_car_enc();
    else if (strcmp(sub, "GAIN") == 0)
        cmd_car_gain(p);
    else if (strcmp(sub, "CLRFAULT") == 0)
        cmd_car_clrfault();
    else
        proto_send_err(2U);
}

/* ==================== 机械臂命令 $ARM,... ==================== */

/**
  * @brief  $ARM,<子命令>[,...] —— 转发给 arm_robot.c 的 ARM_Exec。
  *         子命令：POS（六轴同步）/ J（单轴）/ JD（拖动单轴，不验证）/ HOME / STOP / RESUME /
  *                 READ / TEMP / VIN / RAW（原始字节嗅探，排障用）/ SOFF（读写舵机角度偏差）/ CLRFAULT。
  *         POS/J/HOME/RESUME 投递作业后等待 ArmTask 回读验证，只有舵机真的动了才回 OK
  *         （POS/HOME/RESUME 等整段流式轨迹走完；J 等 ms+150ms、封顶 3s 后再验一次；
  *           不保证已到位 —— 到位看 $ARM,READ），否则回真实错误码
  *         （6=总线无应答 7=在线但没动，见 arm_robot.h）；
  *         RESUME 是「从当前位置重新规划、走回最近一次 POS/HOME 的目标」，**不是**续走被打断的轨迹
  *         （STOP 已把那条作业作废），所以它和 POS 一样会阻塞数秒，别当短命令用。
  *         JD 是拖动跟随：只登记目标、立即回 OK，不等验证；运动由 ArmTask 按
  *         20ms 节拍、400 单位/s 上限生成 —— 它的 OK 只代表「目标已登记」，不代表动过。
  *         STOP/READ/TEMP/VIN 在本任务里短阻塞执行（READ 六轴全超时最坏约 200ms，
  *         常态每轴 1~2ms），靠 servo_bus 内部的 arm_bus_lock 与 ArmTask 串行化，不会抢 UART 丢帧。
  *         ARM_Exec 返回非 0 时按统一错误码回 $ERR,<code>。
  *         回帧的 *CK 由 proto_send_frame 自动追加，手工调试可以整帧不写校验。
  */
static void cmd_arm(const char *arg)
{
    char payload[96];
    int rc;

    rc = ARM_Exec(arg != NULL ? arg : "", payload, sizeof(payload));
    if (rc == ARM_OK)
    {
        proto_send_frame(payload);
    }
    else
    {
        /* 统一走 proto_send_err：$ERR,<code>,<请求原文> —— 回显要让主机能认领，
         * 例如 $ERR,4,ARM,POS,475,514,289,677,465,681,800 只会被发这条 POS 的主机认。 */
        proto_send_err((uint8_t)rc);
    }
}

/* ---------- 免校验开关（运行期）----------
 * 编译期默认值来自 PROTO_ALLOW_NOCHECK；运行期可用 $PROTO,NC,0 / $PROTO,NC,1 改，
 * 只写 RAM、掉电复位回默认（不做 Flash，避免把板子锁死在「免校验关」的状态里）。
 * 关掉之后**必须带 *CK 才能再打开**（fail-closed）：$PROTO,NC,1 自己也要写校验码。 */
static uint8_t allow_nocheck = PROTO_ALLOW_NOCHECK;

/* $PROTO,<子命令>：NC（no-check 总开关）、VER（查协议版本）。 */
static void cmd_proto(const char *arg)
{
    if (arg == NULL) { proto_send_err(3U); return; }

    /* 协议版本：v2 的标志是「$ERR 带命令回显」。烧完固件发一条确认：
     *   $PROTO,VER        → $OK,PROTO,VER,2
     *   $PROTO,VER*XX     → 同上（严格帧）
     * 老固件会回 $ERR,2（未知命令）—— 那就说明板子里还是 v1。 */
    if (strcmp(arg, "VER") == 0)
    {
        proto_send_frame("OK,PROTO,VER,2");
        return;
    }

    if (strncmp(arg, "NC", 2U) == 0)
    {
        const char *p = arg + 2;
        while (*p == ' ' || *p == ',') p++;
        if (*p == '1')      allow_nocheck = 1U;
        else if (*p == '0') allow_nocheck = 0U;
        else { proto_send_err(3U); return; }

        proto_send_frame(allow_nocheck ? "OK,PROTO,NC,1" : "OK,PROTO,NC,0");
        return;
    }

    proto_send_err(2U);
}

/* 分发：cmd 为去除 '$' 的完整命令串（'*' 与其后的校验码已被截成 '\0'）。
 * 会就地改写 cmd（把第一个逗号改成 '\0'），所以传进来的必须是本帧独占的缓冲。 */
static void proto_dispatch(char *cmd)
{
    char *arg = strchr(cmd, ',');

    if (arg != NULL)
    {
        *arg = '\0';
        arg++;
    }

    if (strcmp(cmd, "PING") == 0)
    {
        cmd_ping();
    }
    else if (strcmp(cmd, "STOP") == 0)
    {
        (void)CHS_Stop(&g_chassis);
        proto_send_frame("OK");
    }
    else if (strcmp(cmd, "LOG") == 0)
    {
        cmd_log(arg != NULL ? arg : "");
    }
    else if (strcmp(cmd, "PROTO") == 0)
    {
        cmd_proto(arg);
    }
    else if (strcmp(cmd, "CAR") == 0)
    {
        cmd_car(arg != NULL ? arg : "");
    }
    else if (strcmp(cmd, "ARM") == 0)
    {
        cmd_arm(arg != NULL ? arg : "");
    }
    else
    {
        proto_send_err(2U); /* 未知命令（阶段2定版：2=未知命令） */
    }
}

/* 解析一帧（buf 为本帧独占缓冲，len 为 '$' 之后到行尾/校验码之前的长度）。
 * src 是本帧来源串口：解析前把应答目标切过去，保证「谁发的命令谁收回帧」。
 * 🔴 解析期间**必须保持中断开启**：$ARM,READ 等会进 sb_query() → sb_recv_nl()，
 *    用 HAL_GetTick() 做 30ms 收包超时；若关中断，TIM6 不进中断、tick 停走，
 *    超时永远到不了，舵机一旦无应答就永久卡死。
 * 🔴 出口把 proto_tx_huart 恢复到入口值：本函数会**嵌套**调用（臂阻塞期间帧泵里的
 *    $ARM,STOP 解析，会发生在「外层 POS 解析 → ARM_Exec → arm_wait_job → pump」的栈里）。
 *    不恢复的话，外层 POS 最后回 ERR,4 时会快照到 STOP 的来源口 —— PC 与蓝牙多源时回错口。 */
static void proto_parse_buffer(char *buf, uint16_t len, UART_HandleTypeDef *src)
{
    UART_HandleTypeDef *prev_tx = proto_tx_huart;
    char prev_cmd[PROTO_BUF_SIZE];          /* 嵌套时外层命令的回显原文（见 done: 恢复） */
    uint16_t echo_len;
    uint8_t star = 0U;
    uint8_t has_star = 0U;
    uint8_t i;
    uint8_t rx_ck;
    uint8_t calc_ck;

    (void)memcpy(prev_cmd, proto_cur_cmd, sizeof(prev_cmd));
    if (src != NULL) proto_tx_huart = src;

    for (i = 0U; i < len; i++)
    {
        if (buf[i] == '*')
        {
            star = i;
            has_star = 1U;
            break;
        }
    }

    /* 记录本帧的命令原文（'*' 之前那段）：所有出错分支的 $ERR 都要回显它。
     * 🔴 必须在任何 goto done 之前完成 —— 校验错(1)/格式错(3) 也要能回显是哪一帧错的。 */
    echo_len = (has_star != 0U) ? (uint16_t)star : len;
    if (echo_len >= PROTO_BUF_SIZE) echo_len = (uint16_t)(PROTO_BUF_SIZE - 1U);
    (void)memcpy(proto_cur_cmd, buf, echo_len);
    proto_cur_cmd[echo_len] = '\0';

    /* 【免校验帧】整帧没有 '*'：不校验，直接当命令执行。
       目的：串口助手手工敲 "$ARM,J,1,500" 再回车即可，不用手算 XOR 校验码。
       前提：免校验帧只能靠 \r\n 判帧结束（ISR 的另两条结束条件都依赖 "* + 2 位 HEX"），
             所以敲完必须带换行，否则永远不结束、无任何回应。
       代价：丢掉 1 字节 XOR 的传输错误检测；参数越界/格式错仍由各命令的参数解析拦住。
       带 '*' 的帧一律走下面的严格校验，行为与改动前完全一致（零回归）。
       运行期可以用 $PROTO,NC,0 关掉（编译期默认值见 PROTO_ALLOW_NOCHECK）。 */
    if (has_star == 0U)
    {
        if (allow_nocheck == 0U)
        {
            proto_send_err(1U);   /* 免校验已关闭：缺 *CK 按帧错误处理 */
        }
        else
        {
            proto_dispatch(buf);
        }
        goto done;
    }

    /* 有 "*" 就必须跟 2 位校验；两位必须都是十六进制，
       否则 hex_to_nib 会把非法字符当 0，可能让错误校验码蒙混过关。 */
    if ((uint8_t)(star + 2U) >= len ||
        !is_hex((uint8_t)buf[star + 1U]) || !is_hex((uint8_t)buf[star + 2U]))
    {
        proto_send_err(3U);
        goto done;
    }

    calc_ck = 0U;
    for (i = 0U; i < star; i++) calc_ck ^= (uint8_t)buf[i];

    rx_ck = (uint8_t)((hex_to_nib((uint8_t)buf[star + 1U]) << 4) |
                       hex_to_nib((uint8_t)buf[star + 2U]));

    if (rx_ck != calc_ck)
    {
        proto_send_err(1U); /* 阶段2定版：1=帧/校验错误 */
        goto done;
    }

    buf[star] = '\0';
    proto_dispatch(buf);

done:
    proto_tx_huart = prev_tx;   /* 恢复：嵌套 STOP 不能把外层命令的应答目标改掉 */
    (void)memcpy(proto_cur_cmd, prev_cmd, sizeof(proto_cur_cmd));
                                /* 同理恢复回显原文：外层 POS 被 STOP 打断后的 $ERR,4
                                   必须回显 POS 自己，不能回显内层那条 STOP */
}

/* ---------- 对外接口 ---------- */

void UartProto_Init(UART_HandleTypeDef *huart)
{
    uint8_t idx;

    if (huart == NULL || proto_uart_count >= PROTO_UART_MAX) return;

    for (idx = 0U; idx < proto_uart_count; idx++)
    {
        if (proto_huarts[idx] == huart) return; /* 已注册 */
    }

    idx = proto_uart_count++;
    proto_huarts[idx] = huart;
    rx_restart_pending[idx] = 0U;
    if (proto_tx_huart == NULL) proto_tx_huart = huart;

    if (huart->Instance == USART1)
    {
        HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    }
    else if (huart->Instance == USART2)
    {
        HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(USART2_IRQn);
    }
    /* USART3 不在此列：那是总线舵机专用口，阻塞轮询、无中断 */

    if (HAL_UART_Receive_IT(huart, &rx_byte[idx], 1U) != HAL_OK)
    {
        rx_restart_pending[idx] = 1U;
    }
}

void UartProto_HandleByte(uint8_t byte)
{
    if (byte == '$')
    {
        frame_active = 1U;
        frame_len = 0U;
        return;
    }

    if (frame_active == 0U) return; /* 尚未收到起始符 */

    if (byte == '\r' || byte == '\n')
    {
        if (frame_len > 0U)
        {
            frame_active = 0U;
            frame_buf[frame_len] = '\0';
            frame_complete();   /* 只入队，解析由任务完成 */
        }
        return;
    }

    if (frame_len < (PROTO_BUF_SIZE - 1U))
    {
        /* 收满 "...*CK" 两位校验即判定一帧完成并立即应答，不强制依赖 \r\n。
         * 兼容两类手机 TCP 工具：发不带 \\r\\n 的 $PING*10（len=8）或带回车的（len=10）。 */
        if (is_hex(byte) && frame_len >= 2U &&
            frame_buf[frame_len - 2U] == '*' &&
            is_hex(frame_buf[frame_len - 1U]))
        {
            frame_buf[frame_len++] = byte;
            frame_buf[frame_len] = '\0';
            frame_active = 0U;
            frame_complete();   /* 只入队，解析由任务完成 */
            frame_len = 0U;
            return;
        }
        frame_buf[frame_len++] = byte;
    }
    else
    {
        frame_active = 0U; /* 溢出，丢弃整帧 */
        frame_len = 0U;
    }
}

/* 把待发响应帧真正发出去（命令处理在本任务里，ISR 不再写发送缓冲）。
 * 双缓冲：tx_buf 为活动槽、tx_buf2 为备用槽；发完活动槽再把备用槽搬过来发。
 * 竞态规避：搬运、发送前置位、发送后清位都在关中断临界区内。
 * 🔴 只在协议任务上下文调用（UartProto_Process / UartProto_PumpDuringArm 都在这个任务里）。 */
static void proto_flush_tx(void)
{
    UART_HandleTypeDef *dst;

    while (1)
    {
        __disable_irq();
        if (tx_pending2 != 0U && tx_pending == 0U)
        {
            uint16_t i2;
            for (i2 = 0U; i2 < tx_len2; i2++) tx_buf[i2] = tx_buf2[i2];
            tx_len = tx_len2;
            tx_huart = tx_huart2;      /* 目标也一起搬过来，别发错口 */
            tx_huart2 = NULL;
            tx_pending2 = 0U;
            tx_pending = 1U;
        }
        if (tx_pending == 0U || tx_huart == NULL)
        {
            __enable_irq();
            return;
        }
        dst = tx_huart;                /* 发送期间用槽里的目标，不再看全局 proto_tx_huart */
        tx_pending = 0U;
        tx_busy = 1U;
        __enable_irq();

        /* 目标是 USART1 时与 PrintTask 的 printf 共用 print_lock，
         * 避免响应帧插进周期打印中间。 */
        if (dst->Instance == USART1)
        {
            osMutexAcquire(print_lock, osWaitForever);
            HAL_UART_Transmit(dst, tx_buf, tx_len, 50);
            osMutexRelease(print_lock);
        }
        else
        {
            HAL_UART_Transmit(dst, tx_buf, tx_len, 50);
        }

        __disable_irq();
        tx_busy = 0U;
        __enable_irq();
    }
}

void UartProto_Process(void)
{
    char buf[PROTO_BUF_SIZE];
    uint16_t len;
    UART_HandleTypeDef *src;
    uint8_t idx;

    /* 1. 取走 ISR 收进队列的帧并解析分发（一次把队列排空，连发命令不会互相压）。
     * 解析期间保持中断开启：sb_query() 的 30ms 收包超时靠 HAL_GetTick()，关中断会冻结 tick。
     * 队列由 proto_q_pop 在临界区里出队，ISR 只往 head 上追写，不会读到半帧。
     * 🔴 每条解析完**立刻发走**（proto_flush_tx）：一条命令只产生一条应答，发走再解析下一条，
     *    所以任一时刻最多一帧在等发 —— 连发命令/多控制源时不会出现「后一条覆盖前一条」。
     *    顺带好处：第一条应答不用等后面那条长命令（$ARM,POS 可能几百 ms）解析完才出去。 */
    while (proto_q_pop(buf, &len, &src))
    {
        proto_parse_buffer(buf, len, src);   /* 会阻塞在 $ARM 的等验证里，属设计如此 */
        proto_flush_tx();
    }

    for (idx = 0U; idx < proto_uart_count; idx++)
    {
        if (rx_restart_pending[idx] != 0U)
        {
            rx_restart_pending[idx] = 0U;
            if (HAL_UART_Receive_IT(proto_huarts[idx], &rx_byte[idx], 1U) != HAL_OK)
            {
                rx_restart_pending[idx] = 1U;
            }
        }
    }

    proto_flush_tx();
}

/* ---------- 臂动作期间的「帧泵」 ----------
 * 由 arm_wait_job() 每 20ms 调一次（arm_robot.c 通过 ARM_SetPumpHook 注册，main.c 里接上）。
 * 为什么需要：$ARM,POS/J/HOME 要阻塞到回读验证结束（长行程可达秒级），
 * 这期间如果没人排空队列：
 *   ① 运动中发的 $ARM,STOP 只能在验证结束后才被处理 —— 急停等于没有；
 *   ② 底盘 $CAR,VEL 500ms 心跳会被攒成一堆，底盘看门狗超时自动刹停。
 *
 * 白名单只有「与臂无关、且立刻能做完」的四类：
 *   ARM,STOP（急停，必须穿透）、CAR,...（底盘/心跳）、PING、STOP（底盘停）。
 * 其余命令（ARM,READ / ARM,J / ARM,JD / ARM,POS / ARM,HOME ...）一律回 ERR,4「正在执行上一条」：
 *   不执行、也不排队 —— 排队会在松手后突然补跑一堆旧命令，比报忙危险得多。
 *
 * 返回 1 表示这一轮泵到了 ARM,STOP（arm_robot 侧另有自己的 stop_gen 判定中止，不依赖返回值）。
 * 🔴 防重入：本函数会在「外层帧的解析栈」里被调用（arm_wait_job ← ARM_Exec ← proto_parse_buffer），
 *    所以自带一把 pumping 闸；嵌套进来直接返回 0，绝不再排空队列。 */
uint8_t UartProto_PumpDuringArm(void)
{
    static uint8_t pumping = 0U;
    char buf[PROTO_BUF_SIZE];
    uint16_t len;
    UART_HandleTypeDef *src;
    UART_HandleTypeDef *prev_tx;
    uint8_t saw_stop = 0U;
    uint8_t is_arm_stop;
    uint8_t is_car;
    uint8_t is_ping;
    uint8_t is_stop;

    if (pumping != 0U) return 0U;
    pumping = 1U;

    while (proto_q_pop(buf, &len, &src))
    {
        /* 精确到「字段边界」：buf 是原始帧，免校验帧以 '\0' 结尾，严格帧后面是 '*CK'。
         * 只比前缀会把 "ARM,STOPX" 这种非法命令也当急停放进来（虽然后面仍会回 ERR,2，
         * 但白名单语义就脏了）。 */
        is_arm_stop = (strncmp(buf, "ARM,STOP", 8U) == 0U) &&
                      (buf[8] == '\0' || buf[8] == '*');
        is_car      = (strncmp(buf, "CAR", 3U) == 0U) && (buf[3] == ',');
        is_ping     = (strncmp(buf, "PING", 4U) == 0U) &&
                      (buf[4] == '\0' || buf[4] == '*');
        is_stop     = (strncmp(buf, "STOP", 4U) == 0U) &&
                      (buf[4] == '\0' || buf[4] == '*');

        if (is_arm_stop)
        {
            saw_stop = 1U;
            proto_parse_buffer(buf, len, src);       /* 正常校验+分发，回 OK,ARM,STOP */
        }
        else if (is_car || is_ping || is_stop)
        {
            proto_parse_buffer(buf, len, src);       /* 与臂无关，无阻塞 */
        }
        else
        {
            /* 直接回 ERR,4 不解析：save/restore 防止把外层命令的应答目标改掉。
             * 回显用的是**这条被拒的帧**（buf/len），不是外层命令 —— 这样发命令的主机
             * （语音网关/串口助手/ESP32）能认出这条 ERR,4 是自己的，而正在等回帧的
             * 网页按「回显 == 我发的」会把它丢掉，不会误判成自己被中断。 */
            prev_tx = proto_tx_huart;
            proto_tx_huart = src;
            proto_send_err_raw(4U, buf, len);        /* 忙：不排队、不执行 */
            proto_tx_huart = prev_tx;
        }
        proto_flush_tx();                            /* 每条都立刻发，避免 2 槽发送缓冲被塞满 */
    }

    pumping = 0U;
    return saw_stop;
}

void UartProto_SetStreamLog(uint8_t enable)
{
    stream_log_enabled = (enable != 0U) ? 1U : 0U;
}

uint8_t UartProto_GetStreamLog(void)
{
    return stream_log_enabled;
}

/* ---------- HAL 回调：UART1/UART2 收满 1 字节 ---------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t idx;

    if (huart->Instance != USART1 && huart->Instance != USART2) return;

    for (idx = 0U; idx < proto_uart_count; idx++)
    {
        if (proto_huarts[idx] == huart) break;
    }
    if (idx >= proto_uart_count) return;

    if (rx_byte[idx] == '$')
    {
        frame_src = huart; /* 记录本帧来源，解析后把响应发回这里 */
    }
    UartProto_HandleByte(rx_byte[idx]);

    if (HAL_UART_Receive_IT(huart, &rx_byte[idx], 1U) != HAL_OK)
    {
        rx_restart_pending[idx] = 1U;
    }
}

/* ---------- HAL 回调：UART 错误（ORE 溢出 / NE 噪声 / FE 帧错 / PE 校验错） ----------
 *
 * 【为什么必须有这个函数】
 * HAL 在 UART_IRQHandler 里一旦检测到 ORE（接收溢出），会走 "blocking error" 分支
 * （stm32f4xx_hal_uart.c:2416-2421），先调 UART_EndRxTransfer()，而它会把
 * CR1 的 RXNEIE|PEIE（:3373）和 CR3 的 EIE（:3374）三个中断位全部清掉，
 * 再把 RxState 置为 READY（:3383）。随后 HAL 调用本回调 —— 而 HAL 自带的实现是
 * __weak 空函数（:2679），什么都不做。
 *
 * 【不这么写会怎样】
 * RXNE 中断被关掉后，HAL_UART_RxCpltCallback 再也不会被触发；
 * 而本文件的重挂机制（UartProto_Process 里的 :652-661）依赖 rx_restart_pending，
 * 这个标志只有在 RxCplt（:765）里才会置 1 —— 三条路同时断掉。
 * 结果：USART1 永久收不到任何字节，但 CPU 照常跑、PWM 照常输出、TX 照常能发，
 * 表现为「臂不动、没复位、PING 毫无回应」，只能断电重启才能恢复。
 * 这是 STM32 HAL 的经典坑，现场表现为「莫名其妙就再也收不到命令了」。
 *
 * 【为什么必须先清 ORE 再重挂】
 * HAL 只把 ORE 记进 ErrorCode（:2401），并不主动清硬件标志（唯一的例外是
 * 「ORE 同时伴随 RXNE」时，:2410 的 UART_Receive_IT() 读 DR 会顺带把它清掉）。
 * 若纯 ORE 场景下不清就重挂，下一次中断进来时 SR 里的 ORE 仍为 1，
 * 会立刻再次判定 blocking、再关一次中断，变成「刚挂上就被关掉」的死循环。
 *
 * 【为什么只在 RxState==READY 时才重挂】
 * 非 ORE 的轻度错误（NE/FE/PE）走 HAL 的 non-blocking 分支（:2464-2477），
 * 中断位没被关、接收仍在进行（RxState 还是 BUSY_RX）。这时再调 Receive_IT
 * 只会拿到 HAL_BUSY，虽然无害但没必要，判一下状态更干净。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    uint8_t idx;

    if (huart->Instance != USART1 && huart->Instance != USART2) return;

    /* 找到这个串口在协议里的下标（拿对应的单字节接收缓冲 rx_byte[idx]） */
    for (idx = 0U; idx < proto_uart_count; idx++)
    {
        if (proto_huarts[idx] == huart) break;
    }
    if (idx >= proto_uart_count) return;

    /* 只有 ORE 需要清硬件标志。__HAL_UART_CLEAR_OREFLAG 的实现是「读 SR + 读 DR」，
     * 读 DR 会把当前字节取走，所以不能无条件调用：
     *   ① NE/FE/PE 时 DR 里可能是有效数据，乱读就丢字节；
     *   ② 若本次 ORE 同时伴随 RXNE，HAL 已在 UART_Receive_IT()（:2410）里读过 DR，
     *      硬件 ORE 位其实已被「读 SR + 读 DR」的时序清掉。这时再读一次 DR，
     *      可能把刚到达的下一个字节吃掉。
     * 所以先用 SR 判硬件位（只读 SR，不动 DR），真的还挂着才清。 */
    if ((huart->ErrorCode & HAL_UART_ERROR_ORE) != 0U)
    {
        if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE) != RESET)
        {
            __HAL_UART_CLEAR_OREFLAG(huart);
        }
    }
    huart->ErrorCode = HAL_UART_ERROR_NONE;

    /* blocking 错误已被 HAL 置回 READY ⇒ 说明中断被关了，重新挂上单字节接收。
     * 说明：HAL_UART_Receive_IT() 内部只判 RxState==READY（hal_uart.c:1350），
     * 不取 HAL 锁、也不和 TX 仲裁，不会因为 printf 正在发送就失败；
     * 这里刚判过 READY，正常情况必然成功。保留 pending 兜底是防御未来改动。 */
    if (huart->RxState == HAL_UART_STATE_READY)
    {
        if (HAL_UART_Receive_IT(huart, &rx_byte[idx], 1U) != HAL_OK)
        {
            rx_restart_pending[idx] = 1U;
        }
    }
}
