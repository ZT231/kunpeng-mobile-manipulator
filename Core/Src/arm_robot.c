/**
 * arm_robot.c — 机械臂控制层（六轴总线舵机，USART3 / PB10=TX + PB11=RX）
 *
 * 【命令一览】（完整帧形如 $ARM,<子命令>[,参数...]*CK\r\n，CK = $ 与 * 之间字节的 XOR）
 *   免校验写法：整帧不带 `*CK` 也能执行（供串口助手手工敲命令、免算校验码），
 *   但必须带回车换行；规则与错误码见 uart_protocol.c 头注释。
 *   $ARM,POS,<p1>,<p2>,<p3>,<p4>,<p5>,<p6>[,<ms>]  六轴同步移动，位置单位 0~1000，ms 默认 800
 *   $ARM,J,<轴号1~6>,<位置>[,<ms>]                单轴移动（J5 自动走背隙补偿，ms 默认 500）
 *   $ARM,JD,<轴号1~6>,<位置>[,<ms>]               拖动单轴（不验证！只保证目标已投递，ms 默认 200）
 *   $ARM,HOME[,<ms>]                              六轴回零位（475/514/289/677/465/681）
 *   $ARM,STOP                                     六轴原地停（暂停，$ARM,RESUME 继续；运动中发也生效，最坏 ~20ms）
 *   $ARM,RESUME                                   解除 STOP 的暂停
 *   $ARM,READ                                     回 $OK,POS,<p1>,...,<p6>
 *   $ARM,TEMP                                     回 $OK,TEMP,<t1>,...,<t6>（℃）
 *   $ARM,VIN                                      回 $OK,VIN,<mv1>,...,<mv6>（mV）
 *   $ARM,RAW,<轴号1~6>[,<窗口ms 10~300>]          回 $OK,RAW,id=,n=,tx=,<hex>（原始字节嗅探，排障用）
 *   $ARM,SOFF,<轴号1~6>[,<偏差-125~125>]          读/写该轴舵机内部角度偏差（零位物理修正，掉电保存）
 *   $ARM,CLRFAULT                                 清过温锁停（须温度已回落）
 *
 * 【回帧语义 · 零误导】POS/J/HOME 不再「受理即回 OK」：下发动作后等待 ArmTask 回读验证，
 *   只有确认舵机真的产生了位移（或本来就已在目标位）才回 OK；否则回真实错误码。
 *   注意 OK 只保证「动了」，不保证「已到位」——判断到位仍要看 $ARM,READ 的读数
 *   （回读在动作后按 ms 等比等待再验：ms+150ms、封顶 3s，长行程也能走完再判）。
 *   唯一的例外是 $ARM,JD（拖动）：它**不做验证**，OK 只代表「目标已并入邮箱」，
 *   拖动收尾必须补一条实名 $ARM,J 才能拿到真实结果 —— 理由见下面 JD 分支的注释。
 *     $ERR,4 = 作业忙/超时未完成/被 $ARM,STOP 中断
 *     $ERR,5 = 设备故障/过温锁停
 *     $ERR,6 = 舵机总线无应答（离线/线断/供电/转接板接线）
 *     $ERR,7 = 舵机在线但位置没动（堵转/命令没进总线）
 *
 * 【急停语义】$ARM,STOP 会 ++s_stop_gen（单调递增的「代数」），正在执行/等待的运动命令
 *   看到代数变了就中止并回 ERR,4；STOP 自己回 OK,ARM,STOP。不是「STOP 抢走了回帧」——
 *   两条命令各回各的帧，谁也不会把「已停」说成「运动成功」。
 *
 * 【位置语义】全部是舵机原始位置单位（0~1000 ↔ 0~240°，1 单位 = 0.24°），
 * 不是角度。零位/方向换算在鲲鹏侧 arm_params.json（joints 的 pos_zero 与 dir），
 * 固件只负责把「已知零位的原始位置」忠实执行，不在 MCU 里重复一遍运动学。
 * 超出本轴软限位（通用 10~990，J6 300~681）的目标会被**钳到限位上执行**、不报错
 * （这是限位生效，不是堵转）；只有超出 0~1000 控制行程才算参数错 $ERR,3。
 * 回读验证比的也是钳位后的有效目标，所以「给 J6 一个 800」不会被误判成 ERR,7。
 */
#include "arm_robot.h"
#include <stdio.h>
#include <string.h>

/* ================= 内部状态 ================= */

static SB_Handle s_sb;                 /* 六轴档案（位置/温度/电压/在线/故障） */

/* 作业邮箱：生产者 = ProtocolTask（ARM_Exec），消费者 = ArmTask（ARM_TaskTick）。
 *
 * 握手靠两条序号，不靠「一个 done 标志」：
 *   投递时 s_job_seq++ 并记下本次 seq；ArmTask 收尾写 s_job_ack_seq = 它开始执行时看到的 seq。
 *   协议任务等「ack_seq == 自己的 seq」才算完成。
 * 🔴 为什么必须这样：拖动 $ARM,JD 允许被下一条实名 $ARM,J/POS/HOME 抢占，
 *   抢占时旧作业（DRAG）和它自己的收尾会交叠。若只用一个 done 位，旧作业的收尾
 *   会把 done 置 1，协议任务立刻拿到旧 result 并回 OK —— 新命令根本没执行却报成功。
 *   序号一比，旧 ack 满足不了新 seq，协议任务会继续等到新作业真跑完。
 */
typedef enum {
    ARM_JOB_NONE = 0,
    ARM_JOB_MOVE_ALL,
    ARM_JOB_MOVE_ONE,
    ARM_JOB_DRAG,       /* 拖动：只发目标，不读起点、不 settle、不验证 */
    ARM_JOB_HOME
} ARM_Job;

static volatile uint8_t  s_job_kind;                 /* ARM_Job */
static volatile uint8_t  s_job_busy;                 /* 1=作业在邮箱里（待执行/执行中），0=空闲可投递 */
static volatile uint8_t  s_job_joint;                /* 单轴作业的轴号 0~5 */
static volatile uint16_t s_job_pos[SB_JOINT_NUM];    /* 六轴作业的目标位置 */
static volatile uint16_t s_job_ms;                   /* 运动时间 */

/* 作业执行结果 + 序号握手（见上面注释）
 * 🔴 seq 必须是 32 位，不能用 uint16：
 *   $ARM,JD 每帧都 +1，拖动 60ms 一发 ≈ 16 次/秒，65536 次 ≈ 68 分钟连续拖动就回绕。
 *   回绕之后 s_job_ack_seq 里留着的旧值可能正好等于新投递的 seq，arm_wait_job 的
 *   「ack_seq != seq」一进循环就不成立，立刻返回**上一次**的 s_job_result ——
 *   可能是个 OK，而这次的舵机根本没验过。32 位后在 16 次/秒下要约 8.5 年才回绕。 */
static volatile uint8_t  s_job_result;               /* ARM_OK / ARM_ERR_xxx */
static volatile uint32_t s_job_seq;                  /* 每次投递 +1 */
static volatile uint32_t s_job_ack_seq;              /* ArmTask 已完成的那次投递的 seq */

/* ── 急停代数（stop generation）──
 * $ARM,STOP 每执行一次 s_stop_gen++；投递作业时把当时的代数存进邮箱（s_job_gen）。
 * ArmTask 和等待方都比「当前代数 == 我的代数」，不等就中止：
 *   · 等待方（协议任务）立刻回 ERR,4，不必等到 2.5×ms+2.5s 的硬超时；
 *   · 执行方（ArmTask）在下发前 / settle 中 / J5 第二段等待中都能停下来。
 * 🔴 为什么用「代数」而不是「一个 STOP 标志位」：标志位需要有人清，
 *    等待方清了、ArmTask 就再也看不见；ArmTask 清了、下一次 STOP 又可能被漏。
 *    单调递增的代数没有「谁清」的问题，谁比对谁生效，天然可重入。 */
static volatile uint32_t s_stop_gen;
static volatile uint32_t s_job_gen;                  /* 本次投递时的 s_stop_gen */

/* 正在执行的作业所用的代数（只由 ArmTask 写）：给 servo_bus 的 J5 中止探针读 */
static volatile uint32_t s_active_gen = 0xFFFFFFFFU;

/* 臂阻塞期间的帧泵钩子：main.c 注册 UartProto_PumpDuringArm（arm_wait_job 每个切片调一次） */
static uint8_t (*s_pump_hook)(void) = NULL;

/* arm_wait_job 的等待切片：20ms 一片。
 * 每片醒来一次去泵串口队列并检查急停代数。20ms 对应「急停最坏延迟」，也是底盘心跳
 * 500ms 的 1/25，丢不掉；比 5ms 省 CPU，比 50ms 跟手。 */
#define ARM_WAIT_SLICE_MS   20U

/* 作业完成事件（二进制信号量，最大计数 1、初值 0）：ArmTask 收尾 Release，协议任务 Acquire。
 * 用它代替「osDelay(2) 死等」——唤醒是即时的，不占 CPU，超时交给内核算。
 * 🔴 创建放在 freertos.c 的 MX_FREERTOS_Init 里、再由 ARM_SetJobSignal 注入：
 *    ARM_Init 在 osKernelInitialize() 之前调用，那时还不能创建内核对象。
 *    没注入（保持 NULL）时 arm_wait_job 自动降级成短轮询，功能不受影响。 */
static osSemaphoreId_t   s_job_sem = NULL;

/* 「真的动了」判据：下发后等舵机开始爬坡再回读，位置变化不足 MIN_STEP 判为没动。
 * 起点离目标 ≤ TARGET_TOL 视为本来就在目标位，不需要动，直接判成功。
 *
 * 🔴 TARGET_TOL 必须 ≥ 上位机的到位容差（kunpeng/robot/action_primitives.py 的
 *    ARRIVE_TOL_POS = 8 位置单位）。否则会出现这种自相矛盾：
 *    上位机认为「差 7 单位 = 已到位」，于是下一步重发同一个目标；固件却按 5 判
 *    「离目标还有 7 > 5，且这次回读位置没变」→ 一路回 ERR,7，整段抓取被判失败。
 *    取 10 = 上位机 8 + 舵机回读抖动 2，两边口径才一致。
 *    MIN_STEP 取 3 与回读抖动同量级，只用来区分「真位移」和「噪声」。 */
#define ARM_MOVE_SETTLE_MIN_MS 150U   /* 启动延迟 + 收尾余量 */
#define ARM_MOVE_SETTLE_MAX_MS 3000U  /* 长行程封顶：再长就按「已在明显移动」判成功，不把协议任务卡死 */
#define ARM_MOVE_MIN_STEP     3U
#define ARM_MOVE_TARGET_TOL   10U

/* 等待上限按本次行程动态算（见 arm_job_timeout_ms）：固定大超时会让 ArmTask 真卡死时
 * 协议任务冻结太久，固定小超时又会误杀长行程。 */
#define ARM_JOB_TIMEOUT_BASE_MS   2500U

/* ---- 拖动（$ARM,JD）的速度约束 ----
 * 固定 200ms 是个坑：网页每 60ms 前移一次目标，舵机永远在追一个「还剩 200ms」的点，
 * 实际速度 ≈ 每帧位移 / 60ms —— 手一快就顶到舵机上限，全速冲、冲过头，内部 PID 再往回拉，
 * 肉眼就是「抽一下」。
 * 🔴 只限时间是不够的（2026-11-28 首轮改完现场仍报「每帧全速」）：限的只是「这一段该用多久」，
 *    目标本身一次还跳几百单位，那一段照样是长行程全速跑。
 *    🔴 更关键的是稳态：如果只按「距上次目标」给 ms，舵机因为滞后、每次实际要走
 *    「距当前位置」更远的一段，稳态速度 = 每帧新增目标 / 60ms，会比设定值高一截。
 *    所以必须让「每帧新增目标」和「速度上限」在 60ms 周期上严格对齐：
 *         STEP_MAX = VMAX × 周期 = 400 × 0.06s = 24 单位
 *    这样每帧最多前移 24，稳态速度就真的压在 400 单位/秒（240° 量程下约 96°/s，
 *    约舵机空载能力的 1/4，留足余量给负载和过温降档），每帧的 ms 也正好落到 60ms 下限，
 *    目标一帧接一帧，舵机始终在「追一个连续前移的点」，不会起停。
 *    · ms 下限 60ms 与网页发送周期对齐；上限 400ms 只在手很慢时兜底（Δ 小于 24 时不会触发）。
 *    · 静默窗口 3s：从最后一帧算，松手 3s 后自动轮询自然恢复。 */
#define ARM_DRAG_VMAX        400U
#define ARM_DRAG_STEP_MAX    24U     /* = VMAX × 网页周期 60ms = 400×0.06，见下方推导 */
#define ARM_DRAG_MIN_MS      60U
#define ARM_DRAG_MAX_MS      400U
#define ARM_DRAG_QUIET_MS    3000U

/* ---- 松手收尾（$ARM,J）的速度约束 ----
 * 拖动期间目标被「单帧 40 单位」钳住，松手那一刻滑杆终点往往还差一大段；
 * 固定 500ms 走完就是一次全速甩（手一松，臂「啪」地冲到位，然后回弹）。
 * 这里按距离给时间，速度压到 600 单位/秒（比拖动快一档，收尾要利落），夹在 300~1200ms。
 * 🔴 上限 1200 不是随手取的：固件那边的超时是 ms*2.5+2.5s = 5.5s，必须小于上位机
 *    _cmd_timeout 的 6.0s，否则上位机先弃权，报一个假的「应答超时」。 */
#define ARM_J_VMAX           600U
#define ARM_J_MIN_MS         300U
#define ARM_J_MAX_MS         1200U

static const uint16_t k_home[SB_JOINT_NUM] = SB_HOME_POS_LIST;

/* ================= 小工具 ================= */

/* 解析十进制无符号整数，跳过前导空格/逗号；成功 1、失败 0。
   与 uart_protocol.c 的同名逻辑保持一致的溢出判定。 */
static int arm_parse_u32(const char **pp, uint32_t *val)
{
    const char *p = *pp;
    uint32_t v = 0U;
    int any = 0;

    while (*p == ' ' || *p == ',') p++;
    if (*p < '0' || *p > '9') return 0;

    while (*p >= '0' && *p <= '9')
    {
        uint32_t digit = (uint32_t)(*p - '0');
        if (v > ((0xFFFFFFFFU - digit) / 10U)) return 0;
        v = v * 10U + digit;
        p++;
        any = 1;
    }

    *val = v;
    *pp = p;
    return any;
}

/* 解析十进制有符号整数（可带一个前导 '-'），跳过空格/逗号；成功 1、失败 0。
   专给 $ARM,SOFF 用：角度偏差的合法区间是 -125~125，无符号解析器吃不下负号。 */
static int arm_parse_i32(const char **pp, int32_t *val)
{
    const char *p = *pp;
    uint32_t v = 0U;
    int32_t sign = 1;
    int any = 0;

    while (*p == ' ' || *p == ',') p++;
    if (*p == '-') { sign = -1; p++; }
    else if (*p == '+') { p++; }
    if (*p < '0' || *p > '9') return 0;

    while (*p >= '0' && *p <= '9')
    {
        uint32_t digit = (uint32_t)(*p - '0');
        if (v > ((0x7FFFFFFFU - digit) / 10U)) return 0;
        v = v * 10U + digit;
        p++;
        any = 1;
    }

    *val = (int32_t)v * sign;
    *pp = p;
    return any;
}

/* 取子命令（到下一个逗号为止），p 推进到参数起点 */
static void arm_sub(const char **pp, char *sub, uint8_t sub_max)
{
    const char *p = *pp;
    uint8_t i = 0U;

    while (*p != '\0' && *p != ',' && i < (uint8_t)(sub_max - 1U))
    {
        sub[i++] = *p++;
    }
    sub[i] = '\0';
    if (*p == ',') p++;
    *pp = p;
}

/* ================= 作业执行（只在 ArmTask 里跑） ================= */

/* 回读验证单轴是否真的动了：
 *   · 动作前/后读不到 → 无应答（离线/线断/供电问题）
 *   · 起点离目标很近 → 本来就在目标位，判成功
 *   · 回读位置相对起点有明显变化 → 真的动了
 *   · 否则 → 在线但没动（堵转/命令没进总线） */
static int arm_verify_joint(uint8_t joint, uint16_t target, uint16_t p0, uint8_t p0_ok)
{
    uint16_t p1 = 0U;
    int32_t d0, d1, d2;

    if (p0_ok == 0U) return ARM_ERR_NO_RESPONSE;

    d0 = (int32_t)p0 - (int32_t)target;      /* 起点离目标 */
    if (d0 < 0) d0 = -d0;
    /* 起点本来就在目标附近 ⇒ 不需要动，也不必再花 30ms 回读一次。
       多轴 POS 里通常有 4~5 轴是这种「不动」的轴，这一步能省掉大半验证耗时。 */
    if (d0 <= ARM_MOVE_TARGET_TOL) return ARM_OK;

    if (SB_ReadPos(&s_sb, joint, &p1) != SB_OK) return ARM_ERR_NO_RESPONSE;

    d1 = (int32_t)p1 - (int32_t)p0;          /* 实际移动量 */
    if (d1 < 0) d1 = -d1;
    d2 = (int32_t)p1 - (int32_t)target;      /* 当前离目标 */
    if (d2 < 0) d2 = -d2;

    if (d2 <= ARM_MOVE_TARGET_TOL) return ARM_OK;   /* 已经到达目标 */
    if (d1 >= ARM_MOVE_MIN_STEP)   return ARM_OK;   /* 真的在动 */
    return ARM_ERR_NO_MOVE;
}

/* 驱动层返回值 → $ERR 码（只有这一处映射，避免每处各写一遍后跑偏）：
 *   SB_OK             → 0
 *   SB_ERR_FAULT_LOCK → 5  过温锁停/故障（**绝不能落到 7**，那是「在线但没动」，
 *                          会把人引去查堵转，而真实原因是温度保护把动作拒了）
 *   SB_ERR_ABORT      → 4  被 $ARM,STOP 中断（不是故障，也不是没动）
 *   SB_ERR_PARAM/LIMIT→ 3  参数错（轴号/位置超出 0~1000 控制行程）
 *   其余(TX/RX/OFFLINE) → 6 总线层没发出去/没应答（查线/供电/转接板） */
static uint8_t arm_map_sb(int rc)
{
    if (rc == SB_OK) return ARM_OK;
    if (rc == SB_ERR_FAULT_LOCK) return ARM_ERR_FAULT;
    if (rc == SB_ERR_ABORT) return ARM_ERR_BUSY;
    if ((rc == SB_ERR_PARAM) || (rc == SB_ERR_LIMIT)) return ARM_ERR_PARAM;
    return ARM_ERR_NO_RESPONSE;
}

/* 中止探针（注册给 servo_bus.c）：**只在「有作业正在执行」时才比较代数**。
 * 0xFFFFFFFF 是「没有作业在跑」的哨兵（ARM_Init 与 arm_job_finish 都会复位成它）：
 *   · 调度器启动前、或调度结束后的调试调用 SB_MovePos/SB_MoveAll 时，探针是惰性的，不会被误判成中止
 *     —— 驱动层仍然不依赖 arm_robot 的作业状态；
 *   · 作业执行中（s_active_gen 已置成本次代数）才真正比较：代数变了就说明来了 $ARM,STOP。 */
static uint8_t arm_abort_probe(void)
{
    if (s_active_gen == 0xFFFFFFFFU) return 0U;
    return (s_stop_gen != s_active_gen) ? 1U : 0U;
}

/* 作业收尾：写结果 → 写 ack_seq → （没被抢占时）释放 busy → 唤醒等着的协议任务。
 * 🔴 这三步（写 result / 写 ack_seq / 清 busy）必须在一段临界区里完成：
 *    协议任务（Normal）优先级高于 ArmTask（BelowNormal），会在任意指令边界抢占。若「判 s_job_seq == seq」
 *    和「busy = 0」之间被插入投递，就会把新作业的 busy 清掉 —— 新作业凭空消失，
 *    协议任务等不到 ack、到点（2.5×ms+2.5s）报 ERR,4。临界区只有几条赋值，纳秒级，不影响串口。
 * 🔴 Release 一定放在临界区**外面**：FreeRTOS 的信号量 API 会触发调度，
 *    在关中断/临界区里调用是非法用法。 */
static void arm_job_finish(uint8_t result, uint32_t seq)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_job_result  = result;
    s_job_ack_seq = seq;
    if (s_job_seq == seq) s_job_busy = 0U;   /* 已被新作业抢走 busy 就绝不能清 */
    /* 本次执行结束：把中止探针复位成「没有作业在跑」的哨兵。
     * 必须在临界区里（与 s_stop_gen 的读保持一致的可见性），
     * 否则刚收尾的作业和下一次投递之间，探针可能拿旧代数误判一次。 */
    s_active_gen  = 0xFFFFFFFFU;
    __set_PRIMASK(primask);

    if (s_job_sem != NULL) (void)osSemaphoreRelease(s_job_sem);   /* 计数已满返回 osErrorResource，忽略即可 */
}

/* 投递作业（协议任务侧）。返回 ARM_OK 表示已投递并把本次 seq 写入 *pseq；ARM_ERR_BUSY 表示忙。
 * 🔴 「清 busy → 写参数 → 置 busy」必须在同一段临界区里：ArmTask 收尾时也在这段里判 seq，
 *    否则会出现两种错：① ArmTask 读到「新 kind + 旧位置」的半套参数（会动到错误位置）；
 *    ② 收尾把新作业的 busy 清掉（作业凭空消失）。临界区只有十来条赋值，微秒级。
 * 🔴 目标在这里**统一钳位**（SB_ClampPos）：邮箱里存的一定是「实际会下发的有效目标」，
 *    验证环节才有一致的参照物（否则超限目标会误报 ERR,7，见 servo_bus.h 的说明）。
 *    SB_ClampPos 是纯算术、不取锁不碰总线，放在临界区里安全。 */
static int arm_job_post(uint8_t kind, uint8_t joint, const uint16_t pos[],
                        uint16_t ms, uint32_t *pseq, uint32_t *pgen)
{
    uint32_t primask;
    uint8_t i;

    primask = __get_PRIMASK();
    __disable_irq();

    /* 拖动作业允许被实名命令抢占（拖动本就「随时可被覆盖」）；JD 之间不互相抢。 */
    if (s_job_busy && (s_job_kind == ARM_JOB_DRAG) && (kind != ARM_JOB_DRAG)) s_job_busy = 0U;
    if (s_job_busy) { __set_PRIMASK(primask); return ARM_ERR_BUSY; }

    s_job_result = ARM_ERR_FAULT;
    s_job_kind   = kind;
    s_job_joint  = joint;
    if ((kind == ARM_JOB_MOVE_ONE) || (kind == ARM_JOB_DRAG)) {
        s_job_pos[joint] = SB_ClampPos(&s_sb, joint, pos[joint]);  /* 单轴作业只认自己那一格，不去碰别的轴 */
    } else {
        for (i = 0U; i < SB_JOINT_NUM; i++) s_job_pos[i] = SB_ClampPos(&s_sb, i, pos[i]);
    }
    s_job_ms = ms;
    s_job_gen = s_stop_gen;                   /* 记下投递时的急停代数：STOP 一来就作废 */
    *pseq = s_job_seq + 1U;
    s_job_seq = *pseq;
    if (pgen != NULL) *pgen = s_job_gen;      /* 等待方要拿同一份代数比，不能事后再读全局（会被新 STOP 覆盖） */
    s_job_busy = 1U;                          /* 最后一步才「可见」 */

    __set_PRIMASK(primask);
    return ARM_OK;
}

static void arm_run_job(void)
{
    uint8_t kind, i, joint;
    uint16_t t;                       /* 🔴 必须 16 位：settle 最大 3000ms、10ms 一片要跑 300 次，
                                         用 uint8_t 到 256 就回绕成 0，等待永远结束不了（死循环） */
    uint32_t seq, gen;
    uint16_t pos[SB_JOINT_NUM];
    uint16_t p0[SB_JOINT_NUM];
    uint8_t  p0_ok[SB_JOINT_NUM];
    uint16_t p, ms;
    uint16_t settle;
    uint32_t primask;
    int rc = ARM_OK;
    int move_rc = SB_OK;

    if (s_job_busy == 0U) return;

    /* 作业参数一次性快照到局部：之后的 I/O 只用局部值，不再反复读 volatile 全局。
     * seq 一起快照：收尾时要用「我这次执行的是哪一次投递」去 ack，而不是当前 s_job_seq。
     * gen（投递时的急停代数）也一起快照：执行全程用它判断「中途有没有来 STOP」。
     * 🔴 整段快照也必须在临界区内，否则会被协议任务的抢占投递撕成「新 kind + 旧位置」。 */
    primask = __get_PRIMASK();
    __disable_irq();
    if (s_job_busy == 0U) { __set_PRIMASK(primask); return; }
    kind = s_job_kind;
    ms = s_job_ms;
    seq = s_job_seq;
    gen = s_job_gen;
    joint = s_job_joint;      /* 🔴 轴号也要快照：被抢占时 s_job_joint 会立刻变成新作业的轴 */
    for (i = 0U; i < SB_JOINT_NUM; i++) pos[i] = s_job_pos[i];

    /* 投递后、还没动手就先被 STOP 作废：一步都别动，直接如实收尾（4=被中断）。
     * 🔴 这个代数检查与下面的 s_active_gen 赋值必须在**同一段临界区**里：
     *    s_active_gen 是 J5 两段式探针的依据，若赋值落在临界区外，
     *    STOP（协议任务，能抢占 ArmTask）就可能插在「检查通过」与「探针生效」之间 ——
     *    那段时间探针看到的还是「没有作业在跑」，会放过这一帧。窗口只有纳秒级，但没必要留。 */
    if (s_stop_gen != gen) {
        __set_PRIMASK(primask);
        arm_job_finish(ARM_ERR_BUSY, seq);   /* 收尾要在临界区外：里面要 Release 信号量 */
        return;
    }
    s_active_gen = gen;       /* 给 J5 两段式的中止探针用 */
    __set_PRIMASK(primask);

    /* ---- 拖动：唯一的「不验证」路径 ----
     * 不读起点、不等 settle、不回读 —— 每条只花一次组帧发送（~1ms），
     * 这样 60ms 一发的滑杆帧能全部进来，不会被 150ms 的验证窗口挡掉。
     * 代价：这里回不了「动没动」，所以 JD 的回帧只表示「目标已并入邮箱」，
     * 拖动结束后必须再发一条实名 $ARM,J 来要真实结果。 */
    if (kind == ARM_JOB_DRAG)
    {
        i = joint;
        /* 🔴 再查一次代数：上面那段临界区之外到这一句之间（~几百 ns）仍可能被 STOP 抢占。
         *    SB_MoveFast 不像 SB_MovePos/SB_MoveAll 那样自带探针，所以这里自己挡一次 ——
         *    保证「本条作业投递之后才来的 STOP」不会在它后面再发出一条移动帧。
         *    注意：STOP **之后**才到的拖动帧已经在 ARM_Exec 里刷新过 s_job_gen，
         *    gen 与 s_stop_gen 相等，不会被这一句误杀（那是新命令，该走）。 */
        if (s_stop_gen != gen) {
            arm_job_finish(ARM_ERR_BUSY, seq);
            return;
        }
        rc = SB_MoveFast(&s_sb, i, pos[i], ms);
        arm_job_finish(arm_map_sb(rc), seq);   /* 结果无人等，但码仍要如实（诊断/日志用） */
        return;
    }

    /* 动作前读一次真实位置：既是「在线」证明，也是「动没动」的基准 */
    for (i = 0U; i < SB_JOINT_NUM; i++) {
        p0[i] = s_sb.j[i].pos;
        p0_ok[i] = 0U;
    }
    if (kind == ARM_JOB_MOVE_ONE) {
        i = joint;
        p = 0U;
        if (SB_ReadPos(&s_sb, i, &p) == SB_OK) { p0[i] = p; p0_ok[i] = 1U; }
    } else {
        for (i = 0U; i < SB_JOINT_NUM; i++) {
            p = 0U;
            if (SB_ReadPos(&s_sb, i, &p) == SB_OK) { p0[i] = p; p0_ok[i] = 1U; }
        }
    }

    switch (kind)
    {
    case ARM_JOB_MOVE_ALL:
    case ARM_JOB_HOME:
        /* HOME 也用快照 pos[]（= 钳位后的 k_home）：让「下发的」和「拿来回读验证的」
           是同一份数组，不给以后改零位留口径分叉。 */
        move_rc = SB_MoveAll(&s_sb, pos, ms);
        break;

    case ARM_JOB_MOVE_ONE:
        /* 单轴走 SB_MovePos：J5 会做背隙补偿两段式，这里阻塞是设计如此 */
        move_rc = SB_MovePos(&s_sb, i, pos[i], ms);
        break;

    default:
        break;
    }

    /* 🔴 下发这一步就失败时，绝不能继续往下做「动没动」的验证：
       那样会把「过温锁停拒收」（5）判成「在线但没动」（7），排障方向直接被带偏。 */
    if (move_rc != SB_OK) {
        arm_job_finish(arm_map_sb(move_rc), seq);
        return;
    }

    /* 等舵机把这一段行程走完再验证。
       🔴 固定 80ms 是错的（2026-11-28 实测踩到）：SB_MoveAll / SB_MoveFast 都是
          「发一帧立刻返回」，舵机按 time_ms 匀速靠近目标，80ms 只走了 8%；
          位移往往还不到 ARM_MOVE_MIN_STEP(3)，而 d2 又大于 TARGET_TOL(10)，
          于是必然落进「在线但没动」→ ERR,7。
          症状极具误导性：$ARM,HOME 明明六轴都转到位了，回包却两次都是 7，
          现场看着「舵机在动」和「回复说没动」互相矛盾。
          这里改成按 ms 等比等满（+150ms 覆盖启动延迟与收尾），
          并封顶 ARM_MOVE_SETTLE_MAX_MS：超过封顶时舵机已明显移动，
          d1 自然 ≥ ARM_MOVE_MIN_STEP，验证仍会判成功。
       🔴 用 osDelay 而不是 HAL_Delay：HAL_Delay 是忙等，会占满 CPU、饿死空闲任务；
       🔴 切成 10ms 一片、每片查急停代数：$ARM,STOP 在这段等待里也要能叫停。 */
    settle = (ms > (ARM_MOVE_SETTLE_MAX_MS - ARM_MOVE_SETTLE_MIN_MS))
           ? (uint16_t)(ARM_MOVE_SETTLE_MAX_MS - ARM_MOVE_SETTLE_MIN_MS)
           : ms;
    settle = (uint16_t)(settle + ARM_MOVE_SETTLE_MIN_MS);

    for (t = 0U; ((uint32_t)t * 10U) < (uint32_t)settle; t++)
    {
        osDelay(10U);
        if (s_stop_gen != gen) {
            arm_job_finish(ARM_ERR_BUSY, seq);
            return;
        }
    }

    /* 逐轴回读验证：单轴只验目标轴，多轴验全部 */
    switch (kind)
    {
    case ARM_JOB_MOVE_ONE:
        rc = arm_verify_joint(i, pos[i], p0[i], p0_ok[i]);
        break;

    case ARM_JOB_MOVE_ALL:
    case ARM_JOB_HOME:
        for (i = 0U; i < SB_JOINT_NUM; i++) {
            int r = arm_verify_joint(i, pos[i], p0[i], p0_ok[i]);
            if (r != ARM_OK) {
                /* 保留第一个错误；无应答比没动更严重，优先报无应答 */
                if (rc == ARM_OK || r == ARM_ERR_NO_RESPONSE) rc = r;
            }
        }
        break;

    default:
        break;
    }

    /* 收尾（arm_job_finish 内含临界区）。
     * 🔴 **不能在这里改 s_job_kind**：拖动被实名命令抢占时，协议任务会清 busy 后
     *    立刻投递新作业（kind 已是新的），若本任务把 kind 写成 NONE，新作业会被
     *    当成「无类型」跳过。busy 是唯一的「有活干」标志，kind 只由投递方写。 */
    arm_job_finish((uint8_t)rc, seq);
}

/* ================= 对外 ================= */

void ARM_Init(void)
{
    s_job_kind  = ARM_JOB_NONE;
    s_job_busy  = 0U;
    s_job_joint = 0U;
    s_job_ms    = 0U;
    s_job_result = ARM_OK;
    s_job_seq     = 0U;
    s_job_ack_seq = 0U;
    s_stop_gen    = 0U;
    s_job_gen     = 0U;
    s_active_gen  = 0xFFFFFFFFU;   /* 没有作业在跑：与任何 s_stop_gen 都不等 */
    s_pump_hook   = NULL;
    SB_SetAbortProbe(arm_abort_probe);   /* J5 两段式的中止探针（纯函数指针，调度器启动前设置安全） */
    SB_Init(&s_sb);
}

void ARM_SetJobSignal(osSemaphoreId_t sem)
{
    s_job_sem = sem;      /* 由 freertos.c 在 MX_FREERTOS_Init 里创建后注入；NULL 表示降级轮询 */
}

void ARM_SetPumpHook(uint8_t (*fn)(void))
{
    s_pump_hook = fn;     /* main.c 注入 UartProto_PumpDuringArm；NULL 表示没有泵（退回旧行为） */
}

void ARM_TaskTick(void)
{
    arm_run_job();       /* 有作业先执行（可能阻塞到运动结束） */
    SB_Tick10ms(&s_sb);  /* 再走一拍轮询：位置 1s / 电压 5s / 温度状态机 */
}

/* 本次作业的等待上限：行程部分按**最坏降速档**折算（过温 40% 档时舵机实际用时
   = ms*100/40 = 2.5×ms），再加固定余量（J5 两段式 settle + 6 轴回读最坏 6×30ms + 调度抖动）。
   🔴 不能用 1×ms 或 2×ms：长行程恰好撞上 70℃ 降档时，臂还在走，协议任务就到点回 ERR,4，
      看起来像「作业没执行」。取 2.5 倍后，只有真卡死才会超时。 */
static uint32_t arm_job_timeout_ms(void)
{
    return (((uint32_t)s_job_ms * 5U) / 2U) + ARM_JOB_TIMEOUT_BASE_MS;
}

/* ProtocolTask 投递作业后等待 ArmTask 执行完并回读验证；返回真实结果码。
 * 等的是「ack_seq == 我投递时拿到的 seq」，不是一个全局 done 位 —— 被拖动作业抢先收尾时
 * 旧 ack 满足不了新 seq，绝不会把上一条的结果当成这一条的（见文件头序号握手的说明）。
 * 超时只报 $ERR,4，不动邮箱状态 —— 作业可能仍在执行，此时再发运动命令照样回 4，
 * 直到 ArmTask 真正收尾（避免「报错后机械臂又自己动起来」）。
 *
 * 🔴 等待方式：Acquire 二进制信号量（arm_job_finish 里 Release），不 sleep 轮询。
 *    唤醒是一次调度，等的时候任务真阻塞，超时交给内核算。
 *    tick 频率 1000Hz（configTICK_RATE_HZ），1 tick = 1ms，毫秒数可直接当 timeout 用。
 *
 * 🔴 但**不能一觉睡到超时**（以前就是这样，于是运动中发来的 STOP 只能在回帧后才被看见）。
 *    现在固定 20ms 一片：每片醒来①泵一次串口队列（STOP/底盘心跳），②比一次急停代数。
 *    代价是长行程里每秒多 50 次唤醒，可忽略；换来急停最坏延迟 ≈ 20ms + 一帧停帧时间。
 *
 * 🔴 gen = 投递时记下的急停代数。若 s_stop_gen 变了，说明这期间来过 $ARM,STOP：
 *    立刻返回 4（被中断），把「回帧」留给真正的 STOP 命令（它自己会回 OK,ARM,STOP）。 */
static int arm_wait_job(uint32_t seq, uint32_t gen)
{
    int32_t left = (int32_t)arm_job_timeout_ms();   /* 快照一次，循环里不再读 volatile */

    while (s_job_ack_seq != seq)
    {
        uint32_t t0;
        uint32_t slice;
        int32_t spent;

        if (s_stop_gen != gen) return ARM_ERR_BUSY;          /* 被 $ARM,STOP 中断 */
        if (left <= 0)         return ARM_ERR_BUSY;          /* 真超时 */

        slice = (left < (int32_t)ARM_WAIT_SLICE_MS) ? (uint32_t)left : ARM_WAIT_SLICE_MS;
        t0 = HAL_GetTick();
        if (s_job_sem != NULL) {
            (void)osSemaphoreAcquire(s_job_sem, slice);       /* 超时/残余都靠上面的 seq 复核 */
        } else {
            osDelay(2);                                      /* 降级：信号量没建成时退回短轮询 */
        }

        /* 泵串口队列：这期间到达的 $ARM,STOP 会被立刻执行（并 ++s_stop_gen），
           底盘 $CAR,VEL 心跳也会被应答，不会被攒到看门狗超时。
           返回值不用：急停靠代数判定，与「泵到没泵到」无关。 */
        if (s_pump_hook != NULL) (void)s_pump_hook();

        if (s_stop_gen != gen) return ARM_ERR_BUSY;

        spent = (int32_t)(HAL_GetTick() - t0);
        left -= (spent > 1) ? spent : 1;
    }
    return (int)s_job_result;
}

int ARM_Exec(const char *arg, char *out, uint16_t out_max)
{
    char sub[10];
    const char *p;
    uint32_t v, ms;
    /* 全量清零：J / JD 分支只写自己那一格，其余保持 0（arm_job_post 也只读同下标，
       但清零能让编译器不做「栈数组可能未初始化」的告警，也不留脏值进快照）。 */
    uint16_t pos[SB_JOINT_NUM] = {0U};
    uint32_t seq;
    uint32_t gen = 0U;          /* 本次投递时的急停代数（arm_wait_job 用它判「中途有没有 STOP」） */
    uint32_t primask;           /* JD 覆盖分支的临界区用（以前漏了声明，会直接编译不过） */
    uint8_t i;
    int rc = ARM_OK;

    if (arg == NULL || out == NULL || out_max < 8U) return ARM_ERR_PARAM;

    p = arg;
    arm_sub(&p, sub, sizeof(sub));

    /* ---------- 六轴同步移动 ---------- */
    if (strcmp(sub, "POS") == 0)
    {
        for (i = 0U; i < SB_JOINT_NUM; i++)
        {
            if (!arm_parse_u32(&p, &v) || v > SB_POS_MAX) return ARM_ERR_PARAM;
            pos[i] = (uint16_t)v;
        }
        ms = 800U;
        if (arm_parse_u32(&p, &v))
        {
            if (v > 60000U) return ARM_ERR_PARAM;
            ms = v;
        }
        if (s_sb.fault)    return ARM_ERR_FAULT;
        rc = arm_job_post(ARM_JOB_MOVE_ALL, 0U, pos, (uint16_t)ms, &seq, &gen);
        if (rc != ARM_OK) return rc;          /* 4=忙（拖动作业会被自动抢占，其余要等） */

        rc = arm_wait_job(seq, gen);
        if (rc != ARM_OK) return rc;
        (void)snprintf(out, out_max, "OK,ARM,POS,%u", (unsigned)ms);
        return ARM_OK;
    }

    /* ---------- 单轴移动 ---------- */
    if (strcmp(sub, "J") == 0)
    {
        if (!arm_parse_u32(&p, &v) || v < 1U || v > SB_JOINT_NUM) return ARM_ERR_PARAM;
        i = (uint8_t)(v - 1U);                       /* 上位机用 1~6，内部 0~5 */
        if (!arm_parse_u32(&p, &v) || v > SB_POS_MAX) return ARM_ERR_PARAM;
        pos[i] = (uint16_t)v;
        /* 没带 ms ⇒ 按「钳位后距上次目标的距离」给时间（理由见上方 ARM_J_* 那组宏）。
           带 ms ⇒ 原样尊重，供调试/特殊场景用。 */
        if (arm_parse_u32(&p, &v))
        {
            if (v > 60000U) return ARM_ERR_PARAM;
            ms = v;
        }
        else
        {
            int32_t  d = (int32_t)SB_ClampPos(&s_sb, i, pos[i]) - (int32_t)s_sb.j[i].target;
            uint32_t t;
            if (d < 0) d = -d;
            t = ((uint32_t)d * 1000U) / ARM_J_VMAX;
            if (t < ARM_J_MIN_MS) t = ARM_J_MIN_MS;
            if (t > ARM_J_MAX_MS) t = ARM_J_MAX_MS;
            ms = t;
        }
        if (s_sb.fault)    return ARM_ERR_FAULT;
        rc = arm_job_post(ARM_JOB_MOVE_ONE, i, pos, (uint16_t)ms, &seq, &gen);
        if (rc != ARM_OK) return rc;

        rc = arm_wait_job(seq, gen);
        if (rc != ARM_OK) return rc;
        (void)snprintf(out, out_max, "OK,ARM,J,%u,%u", (unsigned)(i + 1U), (unsigned)ms);
        return ARM_OK;
    }

    /* ---------- 回零 ---------- */
    if (strcmp(sub, "HOME") == 0)
    {
        ms = 1000U;
        if (arm_parse_u32(&p, &v))
        {
            if (v > 60000U) return ARM_ERR_PARAM;
            ms = v;
        }
        if (s_sb.fault) return ARM_ERR_FAULT;
        rc = arm_job_post(ARM_JOB_HOME, 0U, k_home, (uint16_t)ms, &seq, &gen);
        if (rc != ARM_OK) return rc;

        rc = arm_wait_job(seq, gen);
        if (rc != ARM_OK) return rc;
        (void)snprintf(out, out_max, "OK,ARM,HOME,%u", (unsigned)ms);
        return ARM_OK;
    }

    /* ---------- 拖动单轴（不验证，只保证「目标已并入邮箱」） ----------
     * 存在的唯一理由：拖动 60ms 一发，若走实名 $ARM,J 的「回读验证」，
     * 每条要占协议任务 ~150ms（J5 更久），60ms 一发的帧必然被挡在外面
     * （固件会回 ERR,4「正在执行上一条」）→ 手感一顿一顿、还刷满错误提示。
     * 这里只投递、立即回，不等验证；同轴已有作业时直接改目标（最新值胜出），不排队。
     * 🔴 所以它的 OK 只代表「已并入」，不代表「动了」：
     *    拖动结束必须补一条实名 $ARM,J 去要真实结果（它是唯一能回 ERR,6/7 的）。 */
    if (strcmp(sub, "JD") == 0)
    {
        if (!arm_parse_u32(&p, &v) || v < 1U || v > SB_JOINT_NUM) return ARM_ERR_PARAM;
        i = (uint8_t)(v - 1U);
        if (!arm_parse_u32(&p, &v) || v > SB_POS_MAX) return ARM_ERR_PARAM;
        pos[i] = (uint16_t)v;

        /* ① 单帧步长钳位：手猛拖时目标会一次跳几百单位，即使限了速度，那一段仍是长行程
           全速跑。这里只走到「上次目标 ± ARM_DRAG_STEP_MAX」，剩下的由后续帧接力 ——
           臂的表现是「恒定速度追手」，不会甩出去。
           必须在算 ms 之前做：② 的时间要按钳后的真实位移算，否则给了 400ms 却只走 40 单位，
           反而变慢。 */
        {
            int32_t delta = (int32_t)pos[i] - (int32_t)s_sb.j[i].target;
            if (delta > (int32_t)ARM_DRAG_STEP_MAX) {
                pos[i] = (uint16_t)((int32_t)s_sb.j[i].target + (int32_t)ARM_DRAG_STEP_MAX);
            } else if (delta < -(int32_t)ARM_DRAG_STEP_MAX) {
                pos[i] = (uint16_t)((int32_t)s_sb.j[i].target - (int32_t)ARM_DRAG_STEP_MAX);
            }
            /* target ± STEP 可能压到 0 以下（uint16_t 回绕），先按通用安全限位兜一层；
               真正的软限位钳位在 arm_job_post / 覆盖路径里还会再做一次。 */
            if (pos[i] < SB_POS_SAFE_MIN) pos[i] = SB_POS_SAFE_MIN;
            if (pos[i] > SB_POS_SAFE_MAX) pos[i] = SB_POS_SAFE_MAX;
        }

        /* ② 没带 ms ⇒ 按「钳后距上次目标的距离」算时间，把速度压在 ARM_DRAG_VMAX 以下。
           带 ms ⇒ 原样尊重，供调试/特殊场景用。 */
        if (arm_parse_u32(&p, &v))
        {
            if (v == 0U || v > 60000U) return ARM_ERR_PARAM;
            ms = v;
        }
        else
        {
            int32_t  d = (int32_t)pos[i] - (int32_t)s_sb.j[i].target;
            uint32_t t;
            if (d < 0) d = -d;
            t = ((uint32_t)d * 1000U) / ARM_DRAG_VMAX;
            if (t < ARM_DRAG_MIN_MS) t = ARM_DRAG_MIN_MS;
            if (t > ARM_DRAG_MAX_MS) t = ARM_DRAG_MAX_MS;
            ms = t;
        }
        if (s_sb.fault)         return ARM_ERR_FAULT;
        /* 已知离线的轴绝不假装在跟手（在线状态由 1s 轮询维护，刚断线的那 1s 兜不住，
           靠拖动结束的实名 J 兜底） */
        if (!s_sb.j[i].online)  return ARM_ERR_NO_RESPONSE;

        /* 每收一帧就刷新静默窗口：拖动期间不再自动轮询，整段总线让给 JD 连发。
           否则每 1 秒有一轮 25~35ms 的轮询插进来，60ms 一发的目标被堵成
           「密—疏—密」，舵机就跟着一顿一顿（这不是舵机的问题，是喂帧不均匀）。 */
        SB_Quiet(&s_sb, ARM_DRAG_QUIET_MS);

        /* 同轴「拖动作业」在途 ⇒ 只改目标（覆盖），不重投、不排队。
           这是拖动跟手的关键：邮箱里永远只有这一轴的最新位置，60ms 一帧全都能并进去。
           🔴 seq 也 +1：ArmTask 可能已经用旧 seq 正在发这一帧，收尾时发现 seq 变了
              就不清 busy，于是下一拍（≤10ms）会把刚覆盖的新目标再发一次 —— 否则
              覆盖进去的最后一帧会被悄悄丢掉（手感表现为「松手前差一小段」）。
           ⚠ 实名 $ARM,J 在途（MOVE_ONE）时**不覆盖**：那条正在 arm_wait_job 等自己的
              seq，改 seq 会让它等超时（2.5×ms+2.5s）后误报 ERR,4。这时回 4，等它 ~150ms 验完，
              下一帧 JD 自然接上。 */
        primask = __get_PRIMASK();
        __disable_irq();
        if (s_job_busy && (s_job_kind == ARM_JOB_DRAG) && (s_job_joint == i))
        {
            s_job_pos[i] = SB_ClampPos(&s_sb, i, pos[i]);   /* 与投递同一条钳位规则 */
            s_job_ms = (uint16_t)ms;
            s_job_seq = s_job_seq + 1U;
            /* 🔴 代数也要跟着刷新：覆盖进来的这一帧是「STOP 之后才到的新命令」，
               若留着旧的 s_job_gen，ArmTask 下一拍会判「s_stop_gen != gen」而把它当被中断丢掉，
               表现为急停后拖第一下不动（虽然下一帧会自愈，但那是靠运气，不是设计）。
               刷新后 ArmTask 的快照就是当前代数，与「最新值胜出」的语义一致。 */
            s_job_gen = s_stop_gen;
            __set_PRIMASK(primask);
            (void)snprintf(out, out_max, "OK,ARM,JD,%u,%u",
                           (unsigned)(i + 1U), (unsigned)ms);
            return ARM_OK;
        }
        __set_PRIMASK(primask);

        rc = arm_job_post(ARM_JOB_DRAG, i, pos, (uint16_t)ms, &seq, NULL);
        if (rc != ARM_OK) return rc;          /* 别的轴在跑 → 4，不抢 */
        (void)snprintf(out, out_max, "OK,ARM,JD,%u,%u", (unsigned)(i + 1U), (unsigned)ms);
        return ARM_OK;                        /* 刻意不 arm_wait_job()：拖动不等验证 */
    }

    /* ---------- 急停：六轴原地停 ----------
     * 现在它也**能在运动中被执行**：臂动作阻塞期间，arm_wait_job 每 20ms 泵一次串口队列，
     * 泵的白名单里有 ARM,STOP，所以这一行会真的跑到。
     * 🔴 动作顺序：先 ++s_stop_gen（让等着的运动命令立刻作废、让 ArmTask 的中止探针生效），
     *    再发六轴停帧，最后才回帧。
     * 🔴 不动作业邮箱：作业的收尾仍由 ArmTask 自己完成（它会看到代数变了，回 4）。
     *    这里若强行清 busy，协议任务会立刻投递新作业，而 ArmTask 手里还拿着旧作业的局部快照，
     *    会在「新作业刚下发」之后再补发一次旧目标 —— 典型的停了又动。 */
    if (strcmp(sub, "STOP") == 0)
    {
        int stop_rc = SB_OK;

        s_stop_gen = s_stop_gen + 1U;        /* 单调递增，32 位对齐写，Cortex-M4 上原子 */

        for (i = 0U; i < SB_JOINT_NUM; i++)
        {
            int r = SB_MoveStop(&s_sb, i);
            /* 只要有轴的停帧连发都没发出去（总线层错误），就不能回 OK 装「已停」 */
            if (r != SB_OK && stop_rc == SB_OK) stop_rc = r;
        }
        if (stop_rc != SB_OK) return (int)arm_map_sb(stop_rc);
        (void)snprintf(out, out_max, "OK,ARM,STOP");
        return ARM_OK;
    }

    /* ---------- 解除暂停 ---------- */
    if (strcmp(sub, "RESUME") == 0)
    {
        rc = ARM_OK;
        for (i = 0U; i < SB_JOINT_NUM; i++)
        {
            int r = SB_MoveResume(&s_sb, i);
            if (r != SB_OK) {
                uint8_t m = arm_map_sb(r);
                /* 保留第一个错误；「无应答」（6）比「故障」（5）更根本，优先报 */
                if (rc == ARM_OK || m == ARM_ERR_NO_RESPONSE) rc = (int)m;
            }
        }
        if (rc != ARM_OK) return rc;
        (void)snprintf(out, out_max, "OK,ARM,RESUME");
        return ARM_OK;
    }

    /* ---------- 位置回读 ---------- */
    if (strcmp(sub, "READ") == 0)
    {
        rc = ARM_OK;
        for (i = 0U; i < SB_JOINT_NUM; i++)
        {
            uint16_t pp = 0U;
            int r = SB_ReadPos(&s_sb, i, &pp);
            if (r != SB_OK) {
                /* 两种失败分开报，因为排障方向完全不同：
                 *   SB_ERR_RX       = 这一轴根本没回包 → ERR,6（查线/供电/ID/波特率）
                 *   SB_ERR_POS_RANGE = 回包了但读数在轨道缺口 → ERR,5（手动把该轴转出死区）
                 * 无应答优先（更严重，也更常是根因）。 */
                if (r == SB_ERR_RX) rc = ARM_ERR_NO_RESPONSE;
                else if (rc == ARM_OK) rc = ARM_ERR_FAULT;
                pp = 0U;
            }
            pos[i] = pp;
        }
        if (rc != ARM_OK) return rc;     /* 有轴读不上来就如实报，不装成功 */
        (void)snprintf(out, out_max, "OK,POS,%u,%u,%u,%u,%u,%u",
                       (unsigned)pos[0], (unsigned)pos[1], (unsigned)pos[2],
                       (unsigned)pos[3], (unsigned)pos[4], (unsigned)pos[5]);
        return ARM_OK;
    }

    /* ---------- 温度回读 ---------- */
    if (strcmp(sub, "TEMP") == 0)
    {
        uint8_t t[SB_JOINT_NUM];
        rc = ARM_OK;
        for (i = 0U; i < SB_JOINT_NUM; i++)
        {
            t[i] = 0U;
            /* SB_ReadTemp 失败只可能是 SB_ERR_RX（这一轴没回包），
               所以统一回 6=总线无应答，与 $ARM,READ 口径一致；别回 5 把「线断了」误导成「过温」。 */
            if (SB_ReadTemp(&s_sb, i, &t[i]) != SB_OK) {
                if (rc == ARM_OK) rc = ARM_ERR_NO_RESPONSE;
            }
        }
        if (rc != ARM_OK) return rc;
        (void)snprintf(out, out_max, "OK,TEMP,%u,%u,%u,%u,%u,%u",
                       (unsigned)t[0], (unsigned)t[1], (unsigned)t[2],
                       (unsigned)t[3], (unsigned)t[4], (unsigned)t[5]);
        return ARM_OK;
    }

    /* ---------- 母线电压回读（夹爪判握力靠的就是它：堵转时电压会被拉低） ---------- */
    if (strcmp(sub, "VIN") == 0)
    {
        uint16_t mv[SB_JOINT_NUM];
        rc = ARM_OK;
        for (i = 0U; i < SB_JOINT_NUM; i++)
        {
            mv[i] = 0U;
            /* 同 TEMP：失败 = 没回包 = ERR,6，与 READ 口径一致。 */
            if (SB_ReadVin(&s_sb, i, &mv[i]) != SB_OK) {
                if (rc == ARM_OK) rc = ARM_ERR_NO_RESPONSE;
            }
        }
        if (rc != ARM_OK) return rc;
        (void)snprintf(out, out_max, "OK,VIN,%u,%u,%u,%u,%u,%u",
                       (unsigned)mv[0], (unsigned)mv[1], (unsigned)mv[2],
                       (unsigned)mv[3], (unsigned)mv[4], (unsigned)mv[5]);
        return ARM_OK;
    }

    /* ---------- 总线原始字节嗅探（排障专用，零副作用：只发一条读位置，不驱动舵机） ----------
     * 为什么必须有：$ARM,READ 失败只回 ERR,6，而 6 把四种完全不同的病因混成了一个码 ——
     *   RX 线没接到、转接板没回包、波特率对不上、帧头/校验/ID 不匹配，全都报同一个 6。
     * 这里绕过 sb_recv_nl 的帧状态机，把窗口内收到的每个字节原样以十六进制回出来：
     *   n=0 → RX 引脚在这段时间里一个字节都没出现（命令没进总线，或回包线没到 MCU）
     *   n>0 → 数据确实到了，再按内容区分「帧不对」还是「30ms 窗口太短」
     * 用法：$ARM,RAW,<轴号1~6>[,<窗口ms 10~300，默认200>] */
    if (strcmp(sub, "RAW") == 0)
    {
        uint8_t raw[16];
        uint8_t got = 0U;
        uint16_t win = 200U;
        uint16_t hlen = 0U;
        uint8_t k;
        char hex[(16 * 2) + 1];
        int tx;

        if (!arm_parse_u32(&p, &v) || v < 1U || v > SB_JOINT_NUM) return ARM_ERR_PARAM;
        i = (uint8_t)(v - 1U);                       /* 上位机用 1~6，内部 0~5 */
        if (arm_parse_u32(&p, &v)) {
            if (v < 10U || v > 300U) return ARM_ERR_PARAM;
            win = (uint16_t)v;
        }

        tx = SB_Sniff(&s_sb, i, win, raw, sizeof(raw), &got);

        hex[0] = '\0';
        for (k = 0U; k < got && (uint16_t)(hlen + 2U) <= (uint16_t)(sizeof(hex) - 1U); k++) {
            (void)snprintf(hex + hlen, sizeof(hex) - hlen, "%02X", (unsigned)raw[k]);
            hlen = (uint16_t)(hlen + 2U);
        }
        (void)snprintf(out, out_max, "OK,RAW,id=%u,n=%u,tx=%d,%s",
                       (unsigned)s_sb.j[i].id, (unsigned)got, tx, hex);
        return ARM_OK;
    }

    /* ---------- 舵机内部角度偏差：零位物理修正（掉电保存） ----------
     * 为什么需要：LX-224 的受控行程只有 0~1000（0~240°），而某些姿态需要的角度
     *   落在这 240° 之外（例如 J3 小臂前伸到底、J4 夹爪前倾到底）。电位器在结构上
     *   还能读到 ~1200 的越程，但指令发不出去。写角度偏差可以把「用不到的那一侧
     *   行程」挪给「够不到的那一侧」，本质是重新分配 240°，不增加总行程。
     * 用法：
     *   $ARM,SOFF,<轴号1~6>                 只读 -> $OK,SOFF,<轴号>,<偏差>
     *   $ARM,SOFF,<轴号1~6>,<偏差-125~125>   先写再读回 -> $OK,SOFF,<轴号>,<偏差>
     * ⚠️ 2026-12-01 实测结论：CMD 17 的「掉电保存」不成立。写过 J3 +125 / J4 -125 后
     *   连续两次断电重启都被清零（同批的 J5 老值 -10 反而还在），说明写入只落在 RAM，
     *   真正落 EEPROM 依赖掉电检测，开关硬断电太快写不完。因此这条命令不要用来固化
     *   零位，本工程所有轴的偏差一律保持 0（J5 的历史 -10 是例外，pos_zero 465 已吸收）。
     *   要扩大行程只能物理重装舵机臂换齿位，不能靠软件偏差。
     *   若确实要临时试偏差：写之前必须把臂摆到有转动余量的姿态，写完立刻回读确认。 */
    if (strcmp(sub, "SOFF") == 0)
    {
        int32_t sv = 0;
        int8_t off = 0;
        int wrc;

        if (!arm_parse_u32(&p, &v) || v < 1U || v > SB_JOINT_NUM) return ARM_ERR_PARAM;
        i = (uint8_t)(v - 1U);

        if (arm_parse_i32(&p, &sv))
        {
            if (sv < -125 || sv > 125) return ARM_ERR_PARAM;
            wrc = SB_WriteAngleOffset(s_sb.j[i].id, (int8_t)sv);
            if (wrc != SB_OK) return ARM_ERR_FAULT;
            osDelay(20);                        /* 留 20ms 再读回，不忙等占 CPU（注意：这 20ms 并不能保证落 EEPROM） */
        }

        if (SB_ReadAngleOffset(s_sb.j[i].id, &off) != SB_OK) return ARM_ERR_FAULT;
        (void)snprintf(out, out_max, "OK,SOFF,%u,%d", (unsigned)(i + 1U), (int)off);
        return ARM_OK;
    }

    /* ---------- 清过温锁停 ---------- */
    if (strcmp(sub, "CLRFAULT") == 0)
    {
        if (SB_ClearFault(&s_sb) != SB_OK) return ARM_ERR_FAULT;
        (void)snprintf(out, out_max, "OK,ARM,CLR");
        return ARM_OK;
    }

    return ARM_ERR_UNKNOWN;
}
