/**
 * arm_robot.c — 机械臂控制层（六轴总线舵机，USART3 / PB10=TX + PB11=RX）
 *
 * 【命令一览】（完整帧形如 $ARM,<子命令>[,参数...]*CK\r\n，CK = $ 与 * 之间字节的 XOR）
 *   免校验写法：整帧不带 `*CK` 也能执行（供串口助手手工敲命令、免算校验码），
 *   但必须带回车换行；规则与错误码见 uart_protocol.c 头注释。
 *   $ARM,POS,<p1>,<p2>,<p3>,<p4>,<p5>,<p6>[,<ms>]  六轴同步移动，位置单位 0~1000，ms 默认 800
 *   $ARM,J,<轴号1~6>,<位置>[,<ms>]                单轴移动（J5 自动走背隙补偿，ms 默认 500）
 *   $ARM,JD,<轴号1~6>,<位置>                     拖动跟随：只登记目标，固件按 20ms 节拍限速跟过去（不验证）
 *   $ARM,HOME[,<ms>]                              六轴回零位（475/514/289/677/465/681）
 *   🔴 POS / HOME 走流式五次多项式轨迹（固件每 20ms 重采样插值点逐帧下发，起停无冲击）；
 *      ms 是「期望总时长」，速度超限时内部自动延长（回帧仍回请求值），详见 ARM_POS_* 宏。
 *   $ARM,STOP                                     六轴原地停（运动中发也生效，最坏 ~20ms；停帧发不出去回 ERR,6）
 *   $ARM,RESUME                                   用当前真实位置重新规划轨迹，走回**最近一次 POS/HOME 的目标**
 *                                                 （不是「续走原轨迹」——STOP 已把那条作业作废，理由见下方该分支）
 *   $ARM,READ                                     回 $OK,POS,<p1>,...,<p6>
 *   $ARM,TEMP                                     回 $OK,TEMP,<t1>,...,<t6>（℃）
 *   $ARM,VIN                                      回 $OK,VIN,<mv1>,...,<mv6>（mV，各轴板端输入电压）
 *   $ARM,RAW,<轴号1~6>[,<窗口ms 10~300>]          回 $OK,RAW,id=,n=,tx=,<hex>（原始字节嗅探，排障用）
 *   $ARM,SOFF,<轴号1~6>[,<偏差-125~125>]          读/写该轴舵机内部角度偏差（零位物理修正，掉电保存）
 *   $ARM,CLRFAULT                                 清过温锁停（须温度已回落）
 *   $ARM,RELAX[,0|1]                              力矩卸载：0/省略=六轴卸力（舵机无力矩，可手掰，
 *                                                 ARM,READ 仍可正常读位置）；1=六轴上力（先逐轴把
 *                                                 目标写成当前位置，避免朝旧目标猛冲）
 *
 * 【回帧语义 · 零误导】POS/J/HOME 不再「受理即回 OK」：下发动作后等待 ArmTask 回读验证，
 *   只有确认舵机真的产生了位移（或本来就已在目标位）才回 OK；否则回真实错误码。
 *   注意 OK 只保证「动了」，不保证「已到位」——判断到位仍要看 $ARM,READ 的读数
 *   （回读在动作后按 ms 等比等待再验：ms+150ms、封顶 3s，长行程也能走完再判）。
 *   唯一的例外是 $ARM,JD（拖动跟随）：它**不做验证、也不是作业**，OK 只代表
 *   「目标已登记进跟随寄存器」；是否真的动了，仍要看 $ARM,READ 的读数。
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
 *   邮箱同一时刻只放一条作业（或 busy 就拒收），序号在这里的作用是给「本次投递」一个
 *   不可混淆的身份：收尾时只有 s_job_seq 仍等于自己的 seq 才清 busy，结果/ack/busy 三步
 *   一次提交；将来若允许排队，旧 ack 也满足不了新 seq，不会把上一条的结果报成这一条。
 *   （2026-12-02 起 $ARM,JD 不再走邮箱 —— 它只是登记目标，由 arm_jog_run 以 20ms 节拍跟随。）
 */
typedef enum {
    ARM_JOB_NONE = 0,
    ARM_JOB_MOVE_ALL,
    ARM_JOB_MOVE_ONE,
    ARM_JOB_HOME
} ARM_Job;

static volatile uint8_t  s_job_kind;                 /* ARM_Job */
static volatile uint8_t  s_job_busy;                 /* 1=作业在邮箱里（待执行/执行中），0=空闲可投递 */
static volatile uint8_t  s_job_joint;                /* 单轴作业的轴号 0~5 */
static volatile uint16_t s_job_pos[SB_JOINT_NUM];    /* 六轴作业的目标位置 */
static volatile uint16_t s_job_ms;                   /* 运动时间 */

/* 作业执行结果 + 序号握手（见上面注释）
 * 🔴 seq 用 32 位、不用 uint16：它是「这一次投递」的身份，回绕以后旧 ack 可能恰好等于
 *   新投递的 seq，arm_wait_job 的「ack_seq != seq」一进循环就不成立，立刻返回**上一次**
 *   的 s_job_result —— 可能是个 OK，而这次的舵机根本没验过。32 位在「每条运动命令 +1」
 *   的量级下永不回绕，不值得为省 2 字节留一个静默假成功的坑。 */
static volatile uint8_t  s_job_result;               /* ARM_OK / ARM_ERR_xxx */
static volatile uint32_t s_job_seq;                  /* 每次投递 +1 */
static volatile uint32_t s_job_ack_seq;              /* ArmTask 已完成的那次投递的 seq */

/* 最近一次 $ARM,POS / $ARM,HOME 的目标（**已钳位**）：$ARM,RESUME 要「回」的就是它。
 * 🔴 在**投递时**记录，不是执行成功才记 —— 被 $ARM,STOP 打断的那条 POS 也必须留下目标，
 *    「停了之后按继续」恰恰是最需要它的场景（按成功才记的话，这个场景永远没有目标）。
 * 🔴 存钳位后的值，与邮箱/下发同一口径，否则 RESUME 会朝超限位置规划、再被钳一次。
 * 🔴 只在协议任务里读写（ARM_Exec 内，写=POS/HOME 分支、读=RESUME 分支），不需要 volatile/临界区。
 *    $ARM,J 单轴点动**不**改写它：点动是局部微调，不该改变「整臂上次去了哪」。 */
static uint16_t s_last_goal[SB_JOINT_NUM];
static uint8_t  s_last_goal_valid;

/* ── 拖动跟随状态（$ARM,JD）──
 * 生产者 = ProtocolTask（ARM_Exec 的 JD 分支），消费者 = ArmTask（arm_jog_run）。
 * 不占作业邮箱：拖动是一段「目标不断更新的连续跟随」，不是一条有始有终的作业。
 * 写入顺序固定为 目标 → mask → 时间戳，读方看到 mask 置位时目标一定已经是新的。
 * 🔴 退出时清 mask 必须在临界区里复核时间戳，否则会把「正好在这一刻到达的新帧」吞掉。 */
static volatile uint16_t s_jog_tgt[SB_JOINT_NUM];   /* 上位机给的目标（已钳位） */
static volatile uint8_t  s_jog_mask;                /* bit i = 第 i 轴正在跟随 */
static volatile uint32_t s_jog_stamp;               /* 最后一次收到 JD 的 tick */
static uint16_t s_jog_cmd[SB_JOINT_NUM];            /* 已经下发的命令位置（只在 ArmTask 写） */
static uint16_t s_jog_sent[SB_JOINT_NUM];           /* 上一次真的发出去的值（0xFFFF = 本段还没发过） */
static uint8_t  s_jog_ready;                        /* 本段已从真实位置取过起点 */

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

/* ---- 拖动跟随（$ARM,JD）的速度约束 ----
 * 旧实现（2026-12-02 之前）是「网页每 60ms 发一帧目标，固件把这一帧折算成一段 60ms 的
 * 完整起停运动」：每 60ms 从 0 加速到 400 单位/s 再刹到 0，一秒 16.7 次；而实际周期
 * = 60ms + HTTP/串口往返，舵机 60ms 就到点、然后站着等下一帧。每次静止负载都顺着
 * 齿隙落一下、下一段再撞过去 —— 这是滑杆拖动抖动的直接来源，不是舵机的问题。
 * 现在：JD 只**登记目标**，固件在 20ms 节拍上按速度上限自己逼近目标；每帧位移恒为
 * 400×20/1000 = 8 单位、time 也按名义 20ms 报（由 sb_move_raw 折成 28/50ms），
 * 与已经验证不抖的 POS 流式轨迹走同一条路径（帧间速度不归零，不会退进齿隙再撞出来）。
 *   · 网页发 45ms 还是 100ms 只影响「目标新不新」，不影响运动平滑；
 *   · 帧周期随过温档同步放大（arm_profile_period_ms：20→28/50ms），每帧位移不变
 *     ⇒ 实际速度按 scale 降下来（≈286/160 单位/s），与 POS 同一降速口径；
 *   · 静默 250ms 且已到位才退出跟随：松手后的最后一段由固件走完，网页不需要补帧；
 *   · 静默 6500ms 仍未到位就硬退出（常温档全行程 980 单位 / 400 单位/s = 2.45s 走完，
 *     过温 40% 档要 6.13s，所以取 6.5s，见下面 ARM_JOG_MAX_IDLE_MS；
 *     这一条同时挡住「网页崩了/断网」时的无限跟随）。 */
#define ARM_JOG_VMAX         400U    /* 拖动速度上限（单位/s），≈96°/s */
#define ARM_JOG_IDLE_MS      250U    /* 目标静默 + 已到位 → 退出跟随 */
#define ARM_JOG_MAX_IDLE_MS  6500U   /* 目标静默这么久还没到位 → 硬退出。
                                        为什么是 6500：最慢档（过温 40%，每帧 8 单位 / 50ms
                                        = 160 单位/s）走完最长行程 980 单位要 6.13s，取 6.5s 兜住；
                                        网页崩了/断网时最多再走这 6.5s 就停 —— 而那个目标本来就是
                                        用户最后拖到的位置，走完它比停在半路更合理。 */

/* ---- 单轴点动（$ARM,J）的速度约束 ----
 * 按钮/单轴输入给的目标可能离当前位置很远，固定 500ms 走完就是一次全速甩
 * （臂「啪」地冲到位，然后回弹）。
 * 这里按距离给时间，速度压到 600 单位/秒（比拖动快一档，点动要利落），夹在 300~1200ms。
 * 🔴 上限 1200 不是随手取的：固件那边的超时是 ms*2.5+2.5s = 5.5s，必须小于上位机
 *    _cmd_timeout 的 6.0s，否则上位机先弃权，报一个假的「应答超时」。 */
#define ARM_J_VMAX           600U
#define ARM_J_MIN_MS         300U
#define ARM_J_MAX_MS         1200U

/* ---- 六轴同步轨迹（$ARM,POS / HOME）的流式消抖 ----
 * 抖动根因不是噪声，是「起停速度阶跃」+「六轴错时下发」+「位置 1 单位量化爬行」：
 *   · 旧实现一次下发「目标 + ms」，舵机内部按 time 匀速跑完全程 —— 首末两端速度阶跃、
 *     加速度是冲激，直接激励齿隙与结构弹性，带载必抖；
 *   · SB_MoveAll 逐颗下发，六轴各差 ~0.87ms（115200 下一帧 10B），整臂起步先扭一下；
 *   · 低速时相邻帧期望位置差 <1 单位，四舍五入会「停停走走」。
 * 改成固件每 ARM_POS_PERIOD_MS 重采样一次**五次多项式**轨迹，把插值点逐帧喂给舵机：
 *   · s(u)=u³(10-15u+6u²) 是「最小 jerk」解：位置/速度/加速度三阶连续，起停无冲击，
 *     且只有 6 个乘加、无三角函数、无分段，比七段 S 曲线/余弦更贴合 MCU；
 *   · 帧周期 = 每帧 time = ARM_POS_PERIOD_MS ⇒ 每轴严格匀速连续，不停-起；
 *   · 🔴 周期必须是**绝对时刻**调度（arm_wait_until），不是「发完再 osDelay(20)」：
 *     一帧六轴 60 字节（MOVE 帧 10B×6）@115200 8N1 ≈ 5.2ms，睡 20ms 的实际周期是 25ms，
 *     而每帧仍告诉舵机 20ms，每周期多出的 5ms 静止就是自己造出来的 stick-slip ——
 *     等于把要治的病又请回来；
 *   · 🔴 过温降速（SB_SCALE_WARN/HOT）时，sb_move_raw 会把每帧 time 乘 100/scale，
 *     周期必须用**同一公式**同步放大（arm_profile_period_ms），否则舵机永远追不完斜坡、
 *     全程滞后、末帧猛冲。放大后整段轨迹按 100/scale 变慢（≤2.5×），与「最坏 40% 档」
 *     的作业超时余量正好对齐（见 arm_job_timeout_ms）；
 *   · 下发值取「定点累加的整数部分(floor)」= 误差扩散：低速进位均匀，不爬行。
 * 速度上限 500 单位/s：六轴同步的母线/惯量压力比单轴大，取最慢轴
 * （LX-224HV 空载 ≈0.22s/60° ≈ 272°/s ≈ 1136 单位/s）的 ~44%，带载留足余量。
 * 五次多项式峰值速度 = (30/16)·|Δ|/T，故限速需 T ≥ |Δ|·1875/VMAX（ms），见 arm_profile_min_ms。 */
#define ARM_POS_VMAX           500U    /* 六轴同步速度上限（单位/s） */
#define ARM_POS_PERIOD_MS      20U     /* 流式下发周期，也是每帧 time（= 周期才匀速连续） */
#define ARM_POS_TAIL_MS        150U    /* 末帧之后的追平余量（覆盖过温降速把末帧 20ms 拉成 50ms） */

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

    /* 实名作业优先：投递成功就把拖动跟随作废。
       🔴 必须在同一段临界区里清 s_jog_mask：否则协议任务先投递、ArmTask 下一拍才看到，
          这中间拖动还可能再发一帧，作业执行完后又接着跟一个过期的拖动目标（幽灵动作）。 */
    if (s_job_busy) { __set_PRIMASK(primask); return ARM_ERR_BUSY; }
    s_jog_mask = 0U;

    s_job_result = ARM_ERR_FAULT;
    s_job_kind   = kind;
    s_job_joint  = joint;
    if (kind == ARM_JOB_MOVE_ONE) {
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

/* ================= 六轴同步轨迹（五次多项式 · 流式下发） =================
 * 只在 ArmTask 里读写，不需要 volatile/临界区；被 $ARM,STOP 打断时靠 gen 显式比对
 * 与 SB_MoveAll 内部的中止探针双保险停下，见 arm_profile_run。 */

static struct {
    uint16_t start[SB_JOINT_NUM];   /* 各轴轨迹起点（动作前回读 p0，离线旧值兜底） */
    int32_t  delta[SB_JOINT_NUM];   /* 终点 - 起点（有符号） */
    uint16_t last[SB_JOINT_NUM];    /* 上一帧真正下发的值：逐帧单调保护用 */
    uint32_t total_ms;              /* 轨迹总时长（已含速度校核、向上取整到帧周期） */
} s_prof;

/* 速度校核下限：峰值速度 (30/16)·|Δ|/T ≤ ARM_POS_VMAX ⇒ T ≥ |Δ|·1875/VMAX（ms），六轴取最大。
 * start 传「估算起点」：POS/HOME 投递前用 j.target 估一次（保证作业超时按校核后时长算），
 * 执行时再用真实回读 p0 重算一次（arm_profile_run 里），两处口径一致。 */
static uint32_t arm_profile_min_ms(const uint16_t goal[SB_JOINT_NUM],
                                   const uint16_t start[SB_JOINT_NUM])
{
    uint32_t T = 0U;
    uint8_t i;
    for (i = 0U; i < SB_JOINT_NUM; i++) {
        int32_t d = (int32_t)goal[i] - (int32_t)start[i];
        uint32_t t;
        if (d < 0) d = -d;
        t = ((uint32_t)d * 1875U) / ARM_POS_VMAX;
        if (t > T) T = t;
    }
    if (T < ARM_POS_PERIOD_MS) T = ARM_POS_PERIOD_MS;
    if (T > 60000U) T = 60000U;
    return T;
}

/* 归一化进度 s(u)=u³(10-15u+6u²) 的 Q16 定点值（u=elapsed/total）。
 * 六轴共用同一个 s，每帧只算一次。
 * 🔴 五阶 smoothstep 关于 u=0.5 严格对称：s(1-u) = 1 - s(u)。
 *    直接算 u→1 时 10u³-15u⁴+6u⁵ 正负项几乎相消，定点截断误差被 15 倍放大，
 *    实测 980 单位行程末端会出现「990→989」的 1 单位倒退（一次次微小的反向 tick，
 *    正是要消除的抖动）。所以 u>0.5 时改用 v=1-u 在良态区算 S(v)，再取 65536-S(v)。
 *    两条分支都不会溢出：v ≤ 32768 ⇒ 各项 ≤ 16384，10/15/6 倍后仍远小于 int32。 */
static int32_t arm_profile_shape(uint32_t elapsed_ms, uint32_t total_ms)
{
    uint64_t u, v, v2, v3, v4, v5;
    int64_t  s;
    int      upper;

    u = ((uint64_t)elapsed_ms * 65536ULL) / (uint64_t)total_ms;
    if (u >= 65536ULL) return 65536;          /* 末帧精确落点：s(1)=1 */

    upper = (u > 32768ULL);
    v  = upper ? (65536ULL - u) : u;
    v2 = (v * v) >> 16;
    v3 = (v2 * v) >> 16;
    v4 = (v3 * v) >> 16;
    v5 = (v4 * v) >> 16;
    s  = 10LL * (int64_t)v3 - 15LL * (int64_t)v4 + 6LL * (int64_t)v5;
    if (s < 0LL)     s = 0LL;
    if (s > 65536LL) s = 65536LL;
    return (int32_t)(upper ? (65536LL - s) : s);
}

/* 下发一帧：把 elapsed 时刻的插值点逐轴喂给舵机，每帧 time = ARM_POS_PERIOD_MS。
 * P_q 用 Q8 定点，下发取 P_q>>8（floor）= 误差扩散：低速进位均匀，
 * 不出现「几帧同一值、下一帧跳 1」的停停走走。start/goal 都在软限位内且单调，
 * P_q 恒 ≥ 10<<8，不会取负。
 * 🔴 再加一道「只进不退」的硬保护：定点误差若让某一帧比上一帧退 1 个单位，
 *    舵机就会做一次真正的反向动作（齿隙被来回啃，正是抖动来源）。
 *    这里把它钳在上一帧的值上，同时不许越过终点（终点末帧由 shape 精确给出）。 */
static int arm_profile_step(uint32_t elapsed_ms)
{
    int32_t s_q = arm_profile_shape(elapsed_ms, s_prof.total_ms);
    uint16_t pos[SB_JOINT_NUM];
    uint8_t i;
    for (i = 0U; i < SB_JOINT_NUM; i++) {
        int32_t P_q = ((int32_t)s_prof.start[i] << 8)
                    + (int32_t)(((int64_t)s_prof.delta[i] * (int64_t)s_q) >> 8);
        int32_t P   = P_q >> 8;
        int32_t g   = (int32_t)s_prof.start[i] + s_prof.delta[i];
        if (s_prof.delta[i] >= 0) {
            if (P < (int32_t)s_prof.last[i]) P = (int32_t)s_prof.last[i];
            if (P > g)                       P = g;
        } else {
            if (P > (int32_t)s_prof.last[i]) P = (int32_t)s_prof.last[i];
            if (P < g)                       P = g;
        }
        s_prof.last[i] = (uint16_t)P;
        pos[i] = (uint16_t)P;
    }
    return SB_MoveAll(&s_sb, pos, ARM_POS_PERIOD_MS);
}

/* 本帧的**实际**帧间隔：必须与 servo_bus.c 的 sb_scale_time() 同一公式（time*100/scale），
 * 才能保证「我们等的时间」与「告诉舵机的时间」逐毫秒相等。两者一旦不等，舵机就会在每个
 * 周期末尾静止一小段再起步 —— 那正是要消除的 stick-slip（过温 40% 档时最明显：
 * 若仍按 20ms 发、而每帧 time 已被折成 50ms，舵机永远追不完斜坡，末帧猛冲）。
 * scale=0（过温锁停）返回 0：下一帧 sb_move_raw 会回 SB_ERR_FAULT_LOCK，直接收工。 */
static uint32_t arm_profile_period_ms(void)
{
    uint8_t  scale = SB_GetSpeedScale(&s_sb);
    uint32_t p;
    if (scale == 0U) return 0U;
    p = ((uint32_t)ARM_POS_PERIOD_MS * 100U) / (uint32_t)scale;
    return (p < ARM_POS_PERIOD_MS) ? ARM_POS_PERIOD_MS : p;
}

/* 等到绝对时刻 due（HAL tick）。用绝对值而不是「每帧睡 20ms」：一帧六轴要发 60 字节
 * ≈ 5.2ms（115200 8N1，MOVE 帧 10 字节 × 6），若写成「发完再 osDelay(20)」，实际周期就是
 * 25ms 左右，而每帧仍告诉舵机 20ms —— 每周期多出的 5ms 静止就是自己造出来的抖动。
 * 睡过头不会累积（due 是绝对时刻，下一轮只补差值），1ms tick 下实际误差 ≤1ms。 */
static void arm_wait_until(uint32_t due)
{
    int32_t left;
    while ((left = (int32_t)(due - HAL_GetTick())) > 0)
    {
        osDelay((uint32_t)left);
    }
}

/* 流式执行六轴轨迹：goal 为钳位后的目标、start 为动作前回读 p0、req_ms 已按 target 校核。
 * 首帧从 t=0 立即下发（无采样滞后），之后按绝对时刻 t0+k*period 逐帧发，末帧 = 终点（速度 0）。
 * period 取自当前降速档（arm_profile_period_ms），与每帧 time 的折算保持同一口径。
 * 返回 SB_OK / SB_ERR_ABORT（STOP）/ 发送错误；SB_MoveAll 自带 fault 锁与中止探针。 */
static int arm_profile_run(const uint16_t goal[SB_JOINT_NUM], uint16_t req_ms,
                           const uint16_t start[SB_JOINT_NUM], uint32_t gen)
{
    uint32_t total, elapsed, due, period;
    uint8_t i;
    int r;

    for (i = 0U; i < SB_JOINT_NUM; i++) {
        s_prof.start[i] = start[i];
        s_prof.delta[i] = (int32_t)goal[i] - (int32_t)start[i];
        s_prof.last[i]  = start[i];      /* 单调保护的基准：第一帧只能从起点往前 */
    }
    total = arm_profile_min_ms(goal, start);
    if (total < req_ms) total = req_ms;
    /* 向上取整到帧周期：末帧与中间帧同为整 20ms，time 统一，轨迹形状才精确 */
    total = ((total + ARM_POS_PERIOD_MS - 1U) / ARM_POS_PERIOD_MS) * ARM_POS_PERIOD_MS;
    s_prof.total_ms = total;

    due = HAL_GetTick();   /* 第 1 帧现在就发（s(20ms) 已离开 0 一点点，缓起） */
    for (elapsed = ARM_POS_PERIOD_MS; elapsed <= total; elapsed += ARM_POS_PERIOD_MS) {
        r = arm_profile_step(elapsed);
        if (r != SB_OK) return r;
        if (elapsed >= total) break;             /* 末帧=终点，速度 0，走完留给尾部 settle */
        if (s_stop_gen != gen) return SB_ERR_ABORT;

        period = arm_profile_period_ms();        /* 与下一帧 time 的折算同步，过温时一起放大 */
        if (period == 0U) return SB_ERR_FAULT_LOCK;
        due += period;
        arm_wait_until(due);
        if (s_stop_gen != gen) return SB_ERR_ABORT;
    }
    return SB_OK;
}

/* POS/HOME 投递前的速度校核：用「钳位目标 vs 上次下发目标」估算下限，不足则延长 ms。
 * 回帧仍回用户请求的 ms（语义不变），只有作业超时与实际轨迹按延长后的时长走。
 * goal 在这里是未钳位的解析值，先钳位再算，保证下限与实际下发口径一致。 */
static uint16_t arm_profile_limit_ms(uint16_t req_ms, const uint16_t goal[SB_JOINT_NUM])
{
    uint16_t gc[SB_JOINT_NUM], cur[SB_JOINT_NUM];
    uint32_t t;
    uint8_t i;
    for (i = 0U; i < SB_JOINT_NUM; i++) {
        gc[i]  = SB_ClampPos(&s_sb, i, goal[i]);
        cur[i] = s_sb.j[i].target;
    }
    t = arm_profile_min_ms(gc, cur);
    return (t > req_ms) ? (uint16_t)t : req_ms;
}

/* ================= 拖动跟随（20ms 连续流） =================
 * $ARM,JD 只登记目标；真正的运动由这里按固定节拍生成：名义每 ARM_POS_PERIOD_MS 一帧
 * （过温档按 scale 同口径放大，与 POS 完全一致），名义速度上限 400 单位/s，
 * 每帧位移 ≤ VMAX×20ms 且在帧与帧之间舵机一直在走、速度不归零 ——
 * 与 POS 的流式五次多项式是同一条已被实机验证不抖的路径。
 * 只在 ArmTask 里跑；新的 JD 只改目标，不打断这个循环（最新值胜出）。
 *
 * 退出条件（除「mask 已被别处清掉」外都会清 mask）：
 *   · 已到位 且 目标静默 ≥250ms        —— 正常收尾（松手后的最后一段也走完）
 *   · 目标静默 ≥6500ms 仍未到位        —— 硬退出（网页崩了/断网，不许无限跟）
 *   · 有实名作业投递（s_job_busy）      —— 让路，随后由 ARM_TaskTick 紧接着执行作业
 *   · 急停代数变了（$ARM,STOP）        —— 立即停手，一帧都不再发
 *   · 过温锁停 / 总线发送失败          —— 与 POS 同口径：出错就不假装还在跟
 * 🔴 正常收尾时清 mask 必须在临界区里复核 s_jog_stamp：若正好有新帧在这一刻到达，
 *    直接清会把那一帧吞掉（滑杆表现为「偶尔丢一拍」）。 */
static void arm_jog_run(void)
{
    uint32_t due, period, gen, stamp;
    uint8_t  i, mask, settled, quit;
    int32_t  step, d, s;

    if (s_jog_mask == 0U) return;

    gen   = s_stop_gen;
    due   = HAL_GetTick();
    stamp = s_jog_stamp;
    quit  = 0U;
    s_jog_ready = 0U;                 /* 本段重新从真实位置取起点 */

    for (;;)
    {
        mask = s_jog_mask;
        if (mask == 0U) return;       /* 已被别处清掉（实名作业投递时） */

        /* 先判退出，避免「已经该停还多发一帧」 */
        if (s_job_busy != 0U) { quit = 1U; break; }
        if (s_stop_gen != gen) { quit = 1U; break; }

        period = arm_profile_period_ms();
        if (period == 0U) { quit = 1U; break; }      /* 过温锁停：一帧都不发 */

        /* 新加入的轴：用**真实位置**做起点（一次读 ~3ms）。
           🔴 读不到就本拍跳过、下一拍重读；绝不用 j.target / j.pos 这类缓存值兜底 ——
              它们可能是上一段/上电时的旧值，首帧会把臂往一个幻影位置拽一下，
              那一下本身就是可见的甩尾，正是要避免的。 */
        for (i = 0U; i < SB_JOINT_NUM; i++)
        {
            uint8_t bit = (uint8_t)(1U << i);
            if (((mask & bit) != 0U) && ((s_jog_ready & bit) == 0U))
            {
                uint16_t p0 = 0U;
                if (SB_ReadPos(&s_sb, i, &p0) != SB_OK) continue;   /* 读不到：本拍不动它，下一拍重读 */
                s_jog_cmd[i]  = p0;
                s_jog_sent[i] = 0xFFFFU;  /* 强制发第一帧：顺带把未使能的舵机拉起来 */
                s_jog_ready  |= bit;
            }
        }

        /* 🔴 位移按**名义** 20ms 算、报给舵机的 time 也必须按名义 20ms：
           sb_move_raw 里 sb_scale_time 会把 time 折成 time*100/scale。
           若这里传放大后的 period（40% 档 = 50ms），舵机被要求 125ms 走完这一帧，
           而下一帧 50ms 后就到 —— 它永远追不完，每帧都在重起，正是要消除的 stick-slip。
           现在：位移恒为 400×20/1000 = 8 单位，舵机实际用时 = period（40% 档 50ms），
           我们也就等 period —— 与 POS 的「名义 20ms 切片 + 同口径放大」逐毫秒一致，
           过温时速度按 scale 降下来（40% 档 ≈160 单位/s），和 POS 同一个降速口径。 */
        step = (int32_t)(((uint32_t)ARM_JOG_VMAX * ARM_POS_PERIOD_MS) / 1000U);
        if (step < 1) step = 1;

        settled = 1U;
        for (i = 0U; i < SB_JOINT_NUM; i++)
        {
            if ((mask & (uint8_t)(1U << i)) == 0U) continue;
            if ((s_jog_ready & (uint8_t)(1U << i)) == 0U) { settled = 0U; continue; }  /* 起点未读到：本拍不发，继续等下一拍 */

            d = (int32_t)s_jog_tgt[i] - (int32_t)s_jog_cmd[i];
            if (d != 0)
            {
                if      (d >  (step * 2)) s =  step;
                else if (d < -(step * 2)) s = -step;
                else                      s = d / 2;   /* 近端减半：收口柔和，不硬刹 */
                if (s == 0) s = (d > 0) ? 1 : -1;
                s_jog_cmd[i] = (uint16_t)((int32_t)s_jog_cmd[i] + s);
            }

            if (s_jog_cmd[i] != s_jog_sent[i])
            {
                /* 发帧前再查一次：STOP / 实名作业可能在上面几行之间到达 */
                if ((s_job_busy != 0U) || (s_stop_gen != gen)) { quit = 1U; break; }
                if (SB_MoveFast(&s_sb, i, s_jog_cmd[i], (uint16_t)ARM_POS_PERIOD_MS) != SB_OK) { quit = 1U; break; }
                s_jog_sent[i] = s_jog_cmd[i];
            }

            if (s_jog_cmd[i] != s_jog_tgt[i]) settled = 0U;
        }
        if (quit != 0U) break;

        stamp = s_jog_stamp;
        if (settled != 0U)
        {
            if ((uint32_t)(HAL_GetTick() - stamp) >= ARM_JOG_IDLE_MS) break;
        }
        else if ((uint32_t)(HAL_GetTick() - stamp) >= ARM_JOG_MAX_IDLE_MS)
        {
            break;      /* 静默太久还没到位：硬退出，不再追 */
        }

        due += period;
        if ((int32_t)(HAL_GetTick() - due) > 0) due = HAL_GetTick();   /* 落后就重对齐，不补发 */
        arm_wait_until(due);
    }

    /* 收尾：quit=1（STOP/被作业抢占/故障）→ 无条件作废，绝不能在作业结束后续跟旧目标；
       正常收尾 → 临界区里复核 stamp，别把刚好到达的新帧吞掉（没清就把 mask 留给下一拍）。 */
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if ((quit != 0U) || ((s_jog_stamp == stamp) && (s_job_busy == 0U)))
        {
            s_jog_mask  = 0U;
            s_jog_ready = 0U;
        }
        __set_PRIMASK(primask);
    }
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
    if (kind == ARM_JOB_MOVE_ALL || kind == ARM_JOB_HOME)
    {
        /* ① 补读一次：总线偶发丢一个应答很常见，不该让一次噪声把整条命令判死。
           🔴 只对六轴作业补读。单轴作业的 p0_ok[其它轴] 本来就是 0（没去读），
              若在这里无差别补读，会给每条 $ARM,J 平白加 5 次读（≈50ms）并多占总线。 */
        for (i = 0U; i < SB_JOINT_NUM; i++) {
            if (!p0_ok[i]) {
                p = 0U;
                if (SB_ReadPos(&s_sb, i, &p) == SB_OK) { p0[i] = p; p0_ok[i] = 1U; }
            }
        }
        /* ② 六轴同步：流式五次多项式轨迹（内部每 20ms 下发一帧并查急停）。
           pos[] 是钳位后的快照目标，p0 是动作前回读起点；轨迹末端速度=0，
           返回后只需补一个追平尾段（过温降速最坏把末帧 20ms 拉成 50ms）。
           🔴 轨迹的起点必须是真的。p0 的兜底值是「上一次轮询到的位置」（最长 1s 前），
              一旦某轴这次读不到就退回它，首帧会先把舵机往那个幻影位置拽一下、再拐回目标 ——
              这一下本身就是一次可见的甩尾，比不做轨迹还糟（旧实现直接发目标，不受起点影响；
              这是改成「按起点规划」后新引入的依赖，所以必须堵死）。
              故 POS/HOME 对起点零容忍：六轴有一个读不到（补读后仍失败）就不发任何帧、回 6。
              单轴 $ARM,J 不受影响：它不按轨迹走，p0 只用于「动没动」的判据；
              某轴读不到位置时，仍能用 J 点动把它救回来 —— 恢复通道没有被堵掉。 */
        for (i = 0U; i < SB_JOINT_NUM; i++) {
            if (!p0_ok[i]) { arm_job_finish(ARM_ERR_NO_RESPONSE, seq); return; }
        }
        move_rc = arm_profile_run(pos, ms, p0, gen);
    }
    else if (kind == ARM_JOB_MOVE_ONE)
    {
        /* 单轴走 SB_MovePos：J5 会做背隙补偿两段式，这里阻塞是设计如此 */
        move_rc = SB_MovePos(&s_sb, i, pos[i], ms);
    }
    else
    {
        move_rc = SB_OK;
    }

    /* 🔴 下发这一步就失败时，绝不能继续往下做「动没动」的验证：
       那样会把「过温锁停拒收」（5）判成「在线但没动」（7），排障方向直接被带偏。 */
    if (move_rc != SB_OK) {
        arm_job_finish(arm_map_sb(move_rc), seq);
        return;
    }

    /* 六轴流式轨迹已把行程逐帧走完，只补追平尾段；单轴仍按 ms 等比等满再验证。
       🔴 固定 80ms 是错的（2026-11-28 实测踩到）：SB_MovePos 是「发一帧立刻返回」，
          舵机按 time_ms 匀速靠近目标，80ms 只走了 8%，位移往往还不到
          ARM_MOVE_MIN_STEP(3)，而 d2 又大于 TARGET_TOL(10)，必然落进「在线但没动」→ ERR,7。
       🔴 用 osDelay 而不是 HAL_Delay：HAL_Delay 是忙等，会占满 CPU、饿死空闲任务；
       🔴 切成 10ms 一片、每片查急停代数：$ARM,STOP 在这段等待里也要能叫停。 */
    if (kind == ARM_JOB_MOVE_ALL || kind == ARM_JOB_HOME) {
        settle = ARM_POS_TAIL_MS;
    } else {
        settle = (ms > (ARM_MOVE_SETTLE_MAX_MS - ARM_MOVE_SETTLE_MIN_MS))
               ? (uint16_t)(ARM_MOVE_SETTLE_MAX_MS - ARM_MOVE_SETTLE_MIN_MS)
               : ms;
        settle = (uint16_t)(settle + ARM_MOVE_SETTLE_MIN_MS);
    }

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
    s_last_goal_valid = 0U;        /* 上电没有「上次目标」：$ARM,RESUME 回 OK,ARM,RESUME,0 且不动 */
    { uint8_t k; for (k = 0U; k < SB_JOINT_NUM; k++) { s_last_goal[k] = 0U; s_jog_tgt[k] = 0U;
                                                       s_jog_cmd[k] = 0U; s_jog_sent[k] = 0xFFFFU; } }
    s_jog_mask  = 0U;
    s_jog_stamp = 0U;
    s_jog_ready = 0U;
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
    /* 拖动跟随优先：它自己就是一段 20ms 的连续循环，跑完（或被实名作业/STOP 抢占）才往下走。
       实名作业率先执行：s_job_busy 在投递时就置位，arm_jog_run 的「让路」检查也保证
       拖动不会和作业抢总线；它退出后这里紧接着执行作业，不会白等一个 10ms 拍。 */
    if (s_job_busy == 0U) arm_jog_run();
    arm_run_job();       /* 有作业先执行（可能阻塞到运动结束） */
    SB_Tick10ms(&s_sb);  /* 再走一拍轮询：位置 1s / 电压 5s / 温度状态机 */
}

/* 本次作业的等待上限：行程部分按**最坏降速档**折算（过温 40% 档时舵机实际用时
   = ms*100/40 = 2.5×ms），再加固定余量（尾部 settle + 6 轴回读最坏 6×30ms + 调度抖动）。
   🔴 不能用 1×ms 或 2×ms：长行程恰好撞上 75℃ 降档（40% 档）时，臂还在走，协议任务就到点回 ERR,4，
      看起来像「作业没执行」。取 2.5 倍后，只有真卡死才会超时。
   🔴 流式轨迹（POS/HOME）下这里的 ms 是**校核后的名义总时长**（arm_profile_limit_ms），
      实际墙钟 = 名义时长×100/scale ≤ 2.5×名义，正好被这条上限覆盖 —— 前提是投递时的
      估算起点（j.target）与执行时的真实起点（p0）一致；流式每帧都刷新 j.target，
      正常路径下两者只差一帧（≤几个单位），不会让实际时长反超上限。 */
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

/* 记下这次六轴作业的目标（钳位后），供 $ARM,RESUME「从当前位置走回去」。
 * 只在 POS/HOME 投递成功后调用；ARM_JOB_MOVE_ONE / DRAG 不调用（见上方状态的说明）。
 * 这里再钳一次是幂等的：投递时同一规则已经钳过，重复调用不会改变结果。 */
static void arm_last_goal_save(const uint16_t goal[SB_JOINT_NUM])
{
    uint8_t i;
    for (i = 0U; i < SB_JOINT_NUM; i++) {
        s_last_goal[i] = SB_ClampPos(&s_sb, i, goal[i]);
    }
    s_last_goal_valid = 1U;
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
        {
            uint32_t req_ms = ms;            /* 回帧用：保持用户请求的语义 */
            ms = arm_profile_limit_ms((uint16_t)req_ms, pos);   /* 速度校核：不足则延长，消抖前提 */
            rc = arm_job_post(ARM_JOB_MOVE_ALL, 0U, pos, (uint16_t)ms, &seq, &gen);
            if (rc != ARM_OK) return rc;      /* 4=忙（拖动作业会被自动抢占，其余要等） */
            arm_last_goal_save(pos);          /* 投递成功即记目标：被 STOP 打断也要能「回来」 */

            rc = arm_wait_job(seq, gen);
            if (rc != ARM_OK) return rc;
            (void)snprintf(out, out_max, "OK,ARM,POS,%u", (unsigned)req_ms);
            return ARM_OK;
        }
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
        {
            uint32_t req_ms = ms;            /* 回帧用 */
            ms = arm_profile_limit_ms((uint16_t)req_ms, k_home);   /* HOME 同样限速校核 */
            rc = arm_job_post(ARM_JOB_HOME, 0U, k_home, (uint16_t)ms, &seq, &gen);
            if (rc != ARM_OK) return rc;
            arm_last_goal_save(k_home);       /* 同 POS：HOME 也是一条可「回来」的整臂目标 */

            rc = arm_wait_job(seq, gen);
            if (rc != ARM_OK) return rc;
            (void)snprintf(out, out_max, "OK,ARM,HOME,%u", (unsigned)req_ms);
            return ARM_OK;
        }
    }

    /* ---------- 拖动跟随（只登记目标，运动由 arm_jog_run 按 20ms 节拍生成） ----------
     * 为什么不能走实名 $ARM,J：它每条要占协议任务 ~150ms（settle + 回读验证），
     * 滑杆 45ms 一发会被整段挡在外面（回 ERR,4），手感就是「一拖一顿」。
     * 为什么也不能像旧版那样「一帧目标 = 一段 60ms 的完整运动」：见 ARM_JOG_* 的注释，
     * 那是 16.7Hz 的起停，负载每次都在齿隙里落一下再撞过去 —— 拖动抖动的根因。
     * 现在这条路只做三件事：解析 → 校验 → 写进跟随寄存器，立即回（不碰作业邮箱、不等总线）。
     * 🔴 它的 OK 只代表「目标已登记」，不代表舵机动了；真实位置永远看 $ARM,READ。 */
    if (strcmp(sub, "JD") == 0)
    {
        uint16_t tgt;

        if (!arm_parse_u32(&p, &v) || v < 1U || v > SB_JOINT_NUM) return ARM_ERR_PARAM;
        i = (uint8_t)(v - 1U);
        if (!arm_parse_u32(&p, &v) || v > SB_POS_MAX) return ARM_ERR_PARAM;
        /* 5 字段（旧的 ms）已废弃：节拍由固件定，带 ms 只会让人以为还能指定速度。
           明确回参数错，不静默忽略。 */
        if (arm_parse_u32(&p, &v)) return ARM_ERR_PARAM;

        if (s_sb.fault)        return ARM_ERR_FAULT;
        if (!s_sb.j[i].online) return ARM_ERR_NO_RESPONSE;   /* 已知离线：不假装在跟手 */

        tgt = SB_ClampPos(&s_sb, i, (uint16_t)v);

        /* 写顺序：目标 → mask → 时间戳（ArmTask 看到 mask 置位时目标一定已是新的）。
           🔴 实名作业在跑（s_job_busy）就回 4、不登记：否则作业结束后会去追一个
              几秒前的陈旧目标，变成一次没人要的「幽灵动作」。 */
        primask = __get_PRIMASK();
        __disable_irq();
        if (s_job_busy != 0U) { __set_PRIMASK(primask); return ARM_ERR_BUSY; }
        s_jog_tgt[i] = tgt;
        s_jog_mask  |= (uint8_t)(1U << i);
        s_jog_stamp  = HAL_GetTick();
        __set_PRIMASK(primask);

        (void)snprintf(out, out_max, "OK,ARM,JD,%u,%u", (unsigned)(i + 1U), (unsigned)tgt);
        return ARM_OK;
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

    /* ---------- 回到上次目标（2026-12-01 重写：取代旧的「解除暂停」） ----------
     * 🔴 旧实现为什么必须撤：它给每轴发一条 CMD 11 (SERVO_MOVE_START) 就回 OK。
     *    ① 协议层：幻尔协议里 CMD 11 的唯一作用是「执行 CMD 7 预置的动作」，
     *       本工程从不下发 CMD 7（servo_bus.h 的 SB_CMD_MOVE_WAIT 只有定义），因此 CMD 11 是空触发；
     *       CMD 12 (MOVE_STOP) 的语义是「到达即停、停在当前角度」，舵机不会留一个「暂停待续」的状态。
     *    ② 固件层（更硬）：STOP 会 ++s_stop_gen，ArmTask 当场中止作业并回 ERR,4，流式轨迹已经停发 ——
     *       「原目标」在固件里不存在了。就算 CMD 11 真能续，舵机也只走完手里最后一帧（≤20ms 行程）。
     *    ③ 更糟的是 CMD 11 是写命令、无回包：sb_send 的返回值只代表「帧发出去了」，
     *       六轴全掉线也照样回 OK —— 这是彻底的假成功，比「没效果」更难查。
     * 现在的语义：以**当前真实位置**为起点，重新规划一段五次多项式轨迹，走回最近一次 POS/HOME 的目标。
     *    不是「续走原轨迹」：原轨迹已丢弃，且停点可能已经偏出原路径，按当前起点重规划才是稳的。
     *    时长按剩余距离重算（速度上限 500 单位/s，最小 800ms），不沿用原来那条的 ms ——
     *    原 ms 对应的是「原起点→目标」，拿它去走一小段会慢得离谱。
     * 回帧：
     *    OK,ARM,RESUME,0        没有可恢复的目标（上电后还没发过 POS/HOME），一步没动
     *    OK,ARM,RESUME,1,<ms>   已走完，<ms> 是按投递前估算的轨迹总时长（±一帧；起点更远时会略长）
     *    其余错误码与 POS 完全一致：5 锁停 / 6 起点读不到（一帧不发）/ 7 没动 / 4 被再次 STOP 打断或上条还在跑
     * 🔴 它是**阻塞命令**（常态 ≤3.9s，过温 40% 档 ≈9.2s），上位机的等待必须与 POS 同档。 */
    if (strcmp(sub, "RESUME") == 0)
    {
        uint16_t goal[SB_JOINT_NUM];
        uint16_t act_ms;

        if (!s_last_goal_valid) {
            (void)snprintf(out, out_max, "OK,ARM,RESUME,0");
            return ARM_OK;
        }
        if (s_sb.fault) return ARM_ERR_FAULT;      /* 锁停期间不许动，与 POS/HOME 同口径 */

        for (i = 0U; i < SB_JOINT_NUM; i++) goal[i] = s_last_goal[i];

        act_ms = arm_profile_limit_ms(800U, goal); /* 距离→时间：不足 800ms 按 800，超速则延长 */
        rc = arm_job_post(ARM_JOB_MOVE_ALL, 0U, goal, act_ms, &seq, &gen);
        if (rc != ARM_OK) return rc;               /* 4 = 上一条还在跑，等它收尾再按 */

        rc = arm_wait_job(seq, gen);
        if (rc != ARM_OK) return rc;
        (void)snprintf(out, out_max, "OK,ARM,RESUME,1,%u", (unsigned)act_ms);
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

    /* ---------- 力矩卸载 / 上力（CMD 31，手掰标定用） ----------
     *   $ARM,RELAX       六轴全部卸力（舵机无力矩，手可掰动，ARM,READ 照常能读位置）
     *   $ARM,RELAX,1     六轴重新上力（**先把目标设成当前位置**再上力，见下）
     *
     * 🔴 为什么这是必要的：舵机带位置环时手掰会被顶住 —— 输出轴不动、电机持续大电流，
     *    既掰不动又发热，还可能崩齿。卸力后输出轴自由，CMD 28 位置读取不受影响，
     *    于是「人手掰到极限 + 程序定时读位置」才成立。
     *
     * 🔴 上力为什么要先写当前位置：卸力期间手把臂掰走了，舵机内部记的目标还是**卸力前**的。
     *    直接上力 ⇒ 舵机立刻朝旧目标猛冲。所以先逐轴 MOVE_TIME_WRITE(当前位置)、
     *    等 60ms 让舵机收下，再打力矩。这是「卸力回位砸臂」的唯一防线。
     *
     * 🔴 卸力后重力会立刻把臂拉下来（J2 最狠）：调用方必须扶着，或在低位使用。
     * ⚠ 卸力期间不要再发 POS/J/JD —— 舵机会记住新目标，上力时一并冲过去。 */
    if (strcmp(sub, "RELAX") == 0)
    {
        uint8_t enable = 0U;
        uint8_t k;

        if (arm_parse_u32(&p, &v)) enable = (v != 0U) ? 1U : 0U;

        if (enable != 0U)
        {
            for (k = 0U; k < SB_JOINT_NUM; k++)
            {
                uint16_t pos = 0U;
                if (SB_ReadPos(&s_sb, k, &pos) == SB_OK)
                {
                    (void)SB_MovePos(&s_sb, k, pos, 20U);   /* 目标 := 当前，20ms 原地 */
                }
            }
            /* 等六帧都被舵机收下。不用 HAL_Delay：本文件一直用 HAL_GetTick 忙等，
               保持同一套写法（协议任务里阻塞 60ms 不会死锁，命令分发本来就在任务里）。 */
            {
                uint32_t t0 = HAL_GetTick();
                while ((uint32_t)(HAL_GetTick() - t0) < 60U) { }
            }
        }

        for (k = 0U; k < SB_JOINT_NUM; k++)
        {
            (void)SB_SetLoad(&s_sb, k, enable);
        }

        (void)snprintf(out, out_max, "OK,ARM,RELAX,%u", (unsigned)enable);
        return ARM_OK;
    }

    return ARM_ERR_UNKNOWN;
}
