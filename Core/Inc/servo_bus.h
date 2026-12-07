/**
 * servo_bus.h  —  幻尔总线舵机接口（HTS-35H / HTD-45H / HTS-20H / LX-224HV 通用）
 * 适用：J1=HTS-35H(35kg) / J2=HTD-45H(45kg) / J3,J4,J6=LX-224HV(20kg) / J5=HTS-20H(20kg,单轴)
 *       全部二手件，已逐颗验收；J5 用 HTS-20H 替换原 LX-224HV（单轴，背隙 3.6°，见单侧逼近补偿）
 *
 * 协议依据：LX-224 官方手册（CMD 1 = MOVE_TIME_WRITE、CMD 13 = ID_WRITE）
 *   帧 = 0x55 0x55 | ID | LEN | CMD | PARAM... | CHK
 *   LEN = 3 + 参数个数（例：MOVE 4 参数 -> LEN=7；ID_WRITE 1 参数 -> LEN=4）
 *   CHK = ~(ID + LEN + CMD + 所有 PARAM) 按字节累加后取反
 *   波特率 115200，8N1，半双工单线（SIG 既收又发）
 *
 * 位置单位：0~1000 ↔ 0~240°，1 单位 = 0.24°
 *
 * ⚠️ 无机械限位（J1 HTS-35H 实测）：
 *    控制行程 0~1000（240°）；电位器可读范围实际到 ~1200（越程余量 ≈48°，实测最高 1198）；
 *    越过 ~1200 是轨道缺口，回读变成**负数**（0xFFFF = -1，按无符号看就是"6 万多"）。
 *    因此：命令目标统一钳到安全软限位 SB_POS_SAFE_MIN/MAX（10~990）；
 *    J4 例外：支架结构在 <90 时堵转，SB_J4_POS_MIN=100 单独收紧。
 *    回读按有符号解析：0~1200 是真实读数，负数（缺口）作废、保持上一有效值。
 *
 * ⚠️ 电压域警告：LX-224 非 HV 版工作电压 6~8.4V，严禁挂 11.1V 母线；
 *    LX-224HV / HTS-35H / HTD-45H / HTS-20H 才是 9~12.6V。上电前逐颗看丝印/标签。
 */
#ifndef __SERVO_BUS_H
#define __SERVO_BUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "usart.h"      /* huart3：本模块绑定的串口句柄（USART3 专用于舵机总线） */
#include "cmsis_os.h"   /* osMutexId_t：总线互斥锁（防止多任务并发抢 UART） */
#include <stdint.h>

/* ==================== 配置区（按实机改这里） ==================== */

#define SB_JOINT_NUM            6U

/* 总线舵机串口（经 Waveshare Bus Servo Adapter (A) 转接，2026-11-26 定案）
 *   · 端口：USART3 —— PB10=TX / PB11=RX，AF7，115200 8N1。
 *     RX 用什么脚已经不重要了：2026-11-28 曾判定「PB11 引脚损坏、换 PD9」，
 *     **事后证明是误判** —— 真因完全在软件：sb_send_nl 里那句无条件 HAL_Delay(1)
 *     把整段回包吞进 ORE，加上 sb_recv_nl 用 HAL 逐字节读跟不上 8.68µs 的字节间隔
 *     （详见两处函数内注释）。修好后 PB11 / PD9 / PA1 三个脚都能正常收。
 *     现在固定 PB11，只因为和 PB10 相邻、接线方便；PD9 作备选（改回来只需换 MspInit 那两行）。
 *   · 为什么不留在 UART4(PA0/PA1)：PA0 是板上 K_UP(WK_UP) 按键脚，
 *     拿它当 UART4_TX，一按按键就把 TX 顶死。
 *     UART4 那套初始化（MX_UART4_UART_Init + MspInit 分支）作为备用保留在 usart.c 里，
 *     未在 main.c 调用、也未写进 .ioc；真要切回，把这里改成 huart4、
 *     main.c 换成 MX_UART4_UART_Init() 即可。
 *   · 转接板拨到 A 档（UART~SERVO）：板内完成 UART↔单线总线的方向切换，
 *     主机侧用【全双工 UART】按丝印 **同名相接**（PB10(TX)→板 TX，PB11(RX)→板 RX），
 *     另接 GND 与舵机电源，**不需要 DE 方向脚**。
 *     🔴 不能按「串口对串口要交叉」的经验接：2026-11-27 实测，交叉接
 *        的表现是发命令完全无响应（$ARM,READ 全 ERR,6），换回同名相接立刻正常。
 *   · 旧方案里 PB1 的 DE（面向裸 RS485 收发器的预留）已删除：
 *     PB1 与本板 TFT 背光 LCD_BL 同名，留着是隐患。 */
#define SB_UART_HANDLE          huart3
#define SB_DE_PORT              NULL            /* 接 Waveshare 转接板：无方向脚 */
#define SB_DE_PIN               0U
#define SB_USE_HW_HALFDUPLEX    0               /* 1=HAL 单线半双工（仅旧裸收发器方案用） */

/* 六轴零位（2026-12-01 重标，来源：上位机 $ARM,READ 回包
   OK,POS,475,514,289,677,465,681 —— 整臂摆到完全直立姿态后读回，以该帧为准）。
   J1 475：正前方。
   J2 514：大臂竖直。
   J3 289：小臂与大臂成直线；前伸到 940 余 651 单位≈156.2°（2026-12-04 实测前伸堵转，上限 990→940）。
   J4 677：夹爪与小臂成直线；前倾到 100 余 577 单位≈138.5°（<90 会堵转）。
   J5 465：夹爪朝前。
   J6 681：夹爪完全闭合，SB_J6_POS_MAX 与之同值。
   ⚠️ 零位只能用物理换齿位调整，不得用 CMD 17（$ARM,SOFF）写软件偏差：
      实测该命令只写 RAM，硬断电后清零，且写入瞬间舵机会当场转动。
      现全部轴偏差为 0（J5 残留一枚 -10，只影响舵机内部角度基准，不参与位置指令与回读）。
   改这一行必须同步 kunpeng/robot/arm_params.json 的 joints.<轴>.pos_zero，否则
   上位机算出的目标和固件认为的零位对不上。 */
#define SB_HOME_POS_LIST        {475U, 514U, 289U, 677U, 465U, 681U}

/* J6 夹爪软限位（实测）：300=完全张开，681=完全闭合。
   写进舵机内部的限位不做，只在驱动层钳位，方便以后换夹爪重新标。 */
#define SB_J6_POS_MIN           300U
#define SB_J6_POS_MAX           681U

/* J3 小臂前伸上限（2026-12-04 实测）：前伸到大臂/小臂折叠死点附近开始堵转，
   上限由通用 990 收到 940。零位 289 起仍余 651 单位≈156.2°，够抓取与标定用。 */
#define SB_J3_POS_MAX          940U

/* J4 腕俯仰结构下限（2026-12-03 实测）：支架在 <90 时堵转，软限位收到 100。
   仍远高于 IK 抓取位 J4≈260，不影响抓取姿态。 */
#define SB_J4_POS_MIN          100U

/* 协议帧 */
#define SB_HEAD0                0x55U
#define SB_HEAD1                0x55U
#define SB_CHK_NONE             0
#define SB_CHK_NEG_SUM          1               /* ~(累加和)，幻尔默认 */
#define SB_CHK_MODE             SB_CHK_NEG_SUM

/* 命令字（幻尔/Lobot 总线协议；CMD1、CMD13 已按 LX-224 手册核对） */
#define SB_CMD_MOVE                 1U    /* 位置(2B)+时间(2B)，LEN=7，无回包 */
#define SB_CMD_MOVE_READ            2U    /* 读上次下发的目标 */
#define SB_CMD_MOVE_WAIT            7U    /* 预置「角度+时间」，收到后**不转**，等 CMD 11 才按预置值匀速走。
                                              与 CMD 11 合起来 = 两段式同步启动（等价 STS 的 REG WRITE+ACTION）；
                                              本工程不用：流式轨迹每 20ms 一帧，多一次握手会撑长周期，见 docs 第十一节 5 */
#define SB_CMD_MOVE_START          11U    /* 启动 CMD 7 预置的动作。⚠ 无预置时是空触发，不能当「恢复/续走」用 */
#define SB_CMD_MOVE_STOP           12U    /* 立即停、停在当前角度（不保留「暂停待续」状态） */
#define SB_CMD_ID_WRITE            13U    /* 新 ID(1B)，LEN=4 */
#define SB_CMD_ID_READ             14U    /* 返回 ID(1B) */
#define SB_CMD_ANGLE_OFFSET_WRITE  17U    /* 写角度偏差：1B 有符号(±125)，单位 0.24°(1 位置单位)；写 0 即复位。
                                              ⚠️ 手册标称掉电保存，但 2026-12-01 实测两次断电重启都清零，
                                              故本工程不用它固化零位，所有轴偏差保持 0（J5 历史 -10 除外） */
#define SB_CMD_ANGLE_OFFSET_READ   19U    /* 读角度偏差：返回 1B 有符号（2026-11-26 实测：19 才是读，18 不回包） */
#define SB_CMD_ANGLE_LIMIT_WRITE   20U    /* min(2B)+max(2B)，LEN=7，掉电保存 */
#define SB_CMD_ANGLE_LIMIT_READ    21U
#define SB_CMD_VIN_LIMIT_WRITE     22U    /* min(mV)+max(mV)，LEN=7，掉电保存 */
#define SB_CMD_VIN_LIMIT_READ      23U
#define SB_CMD_TEMP_LIMIT_WRITE    24U    /* 过温保护阈值(1B ℃)，LEN=4，掉电保存 */
#define SB_CMD_TEMP_LIMIT_READ     25U
#define SB_CMD_TEMP_READ           26U    /* 返回 温度(1B ℃) */
#define SB_CMD_VIN_READ            27U    /* 返回 电压(2B mV) */
#define SB_CMD_POS_READ            28U    /* 返回 位置(2B 0~1000) */
/* 力矩卸载（幻尔 SERVO_LOAD_OR_UNLOAD_WRITE）：
   参数 1 字节 —— 0 = 卸载掉电（舵机无力矩，可以用手掰动），1 = 装载（恢复位置环）。
   写命令、无回包，返回码只代表「帧发出去了」。
   🔴 为什么需要它：手眼/限位标定要「人手掰臂 + 程序连续读位置」，舵机带着位置环时
      手掰会被顶住（大电流、发热、可能崩齿）。2026-12-07 加入。 */
#define SB_CMD_LOAD_UNLOAD         31U

/* 位置单位 */
#define SB_POS_MIN              0U
#define SB_POS_MID              500U
#define SB_POS_MAX              1000U

/* 读回可信上限（J1 实测最高约 1198，取整 1200）：
   0~1000 控制行程、1000~1200 越程余量，两者都是真实读数；只有负值（轨道缺口）无效 */
#define SB_POS_READ_MAX         1200U

/* 安全软限位（J1 实测）：0 以下即进轨道缺口，1000 以上仅约 200 单位余量。
   命令目标钳到 10~990，给闭环和机械误差留边，绝不主动开进死区。 */
#define SB_POS_SAFE_MIN         10U
#define SB_POS_SAFE_MAX         990U

/* ---------------- 单侧逼近背隙补偿（J5 HTS-20H 实测背隙 ≈15 单位 = 3.6°） ---------------- */
#define SB_BL_OVERSHOOT        24U     /* 越过目标的量(单位)，必须 > 背隙 15 单位，取 24 留余量 */
#define SB_BL_SETTLE_MS        150U    /* 越过目标后的停留，确保到达越过点 */
#define SB_BL_FINAL_MS         200U    /* 最终反向逼近的小行程时间（约 1° 慢速，落点稳） */

/* ---------------- 温度保护阈值（℃） ----------------
 * 🔴 2026-12-02 起整体上移 10°：70 以下全速，70 起才开始降档（原为 60 起）。
 *   70~74 → 70%  |  75~79 → 40%  |  ≥80 → 锁停
 * 回差各 5°：WARN 退到 65、HOT 退到 70，避免贴着阈值反复跳档。 */
#define SB_T_NORMAL_MAX         70U     /* 正常上限：低于它全速 */
#define SB_T_HOT                75U     /* 高温：降到 40% 速度 */
#define SB_T_WARN_EXIT          65U     /* WARN→NORMAL：比 70 低 5° */
#define SB_T_HOT_EXIT           70U     /* HOT→WARN：比 75 低 5° */
#define SB_T_FAULT              80U     /* 故障：锁停，拒绝新动作 */
#define SB_T_RECOVER            55U     /* 故障解除阈值（需保持 30s） */
#define SB_T_RECOVER_HOLD_MS    30000U
/* 注：没有 SB_T_BOOT_WARN（2026-12-02 删）。它从未被任何代码引用；
   若以后要做「上电冷态基线异常」检查，阈值应取 65（比降速起点 70 低 5°），
   而不是原来写的 55 —— 55~69 现在都是正常全速区。 */
#define SB_T_WRITE_LIMIT        85U     /* 舵机内部过温阈值（CMD 24）的**出厂默认值**。
                                           本固件从不写这一项，也建议保持出厂 85℃：
                                           内部阈值一到，舵机是「卸力」—— 臂会直接掉下来；
                                           而我们的 80℃ 锁停只是停发新目标、仍保持力矩。
                                           所以要让内部阈值留在 80 之上（85），由固件先接管。
                                           千万别写 70：那会在刚开始降速时卸力掉臂。 */

/* 降速档位（百分比，参与 MovePos 时间折算） */
#define SB_SCALE_NORMAL         100U
#define SB_SCALE_WARN           70U
#define SB_SCALE_HOT            40U
#define SB_SCALE_HOLD           0U

/* 母线电压门限（mV） */
#define SB_VIN_UNDER_MV         9000U   /* <9.0V 欠压：不再加动作 */
#define SB_VIN_OVER_MV         12600U   /* >12.6V 超压：高压舵机上限 */

/* 轮询节奏 */
#define SB_POLL_PERIOD_MS       1000U
#define SB_VIN_PERIOD_MS        5000U
#define SB_ERR_MAX              3U

/* 返回值 */
#define SB_OK                   0
#define SB_ERR_PARAM           -1
#define SB_ERR_TX              -2
#define SB_ERR_RX              -3
#define SB_ERR_OFFLINE         -4
#define SB_ERR_FAULT_LOCK      -5
#define SB_ERR_LIMIT           -6
#define SB_ERR_POS_RANGE       -7    /* 帧正常，但位置为负（轨道缺口/死区），已保持上一有效值 */
#define SB_ERR_ABORT           -8    /* 被 $ARM,STOP 中断（J5 两段式的长等待被探针叫停） */

/* ---------------- 温度状态机 ---------------- */
typedef enum {
    SB_TEMP_NORMAL = 0,
    SB_TEMP_WARN,
    SB_TEMP_HOT,
    SB_TEMP_FAULT
} SB_TempState;

/* ---------------- 单关节档案 ---------------- */
typedef struct {
    uint8_t  id;
    uint8_t  online;
    uint16_t pos;
    uint16_t target;
    uint8_t  temp;
    uint16_t vin_mv;        /* 回读母线电压，单位 mV（11.20V -> 11200） */
    uint8_t  err_cnt;
    uint8_t  base_temp;
    uint8_t  peak_temp;
    uint16_t pos_min;
    uint16_t pos_max;
    uint16_t cyc_cnt;
    uint8_t  bl_en;         /* 单侧逼近背隙补偿：0=关，1=开 */
    int8_t   bl_dir;        /* +1=从上逼近(最终负向)，-1=从下逼近(最终正向) */
} SB_Joint;

typedef struct {
    SB_Joint  j[SB_JOINT_NUM];
    SB_TempState st;
    uint8_t   speed_scale;
    uint8_t   fault;
    uint32_t  cool_ms;
    uint32_t  tick_ms;
    uint32_t  poll_ms;
    uint32_t  vin_ms;
} SB_Handle;

/* ==================== API ==================== */

void SB_Init(SB_Handle *h);
void SB_SelfTest(SB_Handle *h, uint32_t duration_ms);
void SB_Tick10ms(SB_Handle *h);

/* 注：没有 SB_Quiet（2026-12-02 删）。
   它是给旧拖动路径（网页 60ms 连发、每帧一段独立运动）让总线的；现在拖动由
   arm_robot.c 的 arm_jog_run 在 ArmTask 里连续跑 20ms 帧流，期间根本不会进 SB_Tick10ms，
   轮询天然让路，这个窗口已经没有任何调用者。 */

int  SB_MovePos(SB_Handle *h, uint8_t joint, uint16_t pos, uint16_t time_ms);
/* 快速单点移动：软限位钳位 + 降速折算照做，但**不做背隙补偿、不阻塞**。
   专给拖动跟随用（arm_jog_run 每 20ms 一帧）—— 背隙补偿要 HAL_Delay(ms+150)，
   一条就把帧流打断。 */
int  SB_MoveFast(SB_Handle *h, uint8_t joint, uint16_t pos, uint16_t time_ms);
int  SB_MoveAll(SB_Handle *h, const uint16_t pos[SB_JOINT_NUM], uint16_t time_ms);
int  SB_MoveStop(SB_Handle *h, uint8_t joint);

/* 力矩卸载/装载：enable=0 卸力（手可掰动，位置仍可用 SB_ReadPos 读）、1 恢复。
   🔴 卸力后重力会直接把臂拉下来：调用方必须先扶住，或只在低位/贴桌姿态使用。
   🔴 卸力只影响输出力矩，不影响 CMD 28 位置读取 —— 这正是「手掰标定」的依据。 */
int  SB_SetLoad(SB_Handle *h, uint8_t joint, uint8_t enable);
/* 注：没有 SB_MoveResume。CMD 11 只能「执行 CMD 7 预置的动作」，单独发是空触发，
   本工程也不下发 CMD 7；停下来的臂要再动，靠重新下发目标（见 arm_robot.c 的 RESUME 分支）。 */

/* 把目标钳进本关节的合法行程（10~990 安全限位 + 各轴 pos_min/pos_max，J3 为 10~940、J4 为 100~990、J6 为 300~681）。
   纯算术、不碰总线、不取锁，可以在临界区里调。
   🔴 为什么对外暴露：运动命令的「回读验证」必须拿**钳位后的有效目标**去比。
      否则下发一个超限目标（如 J6 给 800，实际钳到 681）时，舵机按限位正确停住、
      验证却按 800 算「离目标 119 单位、且这次没动」→ 误报 ERR,7「在线但位置没动」，
      把「限位生效」说成「堵转/命令没进总线」。 */
uint16_t SB_ClampPos(const SB_Handle *h, uint8_t joint, uint16_t pos);

int  SB_ReadPos(SB_Handle *h, uint8_t joint, uint16_t *pos);
int  SB_ReadTemp(SB_Handle *h, uint8_t joint, uint8_t *temp);
int  SB_ReadVin(SB_Handle *h, uint8_t joint, uint16_t *vin_mv);
int  SB_ReadID(uint8_t id_on_bus, uint8_t *real_id);

int  SB_DumpRaw(SB_Handle *h, uint8_t joint);

/* 原始字节嗅探（排障专用，零副作用：只发一条 POS_READ，不驱动舵机）。
   与 SB_DumpRaw 的区别：DumpRaw 走上报钩子（$EVT 未注入时什么都看不到），
   本函数把窗口内收到的**每个字节**原样塞进 buf 返回给调用者 ——
   不管帧头、不管校验、不管 ID，只回答一个问题：「RX 线上到底有没有数据」。
   返回 SB_OK = 帧确实发出去了；SB_ERR_TX = 连发都失败（那个方向才有问题）。
   *got 为 0 就是「窗口内一个字节都没到」，对应 arm_robot 的 ERR,6 真因在 RX/回包侧。 */
int  SB_Sniff(SB_Handle *h, uint8_t joint, uint16_t window_ms,
              uint8_t *buf, uint8_t buf_max, uint8_t *got);
int  SB_ScanIDs(int *ids, uint8_t max_num);
int  SB_SetID(uint8_t old_id, uint8_t new_id);

/* 单侧逼近背隙补偿：J5 用（SB_Init 已对 index 4 默认开启），也可用 setter 改 */
int  SB_SetBacklash(SB_Handle *h, uint8_t joint, uint8_t enable, int8_t dir);

/* 角度偏差（零位标定，掉电保存；装臂标定用，先看手册再写） */
int  SB_WriteAngleOffset(uint8_t id, int8_t offset);
int  SB_ReadAngleOffset(uint8_t id, int8_t *offset);
int  SB_ResetAngleOffset(uint8_t id);

/* 把保护阈值写进舵机内部（掉电保存，写错会永久生效，先看手册）
   ⚠️ 会拒绝 ≤SB_T_FAULT(80) 的值（返回 SB_ERR_PARAM）：内部阈值一旦低于固件锁停点，
   舵机会在臂还托着负载时「卸力」掉下来。本工程正常不调用，保持出厂 85℃。 */
int  SB_WriteTempLimit(uint8_t id, uint8_t temp_c);
int  SB_WriteAngleLimit(uint8_t id, uint16_t min_pos, uint16_t max_pos);  /* 入参自动钳到 10~990 */
int  SB_WriteVinLimit(uint8_t id, uint16_t min_mv, uint16_t max_mv);

SB_TempState SB_GetTempState(const SB_Handle *h);
uint8_t      SB_GetSpeedScale(const SB_Handle *h);
uint8_t      SB_GetPeakTemp(const SB_Handle *h, uint8_t joint);
int          SB_ClearFault(SB_Handle *h);

/* 主动上报钩子：line **自带 '$'、不带 *CK**，一律以 "$EVT,BUS,..." / "$EVT,DBG,..." 开头（协议 v2 的第三条规则）。
   🔴 前缀必须是 EVT：EVT 永远不会被主机当成「命令应答」，而 BUS,~/DBG,~ 这种普通 token
   会撞进「未登记命令一律认」的宽松分支，把一条温度上报当成别人的应答。
   🔴 钩子只能**原样写串口**；交给 proto_send_frame 会再加一个 '$' 和 *CK（"$$EVT,..."）。
   NULL = 不上报（当前 main.c 未注入，$EVT 行不会出现）。 */
void SB_SetReportHook(void (*fn)(const char *line));

/* 注入总线互斥锁（RTOS mutex）。freertos.c 里 osMutexNew 之后调用一次：
   ArmTask（运动/轮询）与 ProtocolTask（$ARM,STOP/RESUME/READ/TEMP/VIN）都会
   阻塞收发 USART3，必须串行化，否则急停帧可能撞上 HAL_BUSY 被静默丢弃。
   锁为 NULL 时退化为无锁（仅限单线程调试），正常 FreeRTOS 运行必须注入。 */
void SB_SetBusLock(osMutexId_t lock);

/* 注入「中止探针」：返回 1 表示当前运动已作废（被 $ARM,STOP 打断）。
   查它的地方有三处，覆盖「还没发帧」和「发了一段在等」两种时相：
     · SB_MoveAll 每颗舵机下发之前（不让六轴循环里后几轴停了又动）；
     · SB_MovePos 第一段越过帧之前（挡住「检查完代数、还没发帧」那一段窗口）；
     · SB_MovePos 第二段的长等待里（10ms 一片，命中就放弃反向逼近）。
   命中统一返回 SB_ERR_ABORT（arm_robot.c 映射成 4=被中断）。
   🔴 探针必须是纯读、不阻塞、不取锁的小函数（会被忙等循环 10ms 一次调用）。
   NULL = 不做中止检查，行为与旧版完全一致。
   注入之后也只在 arm 作业执行期间才可能返回 1（没有作业在跑时惰性返回 0），
   所以 SB_MovePos/SB_MoveAll 仍可脱离 arm_robot 单独调用（例如调度器启动前的调试代码）。 */
void SB_SetAbortProbe(uint8_t (*fn)(void));

#ifdef __cplusplus
}
#endif
#endif /* __SERVO_BUS_H */
