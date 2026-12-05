/**
 * arm_robot.h — 机械臂控制层（六轴总线舵机，挂在 USART3 / PB10+PB11）
 *
 * 职责边界：
 *   · servo_bus.c  只做「帧 + 舵机个体」：组帧、校验、位置/温度/电压回读、软限位、背隙补偿。
 *   · 本模块        做「整臂」：六轴零位、作业邮箱、10ms 节拍轮询、$ARM 命令解析。
 *   · uart_protocol.c 只做「收帧/校验/分发/回帧」，不碰舵机细节。
 *
 * 为什么要作业邮箱：SB_MovePos 对 J5 会做「越过 24 单位 → 停顿 150ms → 反向逼近」的
 * 阻塞两段式（J5 背隙 3.6°），单次可能占住调用者 1 秒以上。若直接在协议任务里执行，
 * 协议的 5ms 循环会被卡住 —— 这也是当初分出 ArmTask 的原因（底盘心跳掉线的问题
 * 现在另由「深度 4 接收队列 + 臂阻塞期间 20ms 帧泵」兜住，见本文件下面那段说明）。
 * 协议任务只「投递」作业，由 ArmTask 执行 I/O；但协议任务会等 ArmTask 回读验证完成后
 * 才回帧：OK 只代表「确认舵机产生了位移（或本来就在目标位）」，不再表示「命令已受理」；
 * 是否「已到位」要看 $ARM,READ 的读数（回读在动作后按 ms 等比等待再验：ms+150ms，
 * 封顶 3s —— 固定短等待会让长行程「看着在动却回 ERR,7」，2026-11-28 已修）。
 * 回 $ERR,6 = 舵机总线无应答（离线/线断/供电/转接板）；$ERR,7 = 舵机在线但位置没动。
 * 同一时刻只受理一条运动。
 *
 * 【拖动例外 · $ARM,JD】滑杆 45ms 一发，若每条都走「回读验证」（单轴 150ms、J5 更久）
 * 会跟不上手指（多出来的帧只能回 ERR,4「正在执行上一条」），手感一顿一顿。
 * 所以单列一条**不验证**的 $ARM,JD：只把目标写进跟随寄存器、立即回
 * `OK,ARM,JD,<轴>,<目标>`；真正的运动由 ArmTask 的 arm_jog_run 按 20ms 节拍、
 * 400 单位/s 上限连续生成（同轴后续帧直接覆盖目标，最新值胜出）。
 * 🔴 它的 OK 只表示「目标已登记」，**不表示动过** —— 真实位置永远看 $ARM,READ。
 *    旧版「松手再补一条实名 $ARM,J 去要真实结果」那套 2026-12-02 已删：
 *    固件自己会以限速把最后一段走完，补发只会让松手瞬间多一次起停。
 * 副作用（正收益）：拖动期间协议任务不阻塞 ⇒ 这时的 $ARM,STOP / $ARM,READ 都能进来。
 *
 * 🔴 实名运动（POS/J/HOME）等验证期间协议任务仍然是阻塞的，但收帧现在是**深度 4 的环形队列**，
 *    且 arm_wait_job 每 20ms 泵一次队列：所以「运动中发 $ARM,STOP」**会生效**（最坏 ~20ms 停），
 *    底盘 $CAR,VEL 500ms 心跳也不会被攒丢。代价与边界：
 *      · 运动期间只有 ARM,STOP / CAR,... / PING / STOP 会被处理；
 *        其它命令（ARM,READ、ARM,J、ARM,POS…）一律回 ERR,4「正在执行上一条」，不排队、不执行；
 *      · 被 STOP 打断的那条运动命令回 ERR,4；STOP 自己回 OK,ARM,STOP。
 */
#ifndef __ARM_ROBOT_H__
#define __ARM_ROBOT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "servo_bus.h"
#include "cmsis_os.h"   /* osSemaphoreId_t：ARM_SetJobSignal 的参数类型，不依赖 servo_bus.h 的传递引入 */

/* ARM_Exec 返回值：0=成功；非 0 直接作为 $ERR,<code> 的 code 回给上位机
   （复用 uart_protocol.c 的统一错误码：3=参数错误 4=状态禁止/作业未完成
     5=设备故障 6=舵机总线无应答 7=舵机在线但位置没动） */
#define ARM_OK            0
#define ARM_ERR_UNKNOWN   2     /* 未知子命令 */
#define ARM_ERR_PARAM     3
#define ARM_ERR_BUSY      4
#define ARM_ERR_FAULT     5
#define ARM_ERR_NO_RESPONSE 6   /* 舵机总线无应答：离线/线断/供电/转接板 */
#define ARM_ERR_NO_MOVE     7   /* 舵机在线但回读位置没动：堵转/命令没进总线 */

/* 初始化（main 里、调度器启动前调用一次）：绑定 huart3、装载零位、清邮箱 */
void ARM_Init(void);

/* 注入「作业完成事件」信号量（在 freertos.c 的 MX_FREERTOS_Init 里创建后调用）。
   不注入（NULL）也能跑：arm_wait_job 会降级成 osDelay 短轮询，只是唤醒慢一两毫秒。 */
void ARM_SetJobSignal(osSemaphoreId_t sem);

/* 注入「臂阻塞期间的帧泵」（main.c 里传 UartProto_PumpDuringArm）。
 * arm_wait_job 每 20ms 调一次：排空接收队列里的 ARM,STOP / CAR,... / PING / STOP，
 * 这是「运动中也能急停、底盘心跳不掉线」的另一半（另一半是 uart_protocol.c 的环形帧队列）。
 * 不注入（NULL）就退回旧行为：阻塞期间新帧只会堆在队列里，等本次回帧后才处理。 */
void ARM_SetPumpHook(uint8_t (*fn)(void));

/* ArmTask 每 10ms 调用一次：先执行邮箱里的作业，再做一轮温度/位置/电压轮询 */
void ARM_TaskTick(void);

/* 解析并执行 $ARM 之后的参数串；成功时把回帧 payload 写进 out（如 "OK,ARM,POS,800"） */
int ARM_Exec(const char *arg, char *out, uint16_t out_max);

#ifdef __cplusplus
}
#endif
#endif /* __ARM_ROBOT_H__ */
