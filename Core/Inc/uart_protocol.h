#ifndef __UART_PROTOCOL_H__
#define __UART_PROTOCOL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 初始化协议栈：注册串口并启动单字节中断接收（可多次调用）。
 * 当前只注册 USART1（PC/OrangePi）与 USART2（蓝牙）—— USART3 是总线舵机专用口，不在此列。 */
void UartProto_Init(UART_HandleTypeDef *huart);

/* 由 UART 接收回调喂入一个字节，内部做帧状态机解析 */
void UartProto_HandleByte(uint8_t byte);

/* 主循环周期调用：排空接收队列、解析分发、发送应答（每条解析完立刻发走） */
void UartProto_Process(void);

/* 臂动作阻塞期间的帧泵（由 arm_wait_job 的 20ms 等待切片调用，main.c 里注册给 arm_robot）。
 * 只放行 ARM,STOP / CAR,... / PING / STOP；其余命令直接回 ERR,4,<被拒帧原文>（忙，不排队）。
 * 返回 1 表示本轮泵到了 ARM,STOP。🔴 只在协议任务上下文调用。 */
uint8_t UartProto_PumpDuringArm(void);

/* 周期遥测开关：1=开启 main 循环的周期打印，0=关闭（默认关闭） */
void UartProto_SetStreamLog(uint8_t enable);
uint8_t UartProto_GetStreamLog(void);

#ifdef __cplusplus
}
#endif

#endif /* __UART_PROTOCOL_H__ */
