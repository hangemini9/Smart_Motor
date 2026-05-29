/*
 * Jetson Nano 通信层 (USART3, ASCII 行协议)
 *
 * 详见根目录 JETSON_PROTOCOL.md.
 *
 * 单线程负责:
 *   - 字节接收 (USART3 中断 → 行缓冲)
 *   - 命令解析 + 调度
 *   - 50Hz 周期遥测推送 (S 行)
 *   - MOVE/ROT 非阻塞状态机 (用编码器闭环)
 *   - 500ms 看门狗
 *
 * 事件发送 API (供 chassis_mode / button 等其他模块调用)
 */
#ifndef __JETSON_UART_H__
#define __JETSON_UART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "tx_api.h"

/* ============== 事件 (由其他模块触发, 通过 UART3 发送给上位机) ============== */
void JetsonUart_SendEventReady(void);
void JetsonUart_SendEventBtn(int fn);
void JetsonUart_SendEventEstop(void);

/* ============== 线程创建 ============== */
UINT JetsonUart_Thread_Create(VOID *memory_ptr);

#ifdef __cplusplus
}
#endif

#endif
