/*
 * 蜂鸣器 (PC9) - 有源蜂鸣器, 低电平触发
 *
 *   PC9 = LOW  → 响
 *   PC9 = HIGH → 静音
 *
 * 有源蜂鸣器内部自带振荡电路, 只需给稳定电平, 不需要软件方波.
 *
 * 用法:
 *   Buzzer_On();          立即响 (一直响, 直到 Off)
 *   Buzzer_Off();         立即静音
 *   Buzzer_OnFor(3000);   响 3 秒后自动停 (非阻塞, 立即返回)
 *   Buzzer_BeepMs(500);   响 500ms 后停 (阻塞当前线程)
 */
#ifndef __BUZZER_H__
#define __BUZZER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "tx_api.h"

void Buzzer_On(void);
void Buzzer_Off(void);
void Buzzer_OnFor(uint32_t ms);   /* 非阻塞定时关闭 */
void Buzzer_BeepMs(uint32_t ms);  /* 阻塞 */

UINT Buzzer_Thread_Create(VOID *memory_ptr);

#ifdef __cplusplus
}
#endif

#endif
