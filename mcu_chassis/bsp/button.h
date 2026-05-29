/*
 * 按键管理 - key1/2/3/4
 *
 * key1 (PE13) 按下 → ChassisMode_EnterAuto(1)
 * key2 (PE11) 按下 → ChassisMode_EnterAuto(2)
 * key3 (PE7)  按下 → ChassisMode_EnterAuto(3)
 * key4 (PB0)  按下 → ChassisMode_EmergencyStop()
 *
 * 防抖: 软件 20ms (2 个 10ms 周期一致才认)
 * 触发边沿: 下降沿 (按键 active-low, 上拉)
 */
#ifndef __BUTTON_H__
#define __BUTTON_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "tx_api.h"

UINT Button_Thread_Create(VOID *memory_ptr);

#ifdef __cplusplus
}
#endif

#endif
