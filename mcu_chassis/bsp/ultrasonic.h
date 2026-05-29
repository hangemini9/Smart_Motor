/*
 * 3 路超声波 (HC-SR04 兼容) 驱动 - 原本 4 路, 前左 (PA2/PA0) 硬件坏了已停用
 *
 * 硬件映射:
 *   US_RIGHT  (idx 0)  sensor 1  TRIG=PE8   ECHO=PE9   TIM1_CH1/CH2
 *   US_FRONT  (idx 1)  sensor 2  TRIG=PB9   ECHO=PB8   TIM4_CH3/CH4
 *   (idx 2 已移除 - 原 FRONT_L, PA2/PA0/TIM5, 硬件故障)
 *   US_LEFT   (idx 3)  sensor 4  TRIG=PB15  ECHO=PB14  TIM12_CH1/CH2
 *
 * 测量周期: 3 路顺序触发, 每路 30ms + 5ms 间隔 → 整体 ~105ms = 9.5Hz 刷新.
 * 故意保留 idx 2 让 enum 数字和物理位置编号对应 (上层代码用 -1 自动跳过).
 */
#ifndef __ULTRASONIC_H__
#define __ULTRASONIC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "tx_api.h"

typedef enum {
  US_RIGHT  = 0,
  US_FRONT  = 1,
  /* idx 2 故意保留 - 原 US_FRONT_L 硬件已坏, g_us[2] 永远 -1, 上层用 Ultrasonic_Get 自动跳过 */
  US_LEFT   = 3,
  US_NUM    = 4,
} UltrasonicID_e;

typedef struct {
  float    distance_cm;
  float    distance_filtered_cm;
  uint8_t  valid;
  uint32_t fail_count;
} Ultrasonic_Data_t;

extern Ultrasonic_Data_t g_us[US_NUM];

/* 返回滤波后距离(cm), 无效返回 -1 */
float Ultrasonic_Get(UltrasonicID_e id);
float Ultrasonic_GetRight(void);
float Ultrasonic_GetLeft(void);
float Ultrasonic_GetFront(void);   /* 现在直接返回 US_FRONT, 不再融合两个 */

UINT Ultrasonic_Thread_Create(VOID *memory_ptr);

#ifdef __cplusplus
}
#endif

#endif
