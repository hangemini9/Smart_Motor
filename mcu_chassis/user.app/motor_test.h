/*
 * 调试模块 - 通过 VSCode Live Watch 改 g_test.mode 切换测试场景
 *
 * 电机基础模式:
 *   0  IDLE              - 停车
 *   1  OPEN_LOOP_FWD     - 开环正向慢转 (校准方向, 用 g_test.open_pwm 控制大小)
 *   2  OPEN_LOOP_REV     - 开环反向慢转
 *   3  ENCODER_CALIB     - 停车并清零编码器
 *   4  RPM_100           - 闭环 100 RPM 双轮
 *   5  RPM_200           - 闭环 200 RPM
 *   6  STEP_RESPONSE     - 自动阶跃 0 → 100 → 200 → -150 → 0 循环
 *   7  PID_TUNING        - 闭环跟踪 g_test.tune_target
 *   8  BUZZER            - 蜂鸣器一直响 (验证 PC9)
 *
 * 传感器 + 电机联动模式:
 *   9  SENSOR_BEEP       - 停车, 任意超声波 < g_test.sensor_thresh_cm → 蜂鸣
 *                          (一次性验证 4 个超声波 + 蜂鸣器)
 *  10  DRIVE_STOP_WALL   - 直走 base_rpm, 前方 < stop_front_cm → 停车 + 蜂鸣
 *                          (测试"直走 + 前方停车"逻辑)
 *  11  WALL_FOLLOW_LEFT  - 直走 + 用 LEFT 超声波 PID 跟左墙
 *                          (导航主算法预演 - 把车放在左墙旁边)
 */
#ifndef __MOTOR_TEST_H__
#define __MOTOR_TEST_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "tx_api.h"

typedef enum {
  TEST_IDLE             = 0,
  TEST_OPEN_LOOP_FWD    = 1,
  TEST_OPEN_LOOP_REV    = 2,
  TEST_ENC_CALIB        = 3,
  TEST_RPM_100          = 4,
  TEST_RPM_200          = 5,
  TEST_STEP_RESPONSE    = 6,
  TEST_PID_TUNING       = 7,
  TEST_BUZZER           = 8,
  TEST_SENSOR_BEEP      = 9,
  TEST_DRIVE_STOP_WALL  = 10,
  TEST_WALL_FOLLOW_LEFT = 11,
  TEST_OPEN_RIGHT_ONLY  = 12,
  TEST_OPEN_LEFT_ONLY   = 13,
} MotorTestMode_e;

typedef struct {
  volatile int32_t mode;
  volatile int32_t open_pwm;      /* OPEN_LOOP 用的 PWM 大小 (1~54, 默认 40) */
  volatile float   tune_target;   /* PID_TUNING 用的目标 RPM */
  volatile int32_t step_phase;    /* STEP_RESPONSE 内部相位 (只读) */

  /* --- 传感器联动模式参数 (可在 Live Watch 改) --- */
  volatile float   sensor_thresh_cm;   /* SENSOR_BEEP 触发距离, 默认 20 */
  volatile float   stop_front_cm;      /* DRIVE_STOP_WALL 停车距离, 默认 25 */
  volatile float   base_rpm;           /* 直行基础 RPM, 默认 100 */

  /* --- 沿墙 PID 参数 --- */
  volatile float   wall_target_cm;     /* 期望和左墙距离, 默认 15 */
  volatile float   wall_kp;            /* 比例增益, 默认 2.0 (RPM/cm) */
  volatile float   wall_omega_limit;   /* 单侧 RPM 修正上限, 默认 30 */
  volatile float   wall_omega_out;     /* 当前算出的修正量 (只读, 调试用) */
} MotorTest_t;

extern MotorTest_t g_test;

UINT MotorTest_Thread_Create(VOID *memory_ptr);

#ifdef __cplusplus
}
#endif

#endif
