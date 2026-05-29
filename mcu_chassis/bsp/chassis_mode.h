/*
 * 底盘模式仲裁器
 *
 * 全局只有一个 g_chassis_mode, 决定"谁可以驱动底盘":
 *   IDLE      → motor_test 调试模式可用, 监听按键
 *   AUTO_F1/2/3 → Jetson 通过 UART3 控制
 *
 * 转换规则:
 *   - 按 key1/2/3 → IDLE 才能进入 AUTO_FN, 否则忽略
 *   - 按 key4    → 任何模式立即回 IDLE (紧急停车)
 *   - Jetson 发 FN_DONE → 当前 AUTO_FN 完成, 蜂鸣 3 秒后回 IDLE
 *
 * 状态转换会自动:b
 *   - 进入 AUTO_FN: 清零编码器 + 停车 + 发 BTN N 给 Jetson
 *   - 紧急停车: 停车 + 发 ESTOP 给 Jetson + 回 IDLE
 *   - FN_DONE: 停车 + 启动 3 秒蜂鸣 (非阻塞) + 回 IDLE
 */
#ifndef __CHASSIS_MODE_H__
#define __CHASSIS_MODE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum {
  CHASSIS_MODE_IDLE     = 0,
  CHASSIS_MODE_AUTO_F1  = 1,
  CHASSIS_MODE_AUTO_F2  = 2,
  CHASSIS_MODE_AUTO_F3  = 3,
} ChassisMode_e;

/* 全局模式变量, 调试时可在 Live Watch 直接加 g_chassis_mode 看值 */
extern volatile ChassisMode_e g_chassis_mode;

ChassisMode_e ChassisMode_Get(void);
int           ChassisMode_IsAuto(void);   /* 1 if AUTO_F1/2/3 */
int           ChassisMode_IsIdle(void);

/* 触发函数 (由 button.c 和 jetson_uart.c 调用) */
void ChassisMode_EnterAuto(int fn);       /* fn=1/2/3, 仅 IDLE → AUTO_FN. 否则 no-op */
void ChassisMode_EmergencyStop(void);     /* 任何模式 → IDLE, 发 ESTOP */
void ChassisMode_FunctionDone(void);      /* AUTO_FN → IDLE, 启动 3s 蜂鸣 */

#ifdef __cplusplus
}
#endif

#endif
