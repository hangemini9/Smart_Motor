#include "chassis_mode.h"
#include "chassis.h"
#include "buzzer.h"
#include "jetson_uart.h"

/* 全局可见 (去掉 static) - 调试时可以直接在 Live Watch 加 g_chassis_mode 看值 */
volatile ChassisMode_e g_chassis_mode = CHASSIS_MODE_IDLE;

ChassisMode_e ChassisMode_Get(void)    { return g_chassis_mode; }
int           ChassisMode_IsIdle(void) { return g_chassis_mode == CHASSIS_MODE_IDLE; }
int           ChassisMode_IsAuto(void) { return g_chassis_mode != CHASSIS_MODE_IDLE; }

void ChassisMode_EnterAuto(int fn) {
  if (g_chassis_mode != CHASSIS_MODE_IDLE) return;     /* 只允许从 IDLE 进入 */
  if (fn < 1 || fn > 3) return;

  /* 清零里程, 停车作为干净起点 */
  Chassis_Stop();
  Chassis_ResetOdom();

  g_chassis_mode = (ChassisMode_e)fn;
  JetsonUart_SendEventBtn(fn);                  /* 告知上位机 */
}

void ChassisMode_EmergencyStop(void) {
  Chassis_Stop();
  if (g_chassis_mode != CHASSIS_MODE_IDLE) {
    g_chassis_mode = CHASSIS_MODE_IDLE;
    JetsonUart_SendEventEstop();
  }
  /* 已经在 IDLE 时按 key4 也安全, 不重复发 ESTOP */
}

void ChassisMode_FunctionDone(void) {
  if (!ChassisMode_IsAuto()) return;
  Chassis_Stop();
  g_chassis_mode = CHASSIS_MODE_IDLE;
  /* 非阻塞 3 秒蜂鸣 */
  Buzzer_OnFor(3000);
}
