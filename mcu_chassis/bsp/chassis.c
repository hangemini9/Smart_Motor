#include "chassis.h"
#include "motor.h"

/* ============== 内部工具 ============== */
static int clamp_int(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

/* mm/s → RPM:  rpm = v * 60 / (π × D) */
static float mm_per_s_to_rpm(float v_mm_s) {
  return v_mm_s * 60.0f / (CHASSIS_PI * CHASSIS_WHEEL_DIA_MM);
}

/* ============== API ============== */

void Chassis_SetVelocity(int v_mm_s, int w_mrad_s) {
  /* 钳位 */
  v_mm_s   = clamp_int(v_mm_s,   -CHASSIS_MAX_V_MM_S,    CHASSIS_MAX_V_MM_S);
  w_mrad_s = clamp_int(w_mrad_s, -CHASSIS_MAX_W_MRAD_S,  CHASSIS_MAX_W_MRAD_S);

  /* 零速度 = 硬停, 不靠 PID 慢慢收 (PID 在 Kp 偏软时刹车很慢, 上位机
   * 发 V 0 0 期望立刻停, 不应该等几秒) */
  if (v_mm_s == 0 && w_mrad_s == 0) {
    Motor_Stop();
    return;
  }

  /* 差速运动学:
   *   v_left  = v - w × L/2   (左轮线速度 mm/s)
   *   v_right = v + w × L/2
   * w_rad_s = w_mrad_s / 1000
   */
  float v       = (float)v_mm_s;
  float w_rad_s = (float)w_mrad_s * 0.001f;
  float half_L  = CHASSIS_WHEELBASE_MM * 0.5f;

  float v_left  = v - w_rad_s * half_L;
  float v_right = v + w_rad_s * half_L;

  float rpm_left  = mm_per_s_to_rpm(v_left);
  float rpm_right = mm_per_s_to_rpm(v_right);

  Motor_SetTargetRPM(WHEEL_PHYS_LEFT,  rpm_left);
  Motor_SetTargetRPM(WHEEL_PHYS_RIGHT, rpm_right);
}

void Chassis_Stop(void) {
  /* 强制 PWM=0 + 关闭闭环 + 清 PID 积分 (立刻硬停, 比把 target 设 0 快很多) */
  Motor_Stop();
}

int32_t Chassis_GetEncLeft(void) {
  return Motor_GetTotalCount(WHEEL_PHYS_LEFT);
}

int32_t Chassis_GetEncRight(void) {
  return Motor_GetTotalCount(WHEEL_PHYS_RIGHT);
}

void Chassis_ResetOdom(void) {
  /* MOTOR_NUM 作为 id 时 Motor_ResetEncoder 复位全部 */
  Motor_ResetEncoder(MOTOR_NUM);
}
