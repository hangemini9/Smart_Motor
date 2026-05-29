/*
 * Differential chassis kinematics.
 *
 * Physical mapping is now direct:
 *   MOTOR_LEFT  = physical left wheel
 *   MOTOR_RIGHT = physical right wheel
 *
 * Units follow JETSON_PROTOCOL.md:
 *   v: mm/s    w: mrad/s    distance: mm   angle: mrad
 */
#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "motor.h"

/* ============== 鐗╃悊瀵瑰簲鍒悕 (鍘嗗彶閬楃暀 swap 鐭) ============== */
#define WHEEL_PHYS_LEFT   MOTOR_LEFT
#define WHEEL_PHYS_RIGHT  MOTOR_RIGHT

/* ============== 鏈烘鍙傛暟 ============== */
#define CHASSIS_WHEEL_DIA_MM      65.0f
#define CHASSIS_WHEELBASE_MM      115.0f
#define CHASSIS_PPR               728     /* 杈撳嚭杞翠竴鍦堢紪鐮佸櫒鑴夊啿鏁?*/
#define CHASSIS_PI                3.14159265f
/* 姣忚剦鍐茶蛋鐨勬绫虫暟 鈮?0.2804 */
#define CHASSIS_PULSE_TO_MM       (CHASSIS_PI * CHASSIS_WHEEL_DIA_MM / (float)CHASSIS_PPR)

/* ============== 閫熷害闄愬埗 ============== */
#define CHASSIS_MAX_V_MM_S        500
#define CHASSIS_MAX_W_MRAD_S      3000

/* ============== API ============== */

/**
 * @brief 璁惧畾搴曠洏閫熷害 (宸€熻繍鍔ㄥ涓嬪彂宸﹀彸杞?RPM)
 * @param v_mm_s   绾块€熷害, +鍓?-鍚? 鑷姩閽充綅鍒?卤500
 * @param w_mrad_s 瑙掗€熷害, +CCW(杞﹀ご宸﹀亸) -CW, 鑷姩閽充綅鍒?卤3000
 */
void Chassis_SetVelocity(int v_mm_s, int w_mrad_s);

/**
 * @brief 绔嬪嵆鍋滆溅 (宸﹀彸杞洰鏍?RPM 缃?0)
 */
void Chassis_Stop(void);

/**
 * @brief 璇荤紪鐮佸櫒绱鍊?(鐗╃悊杞? 宸茬粡鍚告敹浜嗕唬鐮?enum 鍙嶈浆)
 */
int32_t Chassis_GetEncLeft(void);
int32_t Chassis_GetEncRight(void);

/**
 * @brief 娓呴浂缂栫爜鍣ㄧ疮璁? */
void Chassis_ResetOdom(void);

#ifdef __cplusplus
}
#endif

#endif
