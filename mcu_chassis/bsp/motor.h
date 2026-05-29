/*
 * @FilePath: \diansai\bsp\motor.h
 * @Description: 双电机 (MG513X 1:28) BSP - 编码器 + DRV8701E PWM/DIR + 速度PID
 *
 * 硬件映射 (一定要和实物核对！如果接反，调整本文件下面的 *_REVERSE 宏即可)
 *   左轮: 编码器 TIM3 (PA6/PA7)  PWM PC6/TIM8_CH1  DIR PD14
 *   右轮: 编码器 TIM2 (PA1/PA5)  PWM PC7/TIM8_CH2  DIR PD15
 *   驱动: 逐飞 DRV8701E (PWM + DIR 模式)
 *   电机: MG513X, 1:28, 额定 12V, 减速后空载 370rpm / 额定 300rpm
 *   电池: 22.2V (4S Lipo)
 */
#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "tim.h"
#include "tx_api.h"

/* ==================== 编码器参数 ==================== */
/**
 * 每输出轴一转的编码器累计脉冲数 - 左右独立校准!
 *
 * 校准方法 (用 mode 3):
 *   1. g_test.mode = 3   → 停车并清零编码器
 *   2. 抬起车 (避免另一轮被带动), 在某一只轮子上贴标签做参考点
 *   3. 慢慢手转那只轮 N 圈 (N 越大越精确, 推荐 5)
 *   4. 读对应 g_motor[i].encoder.total_count, 算 count/N
 *   5. 另一只轮单独再做一次
 *
 * 注意: 左右两轮如果差 3 倍以上, 大概率是电机减速比不同 —— 检查电机外壳印字!
 *       MG513 系列减速比有 1:9/1:14/1:21/1:30/1:34, 不同规格不能混用调速.
 */
/* MG513XP28_12V: 13 PPR × 2(双边沿) × 28(减速比) = 728 / 输出轴一圈
 * 左轮已实测 3666/5圈 ≈ 733, 误差 0.7% 在手转精度范围内, 取理论值 728
 * 右轮如果实测和这个值差很多 → 检查 PA1 接线 (而不是改这个常数!) */
#define ENCODER_LEFT_PULSES_PER_REV   728
#define ENCODER_RIGHT_PULSES_PER_REV  728
/* 测速 + PID 控制周期 (ms) */
#define MOTOR_CTRL_PERIOD_MS 10

/* ==================== PWM / 限压 ==================== */
/* 与 tim.c 中 htim8.Init.Period 一致；改了那边也要同步改这里 */
#define MOTOR_PWM_PERIOD 100
/* TB6612FNG 的 VM 已改为 12V 降压供电, 不再直接吃 22.2V 电池.
 * 因此 PWM 可以放到 100%; 如果以后 VM 高于 12V, 必须重新降低这个上限. */
#define MOTOR_BATTERY_V 12.0f
#define MOTOR_RATED_V   12.0f
#define MOTOR_PWM_MAX   ((int16_t)(MOTOR_PWM_PERIOD * MOTOR_RATED_V / MOTOR_BATTERY_V))  /* =100 */

/* 软件限速：留 20rpm 余量 */
#define MOTOR_MAX_RPM 350.0f

/* 注: 静摩擦死区补偿 PID_DEADZONE_PWM 定义在 motor.c 的 pid_compute 附近. */

/* ==================== 接线方向校准 ==================== */
/* 实测时车手动向前推，若读到的 RPM 是负 → 把对应 ENCODER_*_REVERSE 改成 1
 * 给一个小的正向 PWM，若车反向走 → 把对应 MOTOR_*_PWM_REVERSE 改成 1 */
/* 2026-05-17 第三轮标定 (用 motor_test mode 0/1/2/4 实测的黄金数据):
 *   - mode 0 (手转5圈): 左轮 +3667, 右轮 +3661 → 编码器侧符号正确
 *   - mode 1 (Motor_SetPWM(+40)): 旧 PWM_REVERSE=1 → raw_pwm=-40 → 车后退
 *     ⇒ TB6612 "反向" = 物理后退, 即 "正向" = 物理前进, f = +1
 *   - mode 2 (Motor_SetPWM(-40)): 车前进 ✓ 互补验证
 *   - mode 4 (target=+100): PID 跑飞到饱和后退 ⇒ PID 反馈方向错
 *   推导:
 *     f_LEFT = f_RIGHT = +1 (TB6612 正向 = 物理前进)
 *     e_LEFT = +1 (encoder UP = 物理前进)
 *     e_RIGHT = -1 (encoder DOWN = 物理前进, ENCODER_RIGHT_REVERSE=1 已经翻好了)
 *   稳定 + 方向正确的组合:
 *     PWM_REVERSE = 0 (两个都) - target+X → output+X → raw_pwm+X → TB6612 fwd → 物理前
 *     ENCODER 维持 LEFT=0, RIGHT=1
 *   配 Jetson STM32_V/W_SIGN_INVERT = False */
/* 2026-05-17 final sign calibration:
 * command +PWM/+RPM -> physical forward -> current_rpm > 0
 */
#define MOTOR_LEFT_PWM_REVERSE   1
#define MOTOR_RIGHT_PWM_REVERSE  1
#define ENCODER_LEFT_REVERSE     1
#define ENCODER_RIGHT_REVERSE    0

/* ==================== 类型 ==================== */
typedef enum {
  MOTOR_RIGHT = 0,  /* physical right wheel: encoder1 TIM3 PA6/PA7, TB6612 channel A */
  MOTOR_LEFT = 1,   /* physical left wheel:  encoder2 TIM2 PA1/PA5, TB6612 channel B */
  MOTOR_NUM
} Motor_ID;

typedef struct {
  TIM_HandleTypeDef *htim;
  int32_t last_count;
  int32_t current_count;
  int32_t delta_count;
  int32_t total_count;
  float speed_rpm;
  float speed_radps;
} Encoder_TypeDef;

typedef struct {
  float kp, ki, kd;
  float integral;
  float prev_error;
  float integral_max;
  float out_max, out_min;
  float output;
} PID_TypeDef;

typedef struct {
  Encoder_TypeDef encoder;
  PID_TypeDef pid;
  float target_rpm;
  float current_rpm;
  int16_t pwm;          /* 当前实际下发 PWM (-MAX ~ +MAX) */
  uint8_t closed_loop;  /* 0=开环 (Motor_SetPWM), 1=闭环 (Motor_SetTargetRPM) */
} Motor_TypeDef;

/* ==================== 全局 ==================== */
extern Motor_TypeDef g_motor[MOTOR_NUM];
extern TX_THREAD motor_thread;
extern TX_MUTEX motor_mutex;

/* ==================== API ==================== */
/* 在 Motor_Thread_Create 里被同步调用，外部一般不需要直接调 */
void Motor_Init(void);

/* 开环：直接给 PWM (单位: PWM count, 范围 -MOTOR_PWM_MAX ~ +MOTOR_PWM_MAX)
 * 调用后会切到开环模式，关闭 PID */
void Motor_SetPWM(Motor_ID id, int16_t pwm);

/* 闭环：给目标 RPM，由 PID 自动调节 PWM */
void Motor_SetTargetRPM(Motor_ID id, float rpm);

/* 紧急停车：双轮 PWM 直接置 0，并清 PID 积分 */
void Motor_Stop(void);

/* 运行时调 PID 参数 */
void Motor_PID_SetParams(Motor_ID id, float kp, float ki, float kd);

/* 读速 / 读累计计数 / 复位编码器 (带互斥锁，多线程安全) */
float   Motor_GetSpeedRPM(Motor_ID id);
float   Motor_GetSpeedRadPS(Motor_ID id);
int32_t Motor_GetTotalCount(Motor_ID id);
void    Motor_ResetEncoder(Motor_ID id);  /* id < MOTOR_NUM 复位单个，否则复位全部 */

UINT Motor_Thread_Create(VOID *memory_ptr);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H__ */
