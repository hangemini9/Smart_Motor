/*
 * @FilePath: \diansai\bsp\motor.c
 * @Description: 鍙岀數鏈?BSP 瀹炵幇
 *   - TIM2/TIM3 缂栫爜鍣ㄦ祴閫?(10ms 鍛ㄦ湡锛? 鍊嶉)
 *   - TIM8 PWM (PC6/PC7) + GPIO 鏂瑰悜 (PD14/PD15) 鎺у埗 DRV8701E
 *   - 鍗曠數鏈?PID 閫熷害鐜?(浣嶇疆寮?+ 绉垎闄愬箙)
 *   - 鍏ㄩ儴鐘舵€佺敱 motor_mutex 淇濇姢
 */
#include "motor.h"

/* ==================== 纭欢鎶借薄 (TB6612FNG, PWM+IN1+IN2) ==================== */
#define MOTOR_PWM_TIM         (&htim8)
#define MOTOR_RIGHT_PWM_CH    TIM_CHANNEL_1     /* PC6 -> PWMA */
#define MOTOR_LEFT_PWM_CH     TIM_CHANNEL_2     /* PC7 -> PWMB */

/* MOTOR_RIGHT = physical right wheel, encoder1 TIM3 PA6/PA7, TB6612 channel A */
#define MOTOR_RIGHT_IN1_PORT  GPIOD              /* PD14 -> AIN1 */
#define MOTOR_RIGHT_IN1_PIN   GPIO_PIN_14
#define MOTOR_RIGHT_IN2_PORT  Ain2_GPIO_Port     /* PA4  -> AIN2 */
#define MOTOR_RIGHT_IN2_PIN   Ain2_Pin

/* MOTOR_LEFT = physical left wheel, encoder2 TIM2 PA1/PA5, TB6612 channel B */
#define MOTOR_LEFT_IN1_PORT   GPIOD              /* PD15 -> BIN1 */
#define MOTOR_LEFT_IN1_PIN    GPIO_PIN_15
#define MOTOR_LEFT_IN2_PORT   Bin2_GPIO_Port     /* PC4  -> BIN2 */
#define MOTOR_LEFT_IN2_PIN    Bin2_Pin

#define MOTOR_RIGHT_ENC_TIM   (&htim3)           /* encoder1: PA6/PA7 */
#define MOTOR_LEFT_ENC_TIM    (&htim2)           /* encoder2: PA1/PA5 */

#define PI_F 3.14159265f

/* 姣忚緭鍑鸿酱涓€杞殑鑴夊啿鏁?- 鎸?Motor_ID 绱㈠紩, 宸﹀彸鍚勮嚜鐙珛鏍″噯 (motor.h) */
static const uint32_t pulses_per_rev[MOTOR_NUM] = {
    [MOTOR_LEFT]  = ENCODER_LEFT_PULSES_PER_REV,
    [MOTOR_RIGHT] = ENCODER_RIGHT_PULSES_PER_REV,
};

/* ==================== 鍏ㄥ眬 ==================== */
Motor_TypeDef g_motor[MOTOR_NUM] = {0};
TX_THREAD motor_thread;
TX_MUTEX motor_mutex;

static UCHAR motor_thread_stack[1024];

/* ==================== 鍐呴儴杈呭姪 ==================== */
static void  motor_thread_entry(ULONG thread_input);
static void  encoder_update(Motor_ID id);
static void  motor_apply_pwm(Motor_ID id, int16_t pwm);
static float pid_compute(PID_TypeDef *p, float setpoint, float measure);
static void  pid_reset(PID_TypeDef *p);

/**
 * @brief PID 榛樿鍙傛暟 (鏁村畾璧风偣锛屽疄娴嬪悗鍐嶈皟)
 *        kp 鍐冲畾鍝嶅簲閫熷害, ki 娑堥櫎绋虫€佽宸? kd 涓€鑸?0
 *        integral_max: 搴旇 >= out_max/ki, 鍚﹀垯绉垎澶熶笉鍒拌ˉ鍋跨ǔ鎬佹墍闇€鐨?PWM
 *        褰撳墠: 54/0.15 = 360, 鍙?400 鐣欎綑閲? */
static void pid_init_default(PID_TypeDef *p) {
  p->kp = 0.7f;          /* 瀹炴祴璋冨弬鍚庣殑鏈€浼樺€?*/
  p->ki = 0.2f;          /* 瀹炴祴璋冨弬鍚庣殑鏈€浼樺€?*/
  p->kd = 0.0f;
  p->integral = 0.0f;
  p->prev_error = 0.0f;
  p->integral_max = 600.0f;
  p->out_max = (float)MOTOR_PWM_MAX;
  p->out_min = -(float)MOTOR_PWM_MAX;
  p->output = 0.0f;
}

static void pid_reset(PID_TypeDef *p) {
  p->integral = 0.0f;
  p->prev_error = 0.0f;
  p->output = 0.0f;
}

/* ==================== 鍒濆鍖?==================== */
void Motor_Init(void) {
  /* --- 鏁版嵁缁撴瀯 --- */
  g_motor[MOTOR_LEFT].encoder.htim = MOTOR_LEFT_ENC_TIM;
  g_motor[MOTOR_RIGHT].encoder.htim = MOTOR_RIGHT_ENC_TIM;
  for (int i = 0; i < MOTOR_NUM; i++) {
    g_motor[i].encoder.last_count = 0;
    g_motor[i].encoder.current_count = 0;
    g_motor[i].encoder.delta_count = 0;
    g_motor[i].encoder.total_count = 0;
    g_motor[i].encoder.speed_rpm = 0.0f;
    g_motor[i].encoder.speed_radps = 0.0f;
    g_motor[i].target_rpm = 0.0f;
    g_motor[i].current_rpm = 0.0f;
    g_motor[i].pwm = 0;
    g_motor[i].closed_loop = 0;
    pid_init_default(&g_motor[i].pid);
  }

  /* --- 鍚姩缂栫爜鍣?--- */
  __HAL_TIM_SET_COUNTER(MOTOR_LEFT_ENC_TIM, 0);
  __HAL_TIM_SET_COUNTER(MOTOR_RIGHT_ENC_TIM, 0);
  HAL_TIM_Encoder_Start(MOTOR_LEFT_ENC_TIM, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(MOTOR_RIGHT_ENC_TIM, TIM_CHANNEL_ALL);

  /* --- 鍚姩 PWM (CCR=0 鈫?鍗犵┖姣?0%锛岀數鏈轰笉鍔? --- */
  __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_LEFT_PWM_CH, 0);
  __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_RIGHT_PWM_CH, 0);
  HAL_TIM_PWM_Start(MOTOR_PWM_TIM, MOTOR_LEFT_PWM_CH);
  HAL_TIM_PWM_Start(MOTOR_PWM_TIM, MOTOR_RIGHT_PWM_CH);

  /* 鏂瑰悜寮曡剼宸茬敱 MX_GPIO_Init 閰嶄负鎺ㄦ尳杈撳嚭涓斿垵濮嬩负 LOW锛屾棤闇€閲嶅閰嶇疆 */
}

/* ==================== 缂栫爜鍣ㄦ祴閫?==================== */
/**
 * @brief 璇诲彇涓€娆＄紪鐮佸櫒骞剁畻閫熷害 (10ms 鍛ㄦ湡)
 *        TIM2 鏄?32-bit, 鐩存帴鐢?int32_t 鑷劧鍥炵粫锛汿IM3 鏄?16-bit, 寮鸿浆 int16_t
 *        鍚庡啀鍋?65536 鍗婂煙鍥炵粫澶勭悊銆? */
static void encoder_update(Motor_ID id) {
  Motor_TypeDef *m = &g_motor[id];
  int32_t raw, delta;

  if (m->encoder.htim->Instance == TIM2) {
    /* 32-bit 璁℃暟鍣? int32_t 鍑忔硶澶╃劧澶勭悊鍥炵粫 */
    raw = (int32_t)__HAL_TIM_GET_COUNTER(m->encoder.htim);
    delta = raw - m->encoder.last_count;
  } else {
    /* 16-bit 璁℃暟鍣? 鎶?[0,65535] 鏄犲皠鍒?[-32768,32767], 鐒跺悗鍋氬崐鍩熷洖缁?*/
    raw = (int16_t)__HAL_TIM_GET_COUNTER(m->encoder.htim);
    delta = raw - m->encoder.last_count;
    if (delta > 32767) {
      delta -= 65536;
    } else if (delta < -32768) {
      delta += 65536;
    }
  }

  /* 鎺ョ嚎鍙嶅悜淇 */
  if ((id == MOTOR_LEFT && ENCODER_LEFT_REVERSE) ||
      (id == MOTOR_RIGHT && ENCODER_RIGHT_REVERSE)) {
    delta = -delta;
  }

  m->encoder.current_count = raw;
  m->encoder.last_count = raw;
  m->encoder.delta_count = delta;
  m->encoder.total_count += delta;

  /* RPM = (delta / 姣忚浆鑴夊啿鏁? / 鍛ㄦ湡(s) * 60, 姣忎釜杞敤鍚勮嚜鐨勬爣瀹氬€?*/
  float revs = (float)delta / (float)pulses_per_rev[id];
  float dt = (float)MOTOR_CTRL_PERIOD_MS / 1000.0f;
  float rps = revs / dt;
  m->encoder.speed_rpm = rps * 60.0f;
  m->encoder.speed_radps = rps * 2.0f * PI_F;
  m->current_rpm = m->encoder.speed_rpm;
}

/* ==================== PWM 杈撳嚭 ==================== */
/**
 * @brief 鎶婂甫绗﹀彿鐨?pwm 鍐欏埌 TB6612FNG: IN1+IN2 鎺ф柟鍚? PWM 鎺у崰绌烘瘮
 *
 * TB6612 鐪熷€艰〃:
 *   IN1=1 IN2=0 + PWM=duty 鈫?姝ｈ浆 (duty 鍗犵┖姣?
 *   IN1=0 IN2=1 + PWM=duty 鈫?鍙嶈浆
 *   IN1=0 IN2=0            鈫?鑷敱鍋滆溅 (coast)
 *   IN1=1 IN2=1            鈫?鐭矾鍒硅溅
 *
 * pwm=0 鏃舵垜浠敤 coast (IN1=0 IN2=0), 姣斿埞杞︽洿鐪佺數銆佸鐢垫満鏇村弸濂?
 * 濡傛灉鎯宠"鍋滆溅鏃朵富鍔ㄥ埞浣?, 鎶?pwm=0 鍒嗘敮鐨?in1/in2 閮芥敼鎴?GPIO_PIN_SET.
 */
static void motor_apply_pwm(Motor_ID id, int16_t pwm) {
  /* 闄愬箙 */
  if (pwm > MOTOR_PWM_MAX) pwm = MOTOR_PWM_MAX;
  if (pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;

  /* 鎺ョ嚎鍙嶅悜淇 (鏁磋溅瑁呭ソ鍚庡疄娴嬩竴娆″畾涓嬫潵) */
  int16_t raw_pwm = pwm;
  if ((id == MOTOR_LEFT && MOTOR_LEFT_PWM_REVERSE) ||
      (id == MOTOR_RIGHT && MOTOR_RIGHT_PWM_REVERSE)) {
    raw_pwm = -pwm;
  }

  GPIO_PinState in1, in2;
  uint16_t duty;
  if (raw_pwm > 0) {
    in1 = GPIO_PIN_SET;   in2 = GPIO_PIN_RESET; duty = (uint16_t)raw_pwm;
  } else if (raw_pwm < 0) {
    in1 = GPIO_PIN_RESET; in2 = GPIO_PIN_SET;   duty = (uint16_t)(-raw_pwm);
  } else {
    in1 = GPIO_PIN_RESET; in2 = GPIO_PIN_RESET; duty = 0;
  }

  if (id == MOTOR_LEFT) {
    HAL_GPIO_WritePin(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, in1);
    HAL_GPIO_WritePin(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, in2);
    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_LEFT_PWM_CH, duty);
  } else {
    HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN, in1);
    HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN, in2);
    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_RIGHT_PWM_CH, duty);
  }
  g_motor[id].pwm = pwm;
}

/* ==================== PID ==================== */
/**
 * @brief 浣嶇疆寮?PID + 鏉′欢绉垎 anti-windup
 *        褰撹緭鍑哄凡楗卞拰涓斿綋鍓嶈宸繕浼氭妸瀹冩帹寰楁洿娣辨椂, 涓嶅啀绱姞绉垎,
 *        閬垮厤闃惰穬鍝嶅簲鏃剁Н鍒嗗嵎璧锋潵 -> 瓒呰皟涓ラ噸
 */
/* 闈欐懇鎿︽鍖鸿ˉ鍋?
 * MG513 + TB6612 瀹炴祴鍚姩闇€瑕?PWM 鈮?6-9. 浣庨€?(target=9 RPM) 鏃?PID 鍒濆杈撳嚭
 * 涔熸墠 ~6, 鍗″湪姝诲尯閲岀數鏈鸿捣涓嶆潵 鈫?"涓€鍗′竴鍗?. 缁欎竴涓渶灏忔湁鏁?PWM,
 * 璁╃數鏈哄湪 setpoint 鍚屽悜鏃剁洿鎺ユ專鑴遍潤鎽╂摝.
 * 娉ㄦ剰: 鍙湪 "PID 鎯虫湞 setpoint 鏂瑰悜璧? 鏃惰ˉ, 鍙嶅悜(鍒硅溅)涓嶈ˉ. */
#define PID_DEADZONE_PWM 8.0f

static float pid_compute(PID_TypeDef *p, float setpoint, float measure) {
  float error = setpoint - measure;

  /* 璇曠畻: 鍋囪杩欐绱Н绉垎浼氭€庢牱 */
  float new_integral = p->integral + error;
  if (new_integral > p->integral_max)       new_integral = p->integral_max;
  else if (new_integral < -p->integral_max) new_integral = -p->integral_max;

  float derivative = error - p->prev_error;
  p->prev_error = error;

  float out = p->kp * error + p->ki * new_integral + p->kd * derivative;

  /* 姝诲尯鍓嶉: setpoint 闈?0 涓?output 鏂瑰悜涓?setpoint 涓€鑷? 杈撳嚭鑷冲皯 DEADZONE_PWM */
  if (setpoint > 0.0f && out > 0.0f && out < PID_DEADZONE_PWM) {
    out = PID_DEADZONE_PWM;
  } else if (setpoint < 0.0f && out < 0.0f && out > -PID_DEADZONE_PWM) {
    out = -PID_DEADZONE_PWM;
  }

  /* 杈撳嚭楗卞拰 + 鏉′欢绉垎 */
  if (out > p->out_max) {
    out = p->out_max;
    /* 浠呭綋鏈璇樊 <= 0 (鍗冲湪甯姪閫€鍑洪ケ鍜? 鎵嶅厑璁告洿鏂扮Н鍒?*/
    if (error <= 0.0f) p->integral = new_integral;
  } else if (out < p->out_min) {
    out = p->out_min;
    if (error >= 0.0f) p->integral = new_integral;
  } else {
    p->integral = new_integral;  /* 鏈ケ鍜? 姝ｅ父绱Н */
  }

  p->output = out;
  return out;
}

/* ==================== 瀵瑰 API ==================== */
void Motor_SetPWM(Motor_ID id, int16_t pwm) {
  if (id >= MOTOR_NUM) return;
  tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);
  g_motor[id].closed_loop = 0;
  g_motor[id].target_rpm = 0.0f;
  pid_reset(&g_motor[id].pid);
  motor_apply_pwm(id, pwm);
  tx_mutex_put(&motor_mutex);
}

void Motor_SetTargetRPM(Motor_ID id, float rpm) {
  if (id >= MOTOR_NUM) return;
  if (rpm > MOTOR_MAX_RPM) rpm = MOTOR_MAX_RPM;
  if (rpm < -MOTOR_MAX_RPM) rpm = -MOTOR_MAX_RPM;

  tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);
  if (!g_motor[id].closed_loop) {
    /* 浠庡紑鐜垏鍒伴棴鐜椂, 娓?PID 鐘舵€侀槻姝㈢Н鍒嗚烦鍙?*/
    pid_reset(&g_motor[id].pid);
  }
  g_motor[id].closed_loop = 1;
  g_motor[id].target_rpm = rpm;
  tx_mutex_put(&motor_mutex);
}

void Motor_Stop(void) {
  tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);
  for (int i = 0; i < MOTOR_NUM; i++) {
    g_motor[i].closed_loop = 0;
    g_motor[i].target_rpm = 0.0f;
    pid_reset(&g_motor[i].pid);
    motor_apply_pwm((Motor_ID)i, 0);
  }
  tx_mutex_put(&motor_mutex);
}

void Motor_PID_SetParams(Motor_ID id, float kp, float ki, float kd) {
  if (id >= MOTOR_NUM) return;
  tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);
  g_motor[id].pid.kp = kp;
  g_motor[id].pid.ki = ki;
  g_motor[id].pid.kd = kd;
  pid_reset(&g_motor[id].pid);
  tx_mutex_put(&motor_mutex);
}

float Motor_GetSpeedRPM(Motor_ID id) {
  if (id >= MOTOR_NUM) return 0.0f;
  float v;
  tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);
  v = g_motor[id].current_rpm;
  tx_mutex_put(&motor_mutex);
  return v;
}

float Motor_GetSpeedRadPS(Motor_ID id) {
  if (id >= MOTOR_NUM) return 0.0f;
  float v;
  tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);
  v = g_motor[id].encoder.speed_radps;
  tx_mutex_put(&motor_mutex);
  return v;
}

int32_t Motor_GetTotalCount(Motor_ID id) {
  if (id >= MOTOR_NUM) return 0;
  int32_t v;
  tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);
  v = g_motor[id].encoder.total_count;
  tx_mutex_put(&motor_mutex);
  return v;
}

void Motor_ResetEncoder(Motor_ID id) {
  tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);
  for (int i = 0; i < MOTOR_NUM; i++) {
    if (id < MOTOR_NUM && i != (int)id) continue;
    __HAL_TIM_SET_COUNTER(g_motor[i].encoder.htim, 0);
    g_motor[i].encoder.last_count = 0;
    g_motor[i].encoder.current_count = 0;
    g_motor[i].encoder.delta_count = 0;
    g_motor[i].encoder.total_count = 0;
    g_motor[i].encoder.speed_rpm = 0.0f;
    g_motor[i].encoder.speed_radps = 0.0f;
    g_motor[i].current_rpm = 0.0f;
  }
  tx_mutex_put(&motor_mutex);
}

/* ==================== 鎺у埗绾跨▼ ==================== */
static void motor_thread_entry(ULONG thread_input) {
  (void)thread_input;
  const ULONG sleep_ticks =
      TX_TIMER_TICKS_PER_SECOND * MOTOR_CTRL_PERIOD_MS / 1000;

  while (1) {
    tx_mutex_get(&motor_mutex, TX_WAIT_FOREVER);

    for (int i = 0; i < MOTOR_NUM; i++) {
      encoder_update((Motor_ID)i);
      if (g_motor[i].closed_loop) {
        float pwm = pid_compute(&g_motor[i].pid,
                                g_motor[i].target_rpm,
                                g_motor[i].current_rpm);
        motor_apply_pwm((Motor_ID)i, (int16_t)pwm);
      }
    }

    tx_mutex_put(&motor_mutex);
    tx_thread_sleep(sleep_ticks ? sleep_ticks : 1);
  }
}

UINT Motor_Thread_Create(VOID *memory_ptr) {
  UINT ret;
  (void)memory_ptr;

  ret = tx_mutex_create(&motor_mutex, "Motor Mutex", TX_NO_INHERIT);
  if (ret != TX_SUCCESS) return ret;

  /* 鍚屾鎶婄‖浠惰捣鏉?杩欐牱涓婄數鍚庣珛鍒诲彲鐢?(涓嶅繀绛夌嚎绋嬮娆¤皟搴? */
  Motor_Init();

  ret = tx_thread_create(&motor_thread, "Motor Thread",
                         motor_thread_entry, 0,
                         motor_thread_stack, sizeof(motor_thread_stack),
                         8,  /* 浼樺厛绾? 楂樹簬 ultrasonic(12)锛屼綆浜?debug(5) */
                         8,
                         TX_NO_TIME_SLICE, TX_AUTO_START);
  return ret;
}
