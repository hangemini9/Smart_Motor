#include "motor_test.h"
#include "motor.h"
#include "buzzer.h"
#include "ultrasonic.h"
#include "chassis_mode.h"

/* Physical mapping is now direct: MOTOR_LEFT is the physical left wheel,
 * MOTOR_RIGHT is the physical right wheel. PHYS_* aliases are kept only for readability. */
#define PHYS_LEFT   MOTOR_LEFT
#define PHYS_RIGHT  MOTOR_RIGHT

MotorTest_t g_test = {
    .mode             = TEST_IDLE,
    .open_pwm         = 40,
    .tune_target      = 100.0f,
    .step_phase       = 0,
    .sensor_thresh_cm = 20.0f,
    .stop_front_cm    = 25.0f,
    .base_rpm         = 100.0f,
    .wall_target_cm   = 15.0f,
    .wall_kp          = 2.0f,
    .wall_omega_limit = 30.0f,
    .wall_omega_out   = 0.0f,
};

volatile uint32_t g_fw_build_id = 2026051705;

static UCHAR test_thread_stack[1024];
static TX_THREAD test_thread;

static void apply_mode(MotorTestMode_e new_mode) {
  /* 榛樿姣忔鍒囨崲閮藉厛鍏宠渹楦ｅ櫒, 鍙湁闇€瑕佸畠鐨勬ā寮忛噸鏂板紑鍚?*/
  Buzzer_Off();

  switch (new_mode) {
    case TEST_IDLE:
      Motor_Stop();
      break;

    case TEST_OPEN_LOOP_FWD: {
      int16_t p = (int16_t)g_test.open_pwm;
      Motor_SetPWM(MOTOR_LEFT, p);
      Motor_SetPWM(MOTOR_RIGHT, p);
      break;
    }

    case TEST_OPEN_LOOP_REV: {
      int16_t p = (int16_t)g_test.open_pwm;
      Motor_SetPWM(MOTOR_LEFT, -p);
      Motor_SetPWM(MOTOR_RIGHT, -p);
      break;
    }

    case TEST_ENC_CALIB:
      Motor_Stop();
      Motor_ResetEncoder(MOTOR_NUM);
      break;

    case TEST_RPM_100:
      Motor_SetTargetRPM(MOTOR_LEFT, 100.0f);
      Motor_SetTargetRPM(MOTOR_RIGHT, 100.0f);
      break;

    case TEST_RPM_200:
      Motor_SetTargetRPM(MOTOR_LEFT, 200.0f);
      Motor_SetTargetRPM(MOTOR_RIGHT, 200.0f);
      break;

    case TEST_STEP_RESPONSE:
      g_test.step_phase = 0;
      Motor_SetTargetRPM(MOTOR_LEFT, 0.0f);
      Motor_SetTargetRPM(MOTOR_RIGHT, 0.0f);
      break;

    case TEST_PID_TUNING:
      Motor_SetTargetRPM(MOTOR_LEFT, g_test.tune_target);
      Motor_SetTargetRPM(MOTOR_RIGHT, g_test.tune_target);
      break;

    case TEST_BUZZER:
      Motor_Stop();
      Buzzer_On();
      break;

    /* --- 浼犳劅鍣ㄨ仈鍔ㄦā寮?--- */
    case TEST_SENSOR_BEEP:
      Motor_Stop();
      /* 铚傞福鍣ㄥ湪 tick 閲屽姩鎬佹帶鍒?*/
      break;

    case TEST_DRIVE_STOP_WALL:
      /* 鐩存帴寮€濮嬬洿璧? 鍓嶆柟杩戜簡鍦?tick 閲屽仠 */
      Motor_SetTargetRPM(PHYS_LEFT,  g_test.base_rpm);
      Motor_SetTargetRPM(PHYS_RIGHT, g_test.base_rpm);
      break;

    case TEST_WALL_FOLLOW_LEFT:
      /* tick 閲屾瘡鍛ㄦ湡閮介噸鏂扮畻宸﹀彸杞?*/
      Motor_SetTargetRPM(PHYS_LEFT,  g_test.base_rpm);
      Motor_SetTargetRPM(PHYS_RIGHT, g_test.base_rpm);
      g_test.wall_omega_out = 0.0f;
      break;

    case TEST_OPEN_RIGHT_ONLY: {
      int16_t p = (int16_t)g_test.open_pwm;
      Motor_SetPWM(MOTOR_RIGHT, p);
      Motor_SetPWM(MOTOR_LEFT, 0);
      break;
    }

    case TEST_OPEN_LEFT_ONLY: {
      int16_t p = (int16_t)g_test.open_pwm;
      Motor_SetPWM(MOTOR_RIGHT, 0);
      Motor_SetPWM(MOTOR_LEFT, p);
      break;
    }

    default:
      Motor_Stop();
      break;
  }
}

static void step_response_tick(uint32_t loop_50ms) {
  /* 姣?2 绉掑垏鎹竴娆＄浉浣?(50ms 脳 40 = 2000ms) */
  uint32_t phase = (loop_50ms / 40) % 4;
  if ((int32_t)phase == g_test.step_phase) return;

  g_test.step_phase = (int32_t)phase;
  float targets[4] = {100.0f, 200.0f, -150.0f, 0.0f};
  Motor_SetTargetRPM(MOTOR_LEFT,  targets[phase]);
  Motor_SetTargetRPM(MOTOR_RIGHT, targets[phase]);
}

/* mode 9: 浠绘剰瓒呭０娉?< threshold 鈫?鑴夊啿铚傞福 (鍢€-鍢€-鍢€鎶ヨ澹?
 *         200ms 鍝?+ 200ms 闈?寰幆, 姣斿父浜洿鏄庢樉鍦版爣璇?瑙﹀彂鐘舵€? */
static void sensor_beep_tick(void) {
  static uint32_t s_pulse_counter = 0;

  int any_near = 0;
  for (int i = 0; i < US_NUM; i++) {
    float d = Ultrasonic_Get((UltrasonicID_e)i);
    if (d > 0.0f && d < g_test.sensor_thresh_cm) { any_near = 1; break; }
  }

  if (any_near) {
    /* tick 鍛ㄦ湡 50ms, 4 ticks = 200ms */
    if ((s_pulse_counter / 4) % 2 == 0) Buzzer_On();
    else                                Buzzer_Off();
    s_pulse_counter++;
  } else {
    Buzzer_Off();
    s_pulse_counter = 0;
  }
}

/* mode 10: 鐩磋蛋 + 鍓嶆柟杩戜簡鍋滆溅 + 鑴夊啿铚傞福 */
static void drive_stop_wall_tick(void) {
  static uint32_t s_stop_pulse = 0;
  float front = Ultrasonic_GetFront();

  if (front > 0.0f && front < g_test.stop_front_cm) {
    /* 鍒板浜?鈫?鍋滆溅 + 鑴夊啿铚傞福 (璺?SENSOR_BEEP 鍚屾鑺傚) */
    Motor_SetTargetRPM(PHYS_LEFT,  0.0f);
    Motor_SetTargetRPM(PHYS_RIGHT, 0.0f);
    if ((s_stop_pulse / 4) % 2 == 0) Buzzer_On();
    else                             Buzzer_Off();
    s_stop_pulse++;
  } else {
    /* 缁х画鐩磋蛋 */
    Motor_SetTargetRPM(PHYS_LEFT,  g_test.base_rpm);
    Motor_SetTargetRPM(PHYS_RIGHT, g_test.base_rpm);
    Buzzer_Off();
    s_stop_pulse = 0;
  }
}

/* mode 11: 宸﹀璺熻釜 PID
 *   璇樊 = target - left_dist (姝?= 绂诲澶繎, 搴旇鍙宠浆 = 宸﹁疆蹇彸杞參)
 *   omega = kp 脳 error, 闄愬箙 卤omega_limit
 */
static void wall_follow_tick(void) {
  float left = Ultrasonic_GetLeft();
  float omega;

  if (left < 0.0f) {
    /* 宸︿晶浼犳劅鍣ㄦ棤鏁?鈫?淇濋櫓璧疯璧扮洿绾? 涓嶈皟鑺?*/
    omega = 0.0f;
  } else {
    float err = g_test.wall_target_cm - left;
    omega = g_test.wall_kp * err;
    if (omega >  g_test.wall_omega_limit) omega =  g_test.wall_omega_limit;
    if (omega < -g_test.wall_omega_limit) omega = -g_test.wall_omega_limit;
  }

  g_test.wall_omega_out = omega;
  Motor_SetTargetRPM(PHYS_LEFT,  g_test.base_rpm + omega);
  Motor_SetTargetRPM(PHYS_RIGHT, g_test.base_rpm - omega);
}

static void test_thread_entry(ULONG arg) {
  (void)arg;
  const ULONG sleep_ticks = TX_TIMER_TICKS_PER_SECOND / 20;  /* 50ms */
  int32_t last_mode = -1;
  uint32_t loop_count = 0;

  while (1) {
    /* 浠?IDLE 鏃剁敓鏁?- AUTO_F1/2/3 鏈熼棿, motor_test 瀹屽叏澶辨椿,
     * 璁?Jetson 鐙崰搴曠洏鎺у埗鏉? 閲嶆柊杩涘叆 IDLE 鏃? 寮哄埗閲嶆柊 apply_mode. */
    if (!ChassisMode_IsIdle()) {
      last_mode = -999;  /* 鏍囪: 涓嬫鍥炲埌 IDLE 鏃跺己鍒堕噸鏂拌Е鍙?apply_mode */
      tx_thread_sleep(sleep_ticks ? sleep_ticks : 1);
      continue;
    }

    int32_t cur_mode = g_test.mode;

    /* 妯″紡鍙樺寲 鈫?涓嬪彂涓€娆?apply_mode */
    if (cur_mode != last_mode) {
      apply_mode((MotorTestMode_e)cur_mode);
      last_mode = cur_mode;
      loop_count = 0;
    }

    /* 鎸佺画杩愯鐨勬ā寮?*/
    switch (cur_mode) {
      case TEST_STEP_RESPONSE:
        step_response_tick(loop_count);
        break;

      case TEST_PID_TUNING:
        Motor_SetTargetRPM(MOTOR_LEFT,  g_test.tune_target);
        Motor_SetTargetRPM(MOTOR_RIGHT, g_test.tune_target);
        break;

      case TEST_SENSOR_BEEP:
        sensor_beep_tick();
        break;

      case TEST_DRIVE_STOP_WALL:
        drive_stop_wall_tick();
        break;

      case TEST_WALL_FOLLOW_LEFT:
        wall_follow_tick();
        break;

      case TEST_OPEN_RIGHT_ONLY:
        Motor_SetPWM(MOTOR_RIGHT, (int16_t)g_test.open_pwm);
        Motor_SetPWM(MOTOR_LEFT, 0);
        break;

      case TEST_OPEN_LEFT_ONLY:
        Motor_SetPWM(MOTOR_RIGHT, 0);
        Motor_SetPWM(MOTOR_LEFT, (int16_t)g_test.open_pwm);
        break;

      default:
        break;
    }

    loop_count++;
    tx_thread_sleep(sleep_ticks ? sleep_ticks : 1);
  }
}

UINT MotorTest_Thread_Create(VOID *memory_ptr) {
  (void)memory_ptr;
  return tx_thread_create(&test_thread, "Motor Test",
                          test_thread_entry, 0,
                          test_thread_stack, sizeof(test_thread_stack),
                          10, 10,
                          TX_NO_TIME_SLICE, TX_AUTO_START);
}

