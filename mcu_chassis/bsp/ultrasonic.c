/*
 * 3 路超声波驱动 (原本 4 路, US_FRONT_L 硬件坏停用)
 *
 * 实现要点:
 *   - 顺序触发: 同一时刻只激活一只, 避免空气中互相串扰
 *   - 跳过 idx 2 (FRONT_L), 该路 g_us[].valid 永远为 0
 *   - ISR 用同一 HAL_TIM_IC_CaptureCallback 分发到各 timer
 *   - 修复了 CubeMX 生成的 tim.c 里 INDIRECT 通道 polarity 和 ARR 太小的 bug
 */
#include "ultrasonic.h"
#include "tim.h"
#include "main.h"
#include "gpio.h"

#define US_TIMEOUT_MS         30
#define US_INTER_SENSOR_MS    5
#define US_TRIG_PULSE_US      12
#define US_FILTER_N           5
#define US_MIN_DIST_CM        2.0f
#define US_MAX_DIST_CM        400.0f
#define US_SOUND_CM_PER_US    0.01715f

/* ============== 每只传感器的硬件描述 ============== */
typedef struct {
  GPIO_TypeDef       *trig_port;
  uint16_t            trig_pin;
  TIM_HandleTypeDef  *htim;          /* NULL = 该路已停用 */
  uint32_t            ch_rising;
  uint32_t            ch_falling;
  uint32_t            active_rising;
  uint32_t            active_falling;
} UsHw_t;

static const UsHw_t us_hw[US_NUM] = {
  [US_RIGHT] = {
    .trig_port = TRIG1_GPIO_Port, .trig_pin = TRIG1_Pin,
    .htim = &htim1,
    .ch_rising = TIM_CHANNEL_1, .ch_falling = TIM_CHANNEL_2,
    .active_rising = HAL_TIM_ACTIVE_CHANNEL_1,
    .active_falling = HAL_TIM_ACTIVE_CHANNEL_2,
  },
  [US_FRONT] = {
    .trig_port = THRG2_GPIO_Port, .trig_pin = THRG2_Pin,
    .htim = &htim4,
    .ch_rising = TIM_CHANNEL_3, .ch_falling = TIM_CHANNEL_4,
    .active_rising = HAL_TIM_ACTIVE_CHANNEL_3,
    .active_falling = HAL_TIM_ACTIVE_CHANNEL_4,
  },
  /* [2] 故意空着, htim=NULL → 上层 skip. 原 FRONT_L 硬件已坏 */
  [US_LEFT] = {
    .trig_port = TRIG4_GPIO_Port, .trig_pin = TRIG4_Pin,
    .htim = &htim12,
    .ch_rising = TIM_CHANNEL_1, .ch_falling = TIM_CHANNEL_2,
    .active_rising = HAL_TIM_ACTIVE_CHANNEL_1,
    .active_falling = HAL_TIM_ACTIVE_CHANNEL_2,
  },
};

/* ============== 每只传感器的运行时状态 ============== */
typedef struct {
  volatile uint32_t t_rising;
  volatile uint32_t t_falling;
  volatile uint8_t  got_falling;
  float    filter_buf[US_FILTER_N];
  uint8_t  filter_idx;
  uint8_t  filter_count;
} UsRt_t;

static UsRt_t us_rt[US_NUM];

Ultrasonic_Data_t g_us[US_NUM];

static UCHAR thread_stack[1024];
static TX_THREAD ultrasonic_thread;

/* htim → id 反查 (只查启用的) */
static inline int htim_to_id(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM1)  return US_RIGHT;
  if (htim->Instance == TIM4)  return US_FRONT;
  if (htim->Instance == TIM12) return US_LEFT;
  /* TIM5 不再监听 (FRONT_L 停用) */
  return -1;
}

static void us_delay(uint32_t us) {
  __HAL_TIM_SET_COUNTER(&htim9, 0);
  while (__HAL_TIM_GET_COUNTER(&htim9) < us) { }
}

static float median5(const float *src) {
  float a[5];
  for (int i = 0; i < 5; i++) a[i] = src[i];
  for (int i = 0; i < 4; i++) {
    for (int j = i + 1; j < 5; j++) {
      if (a[i] > a[j]) { float t = a[i]; a[i] = a[j]; a[j] = t; }
    }
  }
  return a[2];
}

static void fix_indirect_falling_polarity(TIM_HandleTypeDef *htim, uint32_t falling_ch) {
  TIM_IC_InitTypeDef ic = {0};
  ic.ICPolarity  = TIM_INPUTCHANNELPOLARITY_FALLING;
  ic.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  ic.ICPrescaler = TIM_ICPSC_DIV1;
  ic.ICFilter    = 0;
  HAL_TIM_IC_ConfigChannel(htim, &ic, falling_ch);
}

static float measure_one(int id) {
  const UsHw_t *hw = &us_hw[id];
  UsRt_t *rt = &us_rt[id];

  rt->got_falling = 0;
  __HAL_TIM_SET_COUNTER(hw->htim, 0);

  HAL_GPIO_WritePin(hw->trig_port, hw->trig_pin, GPIO_PIN_SET);
  us_delay(US_TRIG_PULSE_US);
  HAL_GPIO_WritePin(hw->trig_port, hw->trig_pin, GPIO_PIN_RESET);

  uint32_t waited = 0;
  while (!rt->got_falling && waited < US_TIMEOUT_MS) {
    tx_thread_sleep(1);
    waited++;
  }

  if (!rt->got_falling) return -1.0f;

  uint32_t r = rt->t_rising;
  uint32_t f = rt->t_falling;
  uint32_t dur;
  if (f >= r) {
    dur = f - r;
  } else {
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(hw->htim);
    dur = (arr - r) + f + 1;
  }

  float dist = (float)dur * US_SOUND_CM_PER_US;
  if (dist < US_MIN_DIST_CM || dist > US_MAX_DIST_CM) return -1.0f;
  return dist;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
  int id = htim_to_id(htim);
  if (id < 0) return;

  const UsHw_t *hw = &us_hw[id];
  UsRt_t *rt = &us_rt[id];
  uint32_t ch = HAL_TIM_GetActiveChannel(htim);

  if (ch == hw->active_rising) {
    rt->t_rising = HAL_TIM_ReadCapturedValue(htim, hw->ch_rising);
  } else if (ch == hw->active_falling) {
    rt->t_falling = HAL_TIM_ReadCapturedValue(htim, hw->ch_falling);
    rt->got_falling = 1;
  }
}

static void ultrasonic_thread_entry(ULONG arg) {
  (void)arg;

  HAL_TIM_Base_Start(&htim9);

  /* 修 CubeMX 默认 ARR 太小的 bug (~34cm 距离会溢出) */
  __HAL_TIM_SET_AUTORELOAD(&htim1,  0xFFFF);
  __HAL_TIM_SET_AUTORELOAD(&htim4,  0xFFFF);
  __HAL_TIM_SET_AUTORELOAD(&htim12, 0xFFFF);

  /* 修 CubeMX 漏写的 INDIRECT 通道 polarity */
  fix_indirect_falling_polarity(&htim4,  TIM_CHANNEL_4);
  fix_indirect_falling_polarity(&htim12, TIM_CHANNEL_2);
  /* TIM5 不需要修 (该路已停用) */

  /* NVIC 优先级 */
  HAL_NVIC_SetPriority(TIM1_CC_IRQn,        5, 0);
  HAL_NVIC_SetPriority(TIM4_IRQn,           5, 0);
  HAL_NVIC_SetPriority(TIM8_BRK_TIM12_IRQn, 5, 0);

  /* 初始化 + 启动 IC 中断 (跳过 htim=NULL 的路) */
  for (int i = 0; i < US_NUM; i++) {
    g_us[i].distance_cm          = -1.0f;
    g_us[i].distance_filtered_cm = -1.0f;
    g_us[i].valid                = 0;
    g_us[i].fail_count           = 0;

    if (us_hw[i].htim == NULL) continue;
    HAL_TIM_IC_Start_IT(us_hw[i].htim, us_hw[i].ch_rising);
    HAL_TIM_IC_Start_IT(us_hw[i].htim, us_hw[i].ch_falling);
  }

  while (1) {
    for (int i = 0; i < US_NUM; i++) {
      if (us_hw[i].htim == NULL) continue;   /* 跳过停用的 */

      float d = measure_one(i);
      UsRt_t *rt = &us_rt[i];

      if (d > 0.0f) {
        g_us[i].distance_cm = d;
        rt->filter_buf[rt->filter_idx] = d;
        rt->filter_idx = (rt->filter_idx + 1) % US_FILTER_N;
        if (rt->filter_count < US_FILTER_N) rt->filter_count++;

        if (rt->filter_count >= 3) {
          float tmp[US_FILTER_N];
          for (int k = 0; k < rt->filter_count; k++) tmp[k] = rt->filter_buf[k];
          for (int k = rt->filter_count; k < US_FILTER_N; k++) tmp[k] = d;
          g_us[i].distance_filtered_cm = median5(tmp);
        } else {
          g_us[i].distance_filtered_cm = d;
        }
        g_us[i].valid = 1;
      } else {
        g_us[i].fail_count++;
        g_us[i].valid = 0;
      }

      tx_thread_sleep(US_INTER_SENSOR_MS);
    }
  }
}

float Ultrasonic_Get(UltrasonicID_e id) {
  if (id >= US_NUM) return -1.0f;
  return g_us[id].valid ? g_us[id].distance_filtered_cm : -1.0f;
}

float Ultrasonic_GetRight(void) { return Ultrasonic_Get(US_RIGHT); }
float Ultrasonic_GetLeft(void)  { return Ultrasonic_Get(US_LEFT); }
float Ultrasonic_GetFront(void) { return Ultrasonic_Get(US_FRONT); }

UINT Ultrasonic_Thread_Create(VOID *memory_ptr) {
  (void)memory_ptr;
  return tx_thread_create(&ultrasonic_thread, "Ultrasonic",
                          ultrasonic_thread_entry, 0,
                          thread_stack, sizeof(thread_stack),
                          12, 12,
                          TX_NO_TIME_SLICE, TX_AUTO_START);
}
