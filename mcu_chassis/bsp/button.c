#include "button.h"
#include "main.h"
#include "chassis_mode.h"

#define POLL_MS         10    /* 10ms 轮询 */
#define DEBOUNCE_CYCLES 2     /* 2 × 10ms = 20ms 防抖 */

typedef struct {
  GPIO_TypeDef *port;
  uint16_t      pin;
  uint8_t       stable_state;  /* 当前稳定电平: 1=松开(高), 0=按下(低) */
  uint8_t       cand_state;    /* 候选电平 */
  uint8_t       cand_count;    /* 已连续观测到候选电平的轮询次数 */
  int           fn;             /* 1/2/3 = 进入对应功能, 4 = 紧急停车 */
} Btn_t;

static Btn_t btns[] = {
  { .port = key1_GPIO_Port, .pin = key1_Pin, .stable_state = 1, .cand_state = 1, .cand_count = 0, .fn = 1 },
  { .port = key2_GPIO_Port, .pin = key2_Pin, .stable_state = 1, .cand_state = 1, .cand_count = 0, .fn = 2 },
  { .port = key3_GPIO_Port, .pin = key3_Pin, .stable_state = 1, .cand_state = 1, .cand_count = 0, .fn = 3 },
  { .port = key4_GPIO_Port, .pin = key4_Pin, .stable_state = 1, .cand_state = 1, .cand_count = 0, .fn = 4 },
};
#define NUM_BTNS (sizeof(btns) / sizeof(btns[0]))

static UCHAR thread_stack[1024];   /* 1KB: 调用链含 Motor 互斥锁 + chassis 函数, 512 偏紧 */
static TX_THREAD btn_thread;

static void handle_press(int fn) {
  if (fn == 4) {
    /* key4 任何模式生效 */
    ChassisMode_EmergencyStop();
  } else if (fn >= 1 && fn <= 3) {
    /* key1/2/3 仅 IDLE 才进入 AUTO_FN (函数内已判断) */
    ChassisMode_EnterAuto(fn);
  }
}

static void poll_once(void) {
  for (size_t i = 0; i < NUM_BTNS; i++) {
    Btn_t *b = &btns[i];
    uint8_t cur = HAL_GPIO_ReadPin(b->port, b->pin);   /* GPIO_PIN_SET(1) / RESET(0) */

    if (cur == b->stable_state) {
      /* 没变化 */
      b->cand_count = 0;
      continue;
    }

    /* 与上次候选一致 → 计数 */
    if (cur == b->cand_state) {
      b->cand_count++;
      if (b->cand_count >= DEBOUNCE_CYCLES) {
        /* 防抖通过 → 状态确认变化 */
        b->stable_state = cur;
        b->cand_count = 0;
        /* 下降沿 = 按下 */
        if (cur == GPIO_PIN_RESET) {
          handle_press(b->fn);
        }
      }
    } else {
      /* 新候选 */
      b->cand_state = cur;
      b->cand_count = 1;
    }
  }
}

static void thread_entry(ULONG arg) {
  (void)arg;
  while (1) {
    poll_once();
    tx_thread_sleep(POLL_MS);
  }
}

UINT Button_Thread_Create(VOID *memory_ptr) {
  (void)memory_ptr;
  return tx_thread_create(&btn_thread, "Buttons",
                          thread_entry, 0,
                          thread_stack, sizeof(thread_stack),
                          11, 11,         /* 优先级 11 */
                          TX_NO_TIME_SLICE, TX_AUTO_START);
}
