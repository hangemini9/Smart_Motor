/*
 * 蜂鸣器 (PC9) - 有源蜂鸣器, 低电平触发
 *
 *   BUZZER_SOUND()  → PC9 拉低 → 响
 *   BUZZER_SILENT() → PC9 拉高 → 静音
 *
 * 有源蜂鸣器不需要方波驱动. 后台线程只负责 Buzzer_OnFor() 的定时自动关闭,
 * sleep 轮询, 几乎不占 CPU.
 */
#include "buzzer.h"
#include "main.h"

/* 低电平触发: 响 = LOW, 静音 = HIGH */
#define BUZZER_SOUND()   HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_RESET)
#define BUZZER_SILENT()  HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET)

static volatile uint8_t  s_buzzer_on   = 0;
static volatile uint32_t s_auto_off_at = 0;   /* 0 = 无定时关闭; 否则是 HAL_GetTick 目标值 */

static UCHAR  buzzer_stack[1024];
static TX_THREAD buzzer_thread;

void Buzzer_On(void) {
  s_auto_off_at = 0;
  s_buzzer_on   = 1;
  BUZZER_SOUND();
}

void Buzzer_Off(void) {
  s_buzzer_on   = 0;
  s_auto_off_at = 0;
  BUZZER_SILENT();
}

void Buzzer_OnFor(uint32_t ms) {
  s_auto_off_at = HAL_GetTick() + ms;
  s_buzzer_on   = 1;
  BUZZER_SOUND();
}

void Buzzer_BeepMs(uint32_t ms) {
  Buzzer_On();
  tx_thread_sleep(ms);
  Buzzer_Off();
}

/* 后台线程: 仅处理 Buzzer_OnFor 的定时关闭 */
static void buzzer_thread_entry(ULONG arg) {
  (void)arg;
  BUZZER_SILENT();          /* 线程一启动就确保静音 */
  s_buzzer_on = 0;

  while (1) {
    uint32_t off_at = s_auto_off_at;
    if (off_at != 0 && (int32_t)(HAL_GetTick() - off_at) >= 0) {
      Buzzer_Off();         /* 到点自动关 (Buzzer_Off 内部会清 s_auto_off_at) */
    }
    tx_thread_sleep(10);    /* 10ms 轮询, CPU 占用可忽略 */
  }
}

UINT Buzzer_Thread_Create(VOID *memory_ptr) {
  (void)memory_ptr;
  return tx_thread_create(&buzzer_thread, "Buzzer",
                          buzzer_thread_entry, 0,
                          buzzer_stack, sizeof(buzzer_stack),
                          15, 15,
                          TX_NO_TIME_SLICE, TX_AUTO_START);
}
