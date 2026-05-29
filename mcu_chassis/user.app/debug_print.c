/*
 * 调试串口输出 - CSV 格式, 用 VOFA+ / SerialPlot 实时画波形
 *
 * 列: t_ms, mode, tgt_l, act_l, pwm_l, tgt_r, act_r, pwm_r,
 *     us_right, us_front, us_left   (FRONT_L 已停用)
 * 频率: 10Hz (100ms)
 */
#include "debug_print.h"
#include "motor.h"
#include "motor_test.h"
#include "ultrasonic.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

static UCHAR debug_thread_stack[1024];
static TX_THREAD debug_thread;

static void debug_thread_entry(ULONG thread_input) {
  (void)thread_input;
  char buffer[160];
  int len;

  const char *header =
      "t_ms,mode,tgt_l,act_l,pwm_l,tgt_r,act_r,pwm_r,"
      "us_right,us_front,us_left\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)header, strlen(header), 1000);

  while (1) {
    len = snprintf(buffer, sizeof(buffer),
                   "%lu,%ld,"
                   "%.1f,%.1f,%d,"
                   "%.1f,%.1f,%d,"
                   "%.1f,%.1f,%.1f\r\n",
                   (unsigned long)HAL_GetTick(),
                   (long)g_test.mode,
                   g_motor[MOTOR_LEFT].target_rpm,
                   g_motor[MOTOR_LEFT].current_rpm,
                   (int)g_motor[MOTOR_LEFT].pwm,
                   g_motor[MOTOR_RIGHT].target_rpm,
                   g_motor[MOTOR_RIGHT].current_rpm,
                   (int)g_motor[MOTOR_RIGHT].pwm,
                   Ultrasonic_Get(US_RIGHT),
                   Ultrasonic_Get(US_FRONT),
                   Ultrasonic_Get(US_LEFT));

    if (len > 0) {
      HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)len, 100);
    }

    tx_thread_sleep(100);
  }
}

UINT Debug_Print_Thread_Create(VOID *memory_ptr) {
  (void)memory_ptr;
  return tx_thread_create(&debug_thread, "Debug Print Thread",
                          debug_thread_entry, 0, debug_thread_stack,
                          sizeof(debug_thread_stack),
                          5, 5,
                          TX_NO_TIME_SLICE, TX_AUTO_START);
}
