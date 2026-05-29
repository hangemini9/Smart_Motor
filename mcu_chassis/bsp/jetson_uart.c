/*
 * Jetson 通信协议层 (USART3)
 *
 * ┌─────────────────────────────────────────────────────────────┐
 * │ ISR (USART3_IRQHandler → HAL_UART_RxCpltCallback)           │
 * │  - 收到 1 字节 → 写入 rx_line 缓冲                          │
 * │  - 遇到 \n → 置 rx_line_ready 标志                          │
 * │  - 重新启动 1 字节接收                                       │
 * └─────────────────────────────────────────────────────────────┘
 *                          │
 *                          ▼
 * ┌─────────────────────────────────────────────────────────────┐
 * │ Jetson 线程 (5ms 周期 / 200Hz):                              │
 * │  1. 如果 rx_line_ready → 解析 + 分派指令                    │
 * │  2. 看 MOVE/ROT 状态机, 到达就发 OK                          │
 * │  3. 看遥测计时器, 每 20ms 推一行 S                           │
 * │  4. 看门狗: AUTO_FN 期间 500ms 没指令 → 停车 + WDT_TIMEOUT  │
 * └─────────────────────────────────────────────────────────────┘
 */
#include "jetson_uart.h"
#include "usart.h"
#include "main.h"
#include "chassis.h"
#include "chassis_mode.h"
#include "buzzer.h"
#include "motor.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

/* ============== 配置常量 ============== */
#define RX_LINE_MAX    128
#define TX_BUF_SIZE    160
#define WATCHDOG_MS    500
#define TELE_PERIOD_MS 20      /* 50Hz */
#define TICK_MS        5       /* 主循环周期 */

#define MOVE_SPEED_MM_S    100   /* MOVE 用的固定速度 */
#define ROT_SPEED_MRAD_S   1500  /* ROT 用的固定角速度 */
#define MOVE_TIMEOUT_FACTOR 3    /* 超时倍数 (理论时间 × N) */

/* ============== ISR 共享变量 ============== */
static volatile uint8_t  s_rx_byte;
static char              rx_line[RX_LINE_MAX];
static volatile uint16_t rx_line_len = 0;
static volatile uint8_t  rx_line_ready = 0;

/* ============== 模块内状态 ============== */
static volatile uint32_t s_last_cmd_ms = 0;
static volatile uint8_t  s_wdt_fired = 0;

typedef enum {
  BLOCK_NONE = 0,
  BLOCK_MOVE,
  BLOCK_ROT,
} BlockingCmd_e;

static BlockingCmd_e s_block_cmd = BLOCK_NONE;
static int32_t       s_block_enc_l0;
static int32_t       s_block_enc_r0;
static int           s_block_target;     /* mm 或 mrad */
static int           s_block_sign;       /* +1 或 -1 */
static uint32_t      s_block_start_ms;
static uint32_t      s_block_timeout_ms;

static char tx_buf[TX_BUF_SIZE];

static UCHAR thread_stack[2048];
static TX_THREAD jetson_thread;

/* ============== 串口发送 (阻塞, 但在 460800 下 100 字节 ~ 2ms) ============== */
static void uart_send(const char *s) {
  HAL_UART_Transmit(&huart3, (uint8_t *)s, strlen(s), 50);
}

static void uart_sendf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(tx_buf, sizeof(tx_buf), fmt, ap);
  va_end(ap);
  if (len > 0 && len < (int)sizeof(tx_buf)) {
    HAL_UART_Transmit(&huart3, (uint8_t *)tx_buf, (uint16_t)len, 50);
  }
}

static void send_ok(void)             { uart_send("OK\n"); }
static void send_ok_int(int v)        { uart_sendf("OK %d\n", v); }
static void send_err(int code, const char *msg) {
  uart_sendf("ERR %d %s\n", code, msg ? msg : "");
}

/* ============== 事件队列 (跨线程安全) ==============
 * button_thread (优先级 11) 只负责 enqueue 一个事件 ID (极轻量),
 * jetson_uart_thread (优先级 9) 在主循环 drain 出来再实际发串口.
 *
 * 为什么这么设计:
 *   - button_thread 栈只有 1KB, 不能跑 vsnprintf (会炸栈)
 *   - tx_buf 是 static 共享的, 不能被两个线程同时写
 *   → 所有 UART TX 集中到 jetson_uart_thread 一个线程里, 彻底消除竞争
 *
 * SPSC (单生产者单消费者) 环形队列, volatile head/tail, 单核 MCU 无需加锁.
 */
typedef enum {
  EVT_READY = 0,
  EVT_BTN_1,
  EVT_BTN_2,
  EVT_BTN_3,
  EVT_ESTOP,
} PendingEvent_e;

#define EVENT_Q_SIZE 8
static volatile PendingEvent_e event_q[EVENT_Q_SIZE];
static volatile uint8_t        event_q_head = 0;
static volatile uint8_t        event_q_tail = 0;

static void event_enqueue(PendingEvent_e e) {
  uint8_t next = (uint8_t)((event_q_head + 1) % EVENT_Q_SIZE);
  if (next == event_q_tail) return;   /* 队列满 (正常不会发生), 丢弃 */
  event_q[event_q_head] = e;
  event_q_head = next;
}

/* 在 jetson_uart_thread 主循环里调用, 把积压的事件实际发出去 */
static void event_drain(void) {
  while (event_q_tail != event_q_head) {
    PendingEvent_e e = event_q[event_q_tail];
    event_q_tail = (uint8_t)((event_q_tail + 1) % EVENT_Q_SIZE);
    switch (e) {
      case EVT_READY: uart_send("READY\n"); break;
      case EVT_BTN_1: uart_send("BTN 1\n"); break;
      case EVT_BTN_2: uart_send("BTN 2\n"); break;
      case EVT_BTN_3: uart_send("BTN 3\n"); break;
      case EVT_ESTOP: uart_send("ESTOP\n"); break;
      default: break;
    }
  }
}

/* ============== 公开事件 API (只入队, 极轻量, 任何线程可调) ============== */
void JetsonUart_SendEventReady(void) { event_enqueue(EVT_READY); }
void JetsonUart_SendEventBtn(int fn) {
  if      (fn == 1) event_enqueue(EVT_BTN_1);
  else if (fn == 2) event_enqueue(EVT_BTN_2);
  else if (fn == 3) event_enqueue(EVT_BTN_3);
}
void JetsonUart_SendEventEstop(void) { event_enqueue(EVT_ESTOP); }

/* ============== 遥测 S 行 ==============
 * 格式: S <ts_ms> <enc_l> <enc_r> <rpm_l> <rpm_r> <mode> <estop>
 * 超声波字段已移除 (全功能改用 LiDAR 实现).
 */
static void send_state(void) {
  uart_sendf("S %lu %ld %ld %d %d %d 0\n",
             (unsigned long)HAL_GetTick(),
             (long)Chassis_GetEncLeft(),
             (long)Chassis_GetEncRight(),
             (int)g_motor[WHEEL_PHYS_LEFT].current_rpm,
             (int)g_motor[WHEEL_PHYS_RIGHT].current_rpm,
             (int)ChassisMode_Get());
}

/* ============== MOVE / ROT 状态机 ============== */
static void start_move(int dist_mm) {
  if (dist_mm == 0) { send_ok_int(0); return; }

  s_block_enc_l0 = Chassis_GetEncLeft();
  s_block_enc_r0 = Chassis_GetEncRight();
  s_block_target = abs(dist_mm);
  s_block_sign = (dist_mm > 0) ? 1 : -1;
  s_block_start_ms = HAL_GetTick();
  /* 超时 = 目标距离 / 速度 × 倍数, 至少给 1 秒 buffer */
  s_block_timeout_ms = (uint32_t)(s_block_target * 1000 / MOVE_SPEED_MM_S) * MOVE_TIMEOUT_FACTOR + 1000;
  s_block_cmd = BLOCK_MOVE;

  Chassis_SetVelocity(MOVE_SPEED_MM_S * s_block_sign, 0);
}

static void start_rot(int angle_mrad) {
  if (angle_mrad == 0) { send_ok_int(0); return; }

  s_block_enc_l0 = Chassis_GetEncLeft();
  s_block_enc_r0 = Chassis_GetEncRight();
  s_block_target = abs(angle_mrad);
  s_block_sign = (angle_mrad > 0) ? 1 : -1;
  s_block_start_ms = HAL_GetTick();
  s_block_timeout_ms = (uint32_t)(s_block_target * 1000 / ROT_SPEED_MRAD_S) * MOVE_TIMEOUT_FACTOR + 1000;
  s_block_cmd = BLOCK_ROT;

  Chassis_SetVelocity(0, ROT_SPEED_MRAD_S * s_block_sign);
}

/* 计算当前已经走了多少 / 转了多少 (按符号还原) */
static int compute_traveled_mm(void) {
  int32_t dl = Chassis_GetEncLeft()  - s_block_enc_l0;
  int32_t dr = Chassis_GetEncRight() - s_block_enc_r0;
  int32_t avg = (dl + dr) / 2;
  return (int)((float)avg * CHASSIS_PULSE_TO_MM);
}

static int compute_rotated_mrad(void) {
  int32_t dl = Chassis_GetEncLeft()  - s_block_enc_l0;
  int32_t dr = Chassis_GetEncRight() - s_block_enc_r0;
  /* 旋转角 (rad) = (右轮位移 - 左轮位移) / 轮距
   * 单位 mrad = ×1000 */
  float diff_mm = (float)(dr - dl) * CHASSIS_PULSE_TO_MM;
  float angle_rad = diff_mm / CHASSIS_WHEELBASE_MM;
  return (int)(angle_rad * 1000.0f);
}

/* 周期检查 MOVE/ROT 是否完成 */
static void tick_block_cmd(void) {
  if (s_block_cmd == BLOCK_NONE) return;

  /* 超时保护 */
  if (HAL_GetTick() - s_block_start_ms > s_block_timeout_ms) {
    Chassis_Stop();
    if (s_block_cmd == BLOCK_MOVE) send_err(5, "TIMEOUT");
    else                           send_err(5, "TIMEOUT");
    s_block_cmd = BLOCK_NONE;
    return;
  }

  if (s_block_cmd == BLOCK_MOVE) {
    int actual = compute_traveled_mm();
    if (abs(actual) >= s_block_target) {
      Chassis_Stop();
      send_ok_int(actual);
      s_block_cmd = BLOCK_NONE;
    }
  } else if (s_block_cmd == BLOCK_ROT) {
    int actual = compute_rotated_mrad();
    if (abs(actual) >= s_block_target) {
      Chassis_Stop();
      send_ok_int(actual);
      s_block_cmd = BLOCK_NONE;
    }
  }
}

/* 取消当前 MOVE/ROT, 发送当前已完成进度作为 OK */
static void cancel_block_cmd(void) {
  if (s_block_cmd == BLOCK_NONE) return;

  Chassis_Stop();
  if (s_block_cmd == BLOCK_MOVE) send_ok_int(compute_traveled_mm());
  else                           send_ok_int(compute_rotated_mrad());
  s_block_cmd = BLOCK_NONE;
}

/* ============== 命令解析 ============== */
/* skip leading spaces, parse signed int, advance pointer past number */
static int parse_int(const char **pp) {
  while (**pp == ' ' || **pp == '\t') (*pp)++;
  char *end;
  long v = strtol(*pp, &end, 10);
  if (end == *pp) return 0;     /* no number */
  *pp = end;
  return (int)v;
}

static int starts_with(const char *line, const char *word, const char **args_out) {
  size_t n = strlen(word);
  for (size_t i = 0; i < n; i++) {
    if (toupper((unsigned char)line[i]) != word[i]) return 0;
  }
  char next = line[n];
  if (next != ' ' && next != '\t' && next != '\0') return 0;
  if (args_out) *args_out = line + n;
  return 1;
}

static void cmd_v(const char *args) {
  if (!ChassisMode_IsAuto()) { send_err(3, "WRONG_MODE"); return; }
  cancel_block_cmd();
  int v = parse_int(&args);
  int w = parse_int(&args);
  Chassis_SetVelocity(v, w);
  send_ok();
}

static void cmd_move(const char *args) {
  if (!ChassisMode_IsAuto()) { send_err(3, "WRONG_MODE"); return; }
  cancel_block_cmd();
  int dist = parse_int(&args);
  start_move(dist);    /* 完成后再发 OK */
}

static void cmd_rot(const char *args) {
  if (!ChassisMode_IsAuto()) { send_err(3, "WRONG_MODE"); return; }
  cancel_block_cmd();
  int ang = parse_int(&args);
  start_rot(ang);
}

static void cmd_stop(void) {
  cancel_block_cmd();
  Chassis_Stop();
  send_ok();
}

static void cmd_ping(void)        { send_ok(); }
static void cmd_q(void)           { send_state(); }
static void cmd_fn_done(void) {
  ChassisMode_FunctionDone();
  send_ok();
}
static void cmd_buzz(const char *args) {
  int ms = parse_int(&args);
  if (ms < 1)       ms = 1;
  if (ms > 10000)   ms = 10000;
  Buzzer_OnFor((uint32_t)ms);
  send_ok();
}
static void cmd_reset_odom(void) {
  Chassis_ResetOdom();
  send_ok();
}

static void process_line(const char *line) {
  /* 跳过前导空格 */
  while (*line == ' ' || *line == '\t') line++;
  if (!*line) return;

  /* 喂看门狗 */
  s_last_cmd_ms = HAL_GetTick();
  s_wdt_fired = 0;

  const char *args = NULL;
  if      (starts_with(line, "PING",       &args)) cmd_ping();
  else if (starts_with(line, "V",          &args)) cmd_v(args);
  else if (starts_with(line, "MOVE",       &args)) cmd_move(args);
  else if (starts_with(line, "ROT",        &args)) cmd_rot(args);
  else if (starts_with(line, "STOP",       &args)) cmd_stop();
  else if (starts_with(line, "FN_DONE",    &args)) cmd_fn_done();
  else if (starts_with(line, "BUZZ",       &args)) cmd_buzz(args);
  else if (starts_with(line, "Q",          &args)) cmd_q();
  else if (starts_with(line, "RESET_ODOM", &args)) cmd_reset_odom();
  else send_err(1, "BAD_CMD");
}

/* ============== HAL ISR Callback ============== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance != USART3) return;

  char c = (char)s_rx_byte;

  if (c == '\n' || c == '\r') {
    if (rx_line_len > 0) {
      rx_line[rx_line_len] = '\0';
      rx_line_ready = 1;
      rx_line_len = 0;
    }
  } else if (rx_line_len < RX_LINE_MAX - 1) {
    rx_line[rx_line_len++] = c;
  } else {
    /* 缓冲溢出 - 丢弃整行 */
    rx_line_len = 0;
  }

  /* 重启接收 (下一个字节) */
  HAL_UART_Receive_IT(huart, (uint8_t *)&s_rx_byte, 1);
}

/* ============== 看门狗 ============== */
static void check_watchdog(void) {
  if (!ChassisMode_IsAuto()) return;       /* IDLE 不看 */
  if (s_block_cmd != BLOCK_NONE) return;   /* MOVE/ROT 进行中, 自己内部计时 */
  if (s_wdt_fired) return;

  if (HAL_GetTick() - s_last_cmd_ms > WATCHDOG_MS) {
    Chassis_Stop();
    uart_send("WDT_TIMEOUT\n");
    s_wdt_fired = 1;
  }
}

/* ============== 主线程 ============== */
static void thread_entry(ULONG arg) {
  (void)arg;

  /* 抬高 USART3 中断优先级到 5 (允许 ISR 内调用 TX HAL API) */
  HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);

  /* 启动单字节接收 */
  HAL_UART_Receive_IT(&huart3, (uint8_t *)&s_rx_byte, 1);

  /* 等其他线程都起来再说 READY */
  tx_thread_sleep(200);
  JetsonUart_SendEventReady();

  s_last_cmd_ms = HAL_GetTick();
  uint32_t last_tele_ms = HAL_GetTick();

  while (1) {
    /* 0. 把 button_thread / chassis_mode 投递的事件实际发出去 */
    event_drain();

    /* 1. 处理一行接收 */
    if (rx_line_ready) {
      static char local_line[RX_LINE_MAX];
      __disable_irq();
      memcpy(local_line, rx_line, RX_LINE_MAX);
      rx_line_ready = 0;
      __enable_irq();
      process_line(local_line);
    }

    /* 2. MOVE/ROT 状态机 tick */
    tick_block_cmd();

    /* 3. 遥测 */
    uint32_t now = HAL_GetTick();
    if (now - last_tele_ms >= TELE_PERIOD_MS) {
      last_tele_ms = now;
      send_state();
    }

    /* 4. 看门狗 */
    check_watchdog();

    tx_thread_sleep(TICK_MS);
  }
}

UINT JetsonUart_Thread_Create(VOID *memory_ptr) {
  (void)memory_ptr;
  return tx_thread_create(&jetson_thread, "Jetson UART",
                          thread_entry, 0,
                          thread_stack, sizeof(thread_stack),
                          9, 9,           /* 优先级 9 */
                          TX_NO_TIME_SLICE, TX_AUTO_START);
}
