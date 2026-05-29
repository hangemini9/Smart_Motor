/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    app_threadx.c
 * @author  MCD Application Team
 * @brief   ThreadX applicative file
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2021 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app_threadx.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "buzzer.h"
#include "button.h"
#include "debug_print.h"
#include "jetson_uart.h"
#include "motor.h"
#include "motor_test.h"
#include "ultrasonic.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/**
  * @brief  Application ThreadX Initialization.
  * @param memory_ptr: memory pointer
  * @retval int
  */
UINT App_ThreadX_Init(VOID *memory_ptr)
{
  UINT ret = TX_SUCCESS;
  TX_BYTE_POOL *byte_pool = (TX_BYTE_POOL*)memory_ptr;

  /* USER CODE BEGIN App_ThreadX_Init */
  /* 创建电机控制线程 (编码器测速 + PWM/DIR 输出 + PID 速度环) */
  ret = Motor_Thread_Create(byte_pool);
  if (ret != TX_SUCCESS) {
    return ret;
  }

  /* 超声波线程 - v1.1 起停用 (全功能改用 LiDAR 实现)
   * 代码保留在 bsp/ultrasonic.c, 如需恢复, 取消下面注释即可. */
  /*
  ret = Ultrasonic_Thread_Create(byte_pool);
  if (ret != TX_SUCCESS) {
    return ret;
  }
  */

  /* 创建串口调试打印线程 */
  ret = Debug_Print_Thread_Create(byte_pool);
  if (ret != TX_SUCCESS) {
    return ret;
  }

  /* 创建电机测试线程 (通过 g_test.mode 切换测试场景, 包含传感器联动) */
  ret = MotorTest_Thread_Create(byte_pool);
  if (ret != TX_SUCCESS) {
    return ret;
  }

  /* 创建蜂鸣器线程 (软件方波驱动无源蜂鸣器) */
  ret = Buzzer_Thread_Create(byte_pool);
  if (ret != TX_SUCCESS) {
    return ret;
  }

  /* 创建按键线程 (key1/2/3 进入 AUTO_FN, key4 紧急停车) */
  ret = Button_Thread_Create(byte_pool);
  if (ret != TX_SUCCESS) {
    return ret;
  }

  /* 创建 Jetson UART 通信线程 (协议解析 + 50Hz 遥测 + 看门狗) */
  ret = JetsonUart_Thread_Create(byte_pool);
  if (ret != TX_SUCCESS) {
    return ret;
  }
  /* USER CODE END App_ThreadX_Init */

  return ret;
}

/**
  * @brief  MX_ThreadX_Init
  * @param  None
  * @retval None
  */
void MX_ThreadX_Init(void)
{
  /* USER CODE BEGIN  Before_Kernel_Start */

  /* USER CODE END  Before_Kernel_Start */

  tx_kernel_enter();

  /* USER CODE BEGIN  Kernel_Start_Error */

  /* USER CODE END  Kernel_Start_Error */
}

/* USER CODE BEGIN 1 */

/* ========================================================================
 * 桥接 HAL_GetTick → ThreadX 时钟
 * ------------------------------------------------------------------------
 * 原因: tx_initialize_low_level.s 把 SysTick_Handler 接到 __tx_SysTickHandler,
 *       不再调用 HAL_IncTick(), 所以 stm32f4xx_hal.c 里的 uwTick 永远 = 0,
 *       HAL_GetTick() 始终返回 0. 这会导致:
 *       - jetson_uart 的 50Hz S 帧遥测永远不触发
 *       - 500ms 看门狗永远不触发
 *       - MOVE/ROT 超时永远不触发
 *       - 电机 PID 如果用 HAL_GetTick 计算 dt 全部错乱
 *
 * 修复: HAL_GetTick 在 HAL 库里是 __weak, 这里覆盖它. ThreadX 配置
 *       TX_TIMER_TICKS_PER_SECOND = 1000 (见 tx_user.h), 所以
 *       tx_time_get() 单位刚好是 ms, 完美对应 HAL_GetTick 的语义.
 * ======================================================================== */
uint32_t HAL_GetTick(void)
{
  return (uint32_t)tx_time_get();
}

/* USER CODE END 1 */
