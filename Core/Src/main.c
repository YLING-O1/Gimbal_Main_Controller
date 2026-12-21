/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file main.c
  * @brief 主控固件入口、外设初始化和前台任务调度。
  * @author YLING
  * @date 2026/12/14
  *
  * 初始化各外设后启动串口接收，在主循环中轮询并解析接收数据。
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "main.h"
#include "dma.h"
#include "fdcan.h"
#include "hrtim.h"
#include "iwdg.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "app_data_exchange.h"
#include "app_gimbal.h"
#include "app_IMU.h"
#include "app_launch_system.h"
#include "app_motor.h"
#include "app_remote_control.h"
#include "drv_wdg.h"
#include "dvc_CRSF.h"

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
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)          /* 1 ms：发射算法 + 高频 PID 闭环 CAN 指令下发 */
  {
    /* 先由发射系统更新热量、卡弹和拨弹盘目标，再算三个发射电机 PID 并发送 0x1FF */
    App_Launch_System_Callback();

    DJI_M3508_TIM_PID_PeriodElapsedCallback(&Friction_Wheel_Motor_Left);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&Friction_Wheel_Motor_Right);
    DJI_M2006_TIM_PID_PeriodElapsedCallback(&Feeding_Disc_Motor);

    FDCAN_TIM_PeriodElapsedCallback();

    static uint8_t prev_gimbal_enabled = 0U;

    if ((SA_State == Robot_Disable) || CRSF_IsFailsafe())
    {
      prev_gimbal_enabled = 0U;
      Gimbal_Yaw_Motor.recover_tick_ms   = 0U;
      Gimbal_Pitch_Motor.recover_tick_ms = 0U;
      PID_Reset(&Gimbal_Yaw_Motor.PID_Omega);
      PID_Reset(&Gimbal_Pitch_Motor.PID_Angle);
      PID_Reset(&Gimbal_Pitch_Motor.PID_Omega);
      App_Gimbal_Cancel_Homing();
      App_Gimbal_Reset_Stabilization_Target();
      RobStride_RS05_Output(&hfdcan2, &Gimbal_Yaw_Motor, 0.0f);
      RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, 0.0f);
    }
    else
    {
      uint8_t yaw_ready   = RobStride_RS05_TIM_Ensure_Ready(&hfdcan2, &Gimbal_Yaw_Motor);
      uint8_t pitch_ready = RobStride_RS05_TIM_Ensure_Ready(&hfdcan2, &Gimbal_Pitch_Motor);

      /* SA 从关拨到开时触发一次双轴归位（Yaw 朝向正前方，Pitch 水平） */
      if (prev_gimbal_enabled == 0U)
      {
        prev_gimbal_enabled = 1U;
        App_Gimbal_Start_Homing();
      }

      if (App_Gimbal_Is_Homing())
      {
        if (yaw_ready && pitch_ready)
        {
          App_Gimbal_Homing(0.001f);
        }
        else
        {
          if (yaw_ready)   RobStride_RS05_Output(&hfdcan2, &Gimbal_Yaw_Motor, 0.0f);
          if (pitch_ready) RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, 0.0f);
        }
      }
      else if (SD_State == GIMBAL_STABILIZATION)
      {
        if (yaw_ready)
        {
          App_Gimbal_Stabilization(&rc_input, 0.001f);
        }
        else
        {
          if (pitch_ready) RobStride_RS05_Output(&hfdcan2, &Gimbal_Pitch_Motor, 0.0f);
          App_Gimbal_Reset_Stabilization_Target();
        }
      }
      else if (SD_State == GIMBAL_MANUAL)
      {
        if (yaw_ready)
        {
          RobStride_RS05_TIM_PID_PeriodElapsedCallback(&hfdcan2, &Gimbal_Yaw_Motor);
        }
        if (pitch_ready)
        {
          RobStride_RS05_TIM_PID_PeriodElapsedCallback(&hfdcan2, &Gimbal_Pitch_Motor);
        }
      }
    }
  }
  else if (htim->Instance == TIM3)     /* 100 ms：全部电机的在线/掉线检测 */
  {
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(&Friction_Wheel_Motor_Left);
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(&Friction_Wheel_Motor_Right);
    DJI_M2006_TIM_Alive_PeriodElapsedCallback(&Feeding_Disc_Motor);

    RobStride_RS05_TIM_Alive_PeriodElapsedCallback(&hfdcan2, &Gimbal_Yaw_Motor);
    RobStride_RS05_TIM_Alive_PeriodElapsedCallback(&hfdcan2, &Gimbal_Pitch_Motor);
  }
  else if (htim->Instance == TIM4)     /* 1 s */
  {
    // 每秒翻转一次运行指示灯
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  MX_HRTIM1_Init();
  MX_USB_Device_Init();
  MX_TIM6_Init();
  MX_IWDG_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  crsf_init_status = CRSF_Init(&huart2);

  App_Gimbal_Motor_Init();
  App_Launch_System_Init();
  App_Gimbal_Init();
  App_Data_Exchange_Init();
  
  HAL_TIM_Base_Start_IT(&htim3);
  HAL_TIM_Base_Start_IT(&htim4);
  HAL_TIM_Base_Start_IT(&htim6);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    // App_Gimbal_Motor_Run(0.0f, 0.0f,
    //                      14.0f, 10.0f,
    //                      0.0f, 2.0f);

    // DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left, 455.0f);
    // DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right, -455.0f);
    // DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, 8.0f);
    // RobStride_RS05_Set_Target_Omega(&Gimbal_Yaw_Motor, 10.0f);
    // HAL_Delay(1000);
    //
    // DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Left, 420.0f);
    // DJI_M3508_Set_Target_Omega(&Friction_Wheel_Motor_Right, -420.0f);
    // DJI_M2006_Set_Target_Omega(&Feeding_Disc_Motor, 3.0f);
    // RobStride_RS05_Set_Target_Omega(&Gimbal_Yaw_Motor, 5.0f);
    // HAL_Delay(1000);

    static uint32_t last_yaw_mechpos_ms = 0U;
    uint32_t now_ms = HAL_GetTick();
    if ((now_ms - last_yaw_mechpos_ms) >= 5U)
    {
      uint32_t primask = __get_PRIMASK();
      __disable_irq();
      if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) >= 3U)
      {
        last_yaw_mechpos_ms = now_ms;
        Private_RobStride_RS05_Single_Parameter_Read(&hfdcan2, &Gimbal_Yaw_Motor, 0x7019U);
      }
      __set_PRIMASK(primask);
    }

    App_IMU_Data_Processing();
    App_Data_Exchange_Send_Gimbal();
    App_Remote_Control();
    IWDG_Independent_Feed();

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 18;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV6;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
