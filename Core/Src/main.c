/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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

#include "app_gimbal.h"
#include "app_IMU.h"
#include "app_motor.h"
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

// static bool imu_ready = false;     /* BMI088 是否初始化成功 */
// static bool heater_running = 0;
// static uint32_t last_read_ms = 0U; /* 上次读取时间，单位 ms */
// static volatile Enum_BMI088_Status imu_read_status = BMI088_NOT_INITIALIZED;
// float a1 = 0.0f;
// float a2 = 0.0f;
// float a3 = 0.0f;
// float a4 = 0.0f;
// float a5 = 0.0f;
// float a6 = 0.0f;
// float a7 = 0.0f;

float ch1 = 0.0f;
float ch2 = 0.0f;
float ch3 = 0.0f;
float ch4 = 0.0f;
uint16_t ch5 = 0.0f;
uint16_t ch6 = 0.0f;
uint16_t ch7 = 0.0f;
uint16_t ch8 = 0.0f;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(&Friction_Wheel_Motor_Left);
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(&Friction_Wheel_Motor_Right);
    DJI_M2006_TIM_Alive_PeriodElapsedCallback(&Feeding_Disc_Motor);

    DJI_M3508_TIM_PID_PeriodElapsedCallback(&Friction_Wheel_Motor_Left);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&Friction_Wheel_Motor_Right);
    DJI_M2006_TIM_PID_PeriodElapsedCallback(&Feeding_Disc_Motor);

    FDCAN_TIM_PeriodElapsedCallback();

    RobStride_RS05_TIM_Alive_PeriodElapsedCallback(&hfdcan2, &Gimbal_Yaw_Motor);
    RobStride_RS05_TIM_Alive_PeriodElapsedCallback(&hfdcan2, &Gimbal_Pitch_Motor);

    RobStride_RS05_TIM_PID_PeriodElapsedCallback(&hfdcan2, &Gimbal_Yaw_Motor);
    RobStride_RS05_TIM_PID_PeriodElapsedCallback(&hfdcan2, &Gimbal_Pitch_Motor);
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
  /* USER CODE BEGIN 2 */

  CRSF_Init(&huart2);

  App_Gimbal_Motor_Init();
  HAL_TIM_Base_Start_IT(&htim6);

  // imu_ready = App_IMU_Init(80.0f, 20.0f, 0.0f, 40.0f);  /* 目标温度 40 ℃，内部已初始化 BMI088 */
  // heater_running = imu_ready;
  // last_read_ms = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    CRSF_Process();

    if (CRSF_IsFailsafe())
    {
      /* 失控处理 */
    } else {
      ch1 = (float)CRSF_GetUs(0);
      ch2 = (float)CRSF_GetUs(1);
      ch3 = (float)CRSF_GetUs(2);
      ch4 = (float)CRSF_GetUs(3);
      ch5 = CRSF_GetUs(4);
      ch6 = CRSF_GetUs(5);
      ch7 = CRSF_GetUs(6);
      ch8 = CRSF_GetUs(7);
    }

    App_Gimbal_Motor_Run(0.0f, 0.0f,
                         14.0f, 10.0f,
                         0.0f, 2.0f);

    // /* 维护恒温,温控故障时停止加热,但仍可继续读取传感器 */
    // if (heater_running && !App_IMU_Update())
    // {
    //     App_IMU_Stop();
    //     heater_running = false;
    // }
    //
    // /* 每 10 ms 读取一次全部七个值 */
    // uint32_t now_ms = HAL_GetTick();
    //
    // if (imu_ready && (uint32_t)(now_ms - last_read_ms) >= 10U)
    // {
    //     last_read_ms = now_ms;
    //     imu_read_status = BMI088_Read(&Gimbal_BMI088_Data);
    // }
    //
    // if (imu_read_status == BMI088_OK)
    // {
    //     BMI088_Read_Timed(&Gimbal_BMI088_Data, 10U);
    //     a1 = Gimbal_BMI088_Data.gyro_x_rad_s;
    //     a2 = Gimbal_BMI088_Data.gyro_y_rad_s;
    //     a3 = Gimbal_BMI088_Data.gyro_z_rad_s;
    //     a4 = Gimbal_BMI088_Data.accel_x_m_s2;
    //     a5 = Gimbal_BMI088_Data.accel_y_m_s2;
    //     a6 = Gimbal_BMI088_Data.accel_z_m_s2;
    //     a7 = Gimbal_BMI088_Data.temperature_c;
    // }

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
