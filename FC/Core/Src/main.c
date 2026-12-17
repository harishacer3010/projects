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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "math.h"
#include "mpu6050.h"
#include "imu.h"
#include "complementry_filter.h"
#include "receiver.h"
#include "pid.h"
#include "mixer.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "tuning.h"
//#include "ppm.h"
uint32_t c1,t;
extern USBD_HandleTypeDef hUsbDeviceFS;
char buf[320];
volatile uint8_t imu_interrupt;
volatile uint32_t reads_done = 0;                    // completed DMA reads
uint32_t t_prev = 0, reads_prev = 0, hz_tick = 0;
uint32_t imu_hz = 0, int_hz = 0;
static uint32_t last_print = 0;
volatile uint8_t tick=1;
volatile uint8_t tx=0;
volatile uint32_t time;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin==GPIO_PIN_5)
	{
		imu_interrupt=1;
		t+=1;
	}
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance==USART1)
	{
	tx=0;
	}
}
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
//void print_json(void)
//{
//    if (HAL_GetTick() - last_print < 20) return;     // 50 Hz output
//    last_print = HAL_GetTick();
//
//
//    int len = snprintf(buf, sizeof(buf),
//        "{\"accel\":{\"roll\":%.2f,\"pitch\":%.2f},"
//        "\"gyro\":{\"roll\":%.2f,\"pitch\":%.2f},"
//        "\"fused\":{\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f},"
//        "\"hz\":{\"imu\":%lu,\"int\":%lu},"
//        "\"rc\":{\"ch\":[%u,%u,%u,%u,%u,%u,%u,%u],\"fs\":%u}}\r\n",
//        accel_roll, accel_pitch, roll_gyro, pitch_gyro, roll, pitch, yaw,
//        (unsigned long)imu_hz, (unsigned long)int_hz,
//        (unsigned)ch1, (unsigned)ch2, (unsigned)ch3, (unsigned)ch4,
//        (unsigned)ch5, (unsigned)ch6, (unsigned)ch7, (unsigned)ch8,
//        (unsigned)failsafe);
//
//    if (len > 0 && len < sizeof(buf))
//    {
//        tx = 1;
//
//        if (HAL_UART_Transmit_DMA(&huart1,
//                                  buf,
//                                  (uint16_t)len) != HAL_OK)
//        {
//            tx = 0;
//        }
//    }
//}
//void print_json(void)
//{
//    uint32_t now = HAL_GetTick();
//    if (now - last_print < 20) return;               // 50 Hz output
//    if (tx) return;                                   // previous DMA still running, retry next loop
//    last_print = now;
//
//    int len = snprintf(buf, sizeof(buf),
//        "{\"a\":[%.1f,%.1f],\"g\":[%.1f,%.1f],\"f\":[%.1f,%.1f,%.1f],"
//        "\"h\":[%lu,%lu],"
//        "\"rc\":[%u,%u,%u,%u,%u,%u,%u,%u],\"fs\":%u}\n",
//        accel_roll, accel_pitch,
//        roll_gyro, pitch_gyro,
//        roll, pitch, yaw,
//        (unsigned long)imu_hz, (unsigned long)int_hz,
//        (unsigned)ch1, (unsigned)ch2, (unsigned)ch3, (unsigned)ch4,
//        (unsigned)ch5, (unsigned)ch6, (unsigned)ch7, (unsigned)ch8,
//        (unsigned)failsafe);
//
//    if (len > 0 && (size_t)len < sizeof(buf))
//    {
//        tx = 1;
//        if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)buf, (uint16_t)len) != HAL_OK)
//        {
//            tx = 0;
//        }
//    }
//}
#define RC_EVERY 5                       // rc + hz block every 5th line (10 Hz)

static uint32_t next_print = 0;
static uint32_t sent_cnt = 0, sent_prev = 0, sent_hz = 0, sent_tick = 0;
static uint8_t  slow_div = 0;

void print_json(void)
{
    uint32_t now = HAL_GetTick();

    if ((int32_t)(now - next_print) < 0) return;     // not due yet
    if (tx) return;                                   // DMA busy: keep the slot, retry next loop

    next_print += 20;                                 // fixed 50 Hz grid, no drift
    if ((int32_t)(now - next_print) >= 0)             // stalled > 20 ms: resync
        next_print = now + 20;

    if (now - sent_tick >= 1000)                      // lines started in the last second
    {
        sent_tick = now;
        sent_hz   = sent_cnt - sent_prev;
        sent_prev = sent_cnt;
    }

    int len;
    if (++slow_div >= RC_EVERY)
    {
        slow_div = 0;
        len = snprintf(buf, sizeof(buf),
            "{\"a\":[%.1f,%.1f],\"g\":[%.1f,%.1f],\"f\":[%.1f,%.1f,%.1f],"
            "\"h\":[%lu,%lu,%lu],"
            "\"rc\":[%u,%u,%u,%u,%u,%u,%u,%u],\"fs\":%u}\n",
            accel_roll, accel_pitch,
            roll_gyro, pitch_gyro,
            roll, pitch, yaw,
            (unsigned long)imu_hz, (unsigned long)int_hz, (unsigned long)sent_hz,
            (unsigned)ch1, (unsigned)ch2, (unsigned)ch3, (unsigned)ch4,
            (unsigned)ch5, (unsigned)ch6, (unsigned)ch7, (unsigned)ch8,
            (unsigned)failsafe);
    }
    else
    {
        len = snprintf(buf, sizeof(buf),
            "{\"a\":[%.1f,%.1f],\"g\":[%.1f,%.1f],\"f\":[%.1f,%.1f,%.1f]}\n",
            accel_roll, accel_pitch,
            roll_gyro, pitch_gyro,
            roll, pitch, yaw);
    }

    if (len > 0 && (size_t)len < sizeof(buf))
    {
        tx = 1;
        if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)buf, (uint16_t)len) == HAL_OK)
            sent_cnt++;
        else
            tx = 0;
    }
}
volatile uint8_t print_flag = 0;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance==TIM4)
	{

		tick=1;
		time++;
	}
	if(time>=5)
	{
		time=0;
		print_flag=1;
	}
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void function()
{
	 if(mpu_dma_complete)
			  {
				  mpu_dma_complete=0;
				  process_data();
				 accel_angle();
				 gyro_angle();
				 reads_done++;

			compementry_filter();
			  }
	 if(imu_interrupt && !mpu_dma_busy)
		  {
			  imu_interrupt=0;
			  mpu6050_dma();
		  }
	 if (HAL_GetTick() - hz_tick >= 1000)             // once per second
	    {
	        hz_tick += 1000;
	        imu_hz = reads_done - reads_prev;  reads_prev = reads_done;
	        int_hz = t - t_prev;               t_prev = t;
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
  MX_TIM2_Init();
  MX_I2C1_Init();
  MX_USB_DEVICE_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT(&htim4);
  ppm_init();
  pwm_init();
  mpu6050_init();
  gyro_calibration();
  accel_calibration();
  pid_init();
  tuning_init();


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
	  if(tick)
	 		  {
	 		  	tick=0;

	 		  	function();
	 		  	channel();
	 		  	setpoint();
	 		  	arm_status();
	 		  	pid();
	 		  	motor_update();
	 		  	tuning_poll();
	 		    print_json();

	 		  }

    /* USER CODE BEGIN 3 */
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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

#ifdef  USE_FULL_ASSERT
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
