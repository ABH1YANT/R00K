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
#include "adc.h"
#include "crc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "imu.h"
#include "mpu6050.h"
#include "state.h"
#include "faults.h"
#include "pid.h"
#include <stdio.h>
#include "core_cm4.h"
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
volatile uint8_t CONTROL_LOOP_READY = 0; // Set by 400Hz Timer (TIM6)
volatile uint8_t IMU_DATA_READY = 0;    // Set by I2C DMA Callback

// External buffers defined in peripheral C files
extern uint16_t adc_buffer[32];      
extern uint8_t imu_rx_buffer[14];    

// Global Telemetry and State
FlightState_t CurrentState = STATE_IDLE;
CommandStruct current_cmd = {1000, 0, 0, 0, 0, 0, 0};
EulerAngles current_attitude = {0.0f, 0.0f, 0.0f};
PID_Output pid_out = {0.0f, 0.0f, 0.0f};
uint16_t motor_pwm[4] = {1000, 1000, 1000, 1000};

uint32_t last_valid_packet_time = 0; 
uint16_t vbat_mv = 12000;            
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

int __io_putchar(int ch)
{
    ITM_SendChar(ch);
    return ch;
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
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM6_Init();
  MX_CRC_Init();
  /* USER CODE BEGIN 2 */
  // 1. Start PWM for Motors
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

  // 2. Hardware Wakeup & DMA Initialization
  Wakeup_MPU6050();
  ADC1_DMA_Init(adc_buffer);
  
  // 3. Trigger the very first IMU read
  I2C1_Start_DMA_Read(imu_rx_buffer);

  // 4. Start the 400Hz Heartbeat Timer
  HAL_TIM_Base_Start_IT(&htim6);

  printf("==== STM32 Boot Complete ====\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while(1)
  {
    // --- 400 Hz Heartbeat (Gated by TIM6) ---
    if (CONTROL_LOOP_READY) {
        CONTROL_LOOP_READY = 0;

        // A. SYSTEM HEALTH (Always run at 400Hz)
        vbat_mv = Get_Filtered_VBAT();
        Check_Battery_Faults(vbat_mv);
        
        // Update state machine (handles Link loss and Battery failsafes)
        Update_State_Machine(&current_cmd, vbat_mv, HAL_GetTick());

        // B. IMU-DEPENDENT PROCESSING (Gated by DMA Completion)
        if (IMU_DATA_READY) {
            IMU_DATA_READY = 0;
            
            float ax, ay, az, gx, gy, gz;
            // Decode raw DMA buffer into physical units
            MPU6050_Get_Physics(&ax, &ay, &az, &gx, &gy, &gz);

            // Update attitude estimate (AHRS)
            Update_AHRS(ax, ay, az, gx, gy, gz, &current_attitude);

            // Only update PID and Motor Mixing if we have fresh sensor data
            if (CurrentState == STATE_ARMED || CurrentState == STATE_DESCENT) {
                Compute_PID(&current_attitude, gx, gy, gz, &current_cmd, &pid_out);
                Mix_Motors(&current_cmd, &pid_out, motor_pwm);
            }

            // Trigger the next asynchronous DMA read
            I2C1_Start_DMA_Read(imu_rx_buffer);
        }

        // C. SAFETY & OUTPUT (Always run at 400Hz)
        // Check kinematic limits using the most recent attitude available
        Check_Kinematic_Kill(current_attitude.pitch, current_attitude.roll);

        // Apply motor outputs or force safety idle
        if (CurrentState == STATE_ARMED || CurrentState == STATE_DESCENT) {
            Set_Motor_PWM(motor_pwm);
        } else {
            uint16_t off_pwm[4] = {1000, 1000, 1000, 1000};
            Set_Motor_PWM(off_pwm);
        }
    }
    /* USER CODE END WHILE */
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
  * @brief  I2C Memory Rx complete callback.
  * @param  hi2c: I2C handle
  */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1) {
        IMU_DATA_READY = 1;
    }
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
