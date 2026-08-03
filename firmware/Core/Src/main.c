/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body for Rook Flight Controller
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
#include "test_ahrs.h"
#include "packet_handler.h"
#include <stdio.h>
#include "core_cm4.h"
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TEST_MODE 1  // 0: Normal Flight (RS-485), 1: AHRS Diagnostic Mode (USB)
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
volatile uint8_t CONTROL_LOOP_READY = 0; 
volatile uint8_t IMU_DATA_READY = 0;    
static uint8_t tlm_counter = 0; 

// External buffers defined in peripheral C files
extern uint16_t adc_buffer[32];      
extern uint8_t imu_rx_buffer[14];    
extern uint8_t tx_buffer[64]; 

// Global Telemetry and State
FlightState_t CurrentState = STATE_IDLE;
CommandStruct current_cmd = {1000, 0, 0, 0, 0, 0, 0};
EulerAngles current_attitude = {0.0f, 0.0f, 0.0f};
PID_Output pid_out = {0.0f, 0.0f, 0.0f};
uint16_t motor_pwm[4] = {1000, 1000, 1000, 1000};

uint32_t last_valid_packet_time = 0; 
uint16_t vbat_mv = 12000;            

// Static safety constants
static uint16_t OFF_PWM[4] = {1000, 1000, 1000, 1000};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN 0 */
int __io_putchar(int ch) {
    ITM_SendChar(ch);
    return ch;
}
/* USER CODE END 0 */

int main(void)
{
  /* MCU Configuration */
  HAL_Init();
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM6_Init();
  MX_CRC_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  // 1. Start Motor PWM
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

  // 2. Start DMA Services
  ADC1_DMA_Init(adc_buffer);
  USART1_DMA_Start(); // RS-485
  USART2_DMA_Start(); // USB

  // 3. Sensor Handshake
  Wakeup_MPU6050();
  I2C1_Start_DMA_Read(imu_rx_buffer);

  // 4. Calibrate (Drone must be still)
  HAL_Delay(500);
  MPU6050_Calibrate();

  #if TEST_MODE
    Test_AHRS_Init();
    printf("==== BOOT: AHRS TEST MODE (USB) ====\r\n");
  #else
    printf("==== BOOT: FLIGHT MODE (RS-485) ====\r\n");
  #endif

  // 5. Start 400Hz Heartbeat
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  while (1)
  {
    if (CONTROL_LOOP_READY) {
        CONTROL_LOOP_READY = 0;

        #if TEST_MODE
            // --- PATH A: DIAGNOSTIC MODE ---
            vbat_mv = Get_Filtered_VBAT();

            if (IMU_DATA_READY) {
                IMU_DATA_READY = 0;
                Test_AHRS_Run();
                I2C1_Start_DMA_Read(imu_rx_buffer);
            }

            Set_Motor_PWM(OFF_PWM);

            if (++tlm_counter >= 20) {
                tlm_counter = 0;
                const AHRS_Diag_Data* diag = Get_AHRS_Diag_Data();
                Build_AHRS_Diagnostic_Packet(tx_buffer, current_cmd.sequence_number, diag);
                Send_Telemetry_Buffer_USB(DIAG_PKT_SIZE);
            }

        #else
            // --- PATH B: FLIGHT MODE ---
            Get_Latest_Command(&current_cmd);
            vbat_mv = Get_Filtered_VBAT();
            Check_Battery_Faults(vbat_mv);
            Update_State_Machine(&current_cmd, vbat_mv, HAL_GetTick());

            if (IMU_DATA_READY) {
                IMU_DATA_READY = 0;
                float ax, ay, az, gx, gy, gz;
                MPU6050_Get_Physics(&ax, &ay, &az, &gx, &gy, &gz);
                Update_AHRS(ax, ay, az, gx, gy, gz, &current_attitude);

                if (CurrentState == STATE_ARMED || CurrentState == STATE_DESCENT) {
                    Compute_PID(&current_attitude, gx, gy, gz, &current_cmd, &pid_out);
                    Mix_Motors(&current_cmd, &pid_out, motor_pwm);
                }
                I2C1_Start_DMA_Read(imu_rx_buffer);
            }

            Check_Kinematic_Kill(current_attitude.pitch, current_attitude.roll);

            if (CurrentState == STATE_ARMED || CurrentState == STATE_DESCENT) {
                Set_Motor_PWM(motor_pwm);
            } else {
                Set_Motor_PWM(OFF_PWM);
            }

            if (++tlm_counter >= 20) {
                tlm_counter = 0;
                uint8_t flags = Has_Active_Faults();
                Build_Telemetry_Packet(tx_buffer, current_cmd.sequence_number,
                                       CurrentState, vbat_mv, flags);
                Send_Telemetry_Buffer(TLM_PKT_SIZE);
            }
        #endif
    }
  }
}

/**
  * @brief System Clock Configuration (180MHz)
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);

  HAL_PWREx_EnableOverDrive();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
}

/* USER CODE BEGIN 4 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance == I2C1) {
        IMU_DATA_READY = 1;
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  // 400Hz Heartbeat
  if (htim->Instance == TIM6)
  {
    CONTROL_LOOP_READY = 1;
  }
  // HAL Tick (Required for HAL_Delay)
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
