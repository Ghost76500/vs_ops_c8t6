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
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_can.h"
#include "bsp_encoder.h"
#include "cycle_task.h"
#include "bmi088.h"
#include "MahonyAHRS.h"
#include "CAN_receive.h"
#include "string.h"
#include <stdint.h>
#include <stdio.h>
#include "test_task.h"
#include "CAN_transmit.h"
#include "bsp_led.h"
#include "chassis_solution.h"
#include "ops_command.h"
#include "command.h"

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
EulerAngleRad_t  car_angle;

uint8_t send_data[128] = {0};

uint8_t readBuffer[50];
float rx_yaw_deg = 0.0f;
float rx_yaw_rad = 0.0f;
float rx_yaw_frequency_hz = 0.0f;

volatile static uint32_t error_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void yaw_receive_frequency_update(void)
{
  static uint32_t previous_tick = 0;
  static uint8_t has_previous_tick = 0;
  uint32_t current_tick = HAL_GetTick();

  if (has_previous_tick)
  {
    uint32_t elapsed_ms = current_tick - previous_tick;
    if (elapsed_ms > 0U)
    {
      rx_yaw_frequency_hz = 1000.0f / (float)elapsed_ms;
      previous_tick = current_tick;
    }
  }
  else
  {
    previous_tick = current_tick;
    has_previous_tick = 1U;
  }
}

void uart_send_data(UART_HandleTypeDef *huart)
{
  // 获取欧拉角
      //Mahony_GetEulerAngleRad(&car_angle);

      // yaw 角同时上报弧度和角度，便于上位机直接显示
      //float yaw_deg = rx_yaw_rad * 57.2957795f;

      // 串口输出姿态和底盘世界坐标数据
      int send_len = snprintf((char*)send_data, sizeof(send_data),
        "YawRad:%.3f,%.2f,%.3f,%.3f\r\n",
        rx_yaw_rad, 
        rx_yaw_deg,
        //car_angle.pitch, 
        //car_angle.roll,
        chassis_get_world_x(), 
        chassis_get_world_y());

      if (send_len > 0)
      {
        HAL_UART_Transmit_DMA(huart, send_data, (uint16_t)send_len);
      }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size){
	if (huart == &huart2){
		Command_Write(readBuffer, Size);
		HAL_UARTEx_ReceiveToIdle_DMA(&huart2, readBuffer, sizeof(readBuffer));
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
  MX_CAN_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  // 开启定时器中断
  HAL_TIM_Base_Start_IT(&htim4);
  // 初始化 CAN 总线
  can_filter_init();
  //HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET); //  LED
  bsp_encoder_init(); // 初始化编码器
  chassis_solution_init();

  // 在开启空闲中断前，先清除可能因为开机延时导致的 ORE(溢出) 错误
  // 1. 清除 ORE 标志位 (STM32F1系列是通过读取 SR 寄存器后读取 DR 寄存器来清除的，HAL库提供了宏定义)
  __HAL_UART_CLEAR_OREFLAG(&huart2); 
  // 2. 强行将串口状态恢复为 READY
  huart2.RxState = HAL_UART_STATE_READY;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, readBuffer, sizeof(readBuffer));
  uint8_t command[50];
  int commandLength = 0;
  
  // 1. 初始化 BMI088 (传入 SPI 句柄, 比如 &hspi1)
  //if (BMI088_Init(&hspi1) != 0) {
  //    // 初始化失败 (闪烁LED报警)
  //    while(1) {
  //        bsp_led_toggle(CORE_TWO);
  //        HAL_Delay(100);
  //    }
  //}
  chassis_solution_init();
  HAL_Delay(10);
  
	// 执行校准
	//BMI088_Calibrate();
  // 初始化 Mahony 算法
  //Mahony_Init();
  chassis_sync_reference();
  HAL_Delay(100);
  bsp_led_on(CORE_TWO); // 指示初始化完成
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    while ((commandLength = Command_GetCommand(command)) > 0) {
      if (commandLength == 11) {
        int16_t yaw_raw = (int16_t)(((uint16_t)command[7] << 8) | command[6]);
        rx_yaw_deg = (float)yaw_raw * 180.0f / 32768.0f;
        rx_yaw_rad = rx_yaw_deg * 0.0174532925f;
        yaw_receive_frequency_update();

        encoder_update_all();
        chassis_solution_update();
      }
    }

    if (raw_read_flag){
      raw_read_flag = 0; // 清除标志位
      uart_send_data(&huart1);
		}

    ops_command_process();
    ops_send_data_t(); // 20ms发送一次数据，yaw, distance_x, distance_y
    Key_Handle_Loop();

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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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

/**
 * @brief  HAL库串口错误回调函数
 * @note   当串口发生错误（最常见的就是溢出错误 ORE）时，HAL库会自动调用这个函数。
 * 我们在这里进行“抢救”，把被锁死的串口重新救活。
 * @param  huart: 发生错误的串口句柄指针
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    // 判断是不是我们用于接收指令的串口2
    if (huart == &huart2)
    {
        // 1. 清除溢出错误标志位 (ORE)
        // 底层逻辑：如果不清除这个标志位，硬件会一直报警，再也无法触发正常的接收中断
        __HAL_UART_CLEAR_OREFLAG(huart);

        // 2. 强行解除 HAL 库的状态锁
        // 底层逻辑：HAL库内部在报错后，会把 RxState 设为错误状态，必须手动改回 READY
        huart->RxState = HAL_UART_STATE_READY;

        // 3. 重新开启串口空闲中断接收
        // 底层逻辑：让串口重新回到工作岗位，继续监听下一波数据
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, readBuffer, sizeof(readBuffer));
        
    }
}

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
