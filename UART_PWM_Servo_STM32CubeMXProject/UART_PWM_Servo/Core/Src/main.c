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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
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
#define RX_BUF_SIZE 32
uint8_t rx_buf[RX_BUF_SIZE];    // 接收整行数据缓冲区

#define PWM_OFF_DELAY_MS 10000U         // 收到 OK 后 10 秒关闭 PWM（软件定时，不需精准）
volatile uint8_t  pwm_timer_active = 0; // 软件定时器是否在计时
volatile uint32_t pwm_timer_start = 0;  // 计时起点(HAL_GetTick)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  // 启动 TIM3 两个通道的 PWM 输出（否则舵机无脉冲信号）
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

  // 启动空闲中断接收：收到一整行(以空闲间隔为界)后触发 RxEventCallback
  __HAL_UART_CLEAR_OREFLAG(&huart1);   // 清除初始残留的溢出标志
  HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // 软件定时器：收到 OK 起 10 秒后把 PWM 设为 0
    if(pwm_timer_active && (HAL_GetTick() - pwm_timer_start) >= PWM_OFF_DELAY_MS)
    {
        pwm_timer_active = 0;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    }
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
// 空闲中断接收完成回调：收到一整行数据(以空闲间隔或收满缓冲区为界)后触发
// Size 为本次实际接收到的字节数
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart->Instance == USART1)
    {
        if(Size > 1 && Size < RX_BUF_SIZE && (rx_buf[0] == 'P' || rx_buf[0] == 'p') && rx_buf[1] == '#')
        {
            int ch_num = 0;
            int us_val = 0;

            rx_buf[Size] = '\0';  // 加字符串结束符供 sscanf 使用（Size<RX_BUF_SIZE 保证不越界）

            // 从 "P#1-1500" 中提取 ch_num=1, us_val=1500
            if(sscanf((char*)rx_buf, "P#%d-%d", &ch_num, &us_val) == 2)
            {
                uint32_t compare_val = us_val;  // 1us 对应 1 个计数值(1:1 映射)

                // 舵机安全脉宽范围限幅 (500us ~ 2500us)
                if(compare_val >= 500 && compare_val <= 2500)
                {
                    if(ch_num == 1)
                    {
                        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, compare_val);
                    }
                    else if(ch_num == 2)
                    {
                        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, compare_val);
                    }

                    // 指令解析并执行成功后回复 OK（用中断发送，避免在中断里阻塞等 SysTick）
                    static const char ok_msg[] = "OK\r\n";
                    HAL_UART_Transmit_IT(&huart1, (uint8_t*)ok_msg, sizeof(ok_msg) - 1);

                    // 启动软件定时器：10 秒后由主循环将 PWM 关闭
                    pwm_timer_start = HAL_GetTick();
                    pwm_timer_active = 1;
                }
                else
                {
                    // 脉宽超出安全范围(500~2500us)，回复 ERROR
                    static const char err_msg[] = "ERROR\r\n";
                    HAL_UART_Transmit_IT(&huart1, (uint8_t*)err_msg, sizeof(err_msg) - 1);
                }
            }
        }

        // 重新开启空闲中断接收，等待下一条指令
        HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE);
    }
}

// 接收出错(溢出/帧/噪声)时 HAL 会停止接收，此处清错并重启，避免永久失效
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART1)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE);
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
