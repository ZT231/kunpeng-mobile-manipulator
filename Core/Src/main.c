/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F407 底盘 + 机械臂（2×TB6612 + 4×JGB37-520 麦轮 / 六轴总线舵机）
  *                   两路 UART 指令协议（USART1 PC / USART2 蓝牙）+ USART3 总线舵机（PB10/PB11）
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "uart_protocol.h"
#include "bt.h"
#include "arm_robot.h"
#include <stdio.h>
#include <string.h>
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
/* 注：原主循环的运动/打印任务及共用状态变量已迁移到 freertos.c 的各任务中。
 * 这里保留初始化相关量（如果需要）。 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();          /* PB10=TX / PB11=RX：机械臂总线舵机专用（由 ARM_Init 绑定） */
  /* USER CODE BEGIN 2 */
  /* UART 指令协议：只注册两路控制源（USART1=PC/OrangePi，USART2=蓝牙）。
   * USART3 是总线舵机专用，不再进协议栈。 */
  UartProto_Init(&huart1);
  BT_Init(&huart2);

  /* 机械臂控制层：绑定 huart3、装载六轴零位（不在此处动舵机，动作由 ArmTask 执行）。
   * ⚠ 这里在 osKernelInitialize() **之前**，ARM_Init 内部只能做「不依赖 RTOS 内核」的事：
   *    信号量/互斥量的创建留在 MX_FREERTOS_Init（调度器初始化后）里做。 */
  ARM_Init();

  /* 臂阻塞期间的帧泵：接上 uart_protocol.c 的 UartProto_PumpDuringArm。
   * 只注册函数指针，不建内核对象，放在调度器启动前是安全的。
   * 没有它：臂动作（长行程可达数秒）期间到达的 $ARM,STOP 与底盘 $CAR,VEL 心跳
   * 只能堆在接收队列里等本次回帧后才处理 —— 急停等于没有、底盘看门狗会刹停。 */
  ARM_SetPumpHook(UartProto_PumpDuringArm);

  /* 上电 banner（纯文本，不带 '$'，上位机会当噪声丢掉，只给串口助手看）。
   * 写清 v2 的三件事：帧怎么写、回帧长什么样、命令在哪查 —— 免得别人接手时靠猜。 */
  printf("Chassis ready. (2xTB6612 + 4xJGB37-520 + 80mm mecanum)\r\n");
  printf("Frame: $CMD*ck  or  $CMD + CRLF (no-CK mode, CK optional)\r\n");
  printf("Reply: $OK[,data]    $ERR,<code>,<your cmd>    $EVT,...(report, never a reply)\r\n");
  printf("Cmd:  PING/LOG/PROTO:NC|VER/CAR:VEL|STOP|ODOM|RESET|RAW|WHEEL|ENC|GAIN|CLRFAULT\r\n");
  printf("Arm:  $ARM,POS|J|JD|HOME|STOP|RESUME|READ|TEMP|VIN|RAW|CLRFAULT  (bus servo on USART3)\r\n");

  /* 注：此后交由 FreeRTOS 调度器接管。
   * 底盘任务 / 协议任务 / 打印任务 见 freertos.c。 */
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 控制已移交 FreeRTOS 调度器（osKernelStart 后永不返回），
     * 主循环仅作空转占位。具体任务见 freertos.c：
     *   - StartProtocolTask   串口协议响应
     *   - StartPrintTask   周期状态打印
     *   - StartChassisTask   底盘 20ms 控制 */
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
//printf输出重定向
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(
        &huart1,
        (uint8_t *)&ch,
        1,
        HAL_MAX_DELAY
    );
    return ch;
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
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
