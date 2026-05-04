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
/*
 * 串口接收使用的临时字节缓冲区：每次只接收 1 个字节，便于在中断里快速处理。
 * g_rx_frame 用来拼出完整协议帧，g_rx_index 记录当前已经收到的字节数量。
 * g_rx_expected_len 记录当前帧应该达到的总长度，便于判断何时完成一帧。
 */
static uint8_t g_uart_rx_byte;
static uint8_t g_rx_frame[8];
static uint8_t g_rx_index;
static uint8_t g_rx_expected_len;

/*
 * 下面这些变量是“中断/主循环旗语”通信的核心：
 * 1. 中断回调里只负责解析并写入这些变量，不直接做耗时外设控制。
 * 2. 主循环检测到 flag_update 后，再统一完成 LED/PWM 的真正更新。
 * 这样做可以保证中断足够短，避免占用过多 CPU 时间。
 */
volatile uint8_t v_pending_cmd;
volatile uint8_t v_led_request;
volatile uint8_t v_led_enabled;
volatile float v_target_brightness;
volatile uint8_t flag_update;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/*
 * 这些函数按职责拆分：
 * - StartUartReceiveIT：重新挂起下一字节接收。
 * - ResetRxParser：清空串口协议解析状态。
 * - ParseRxByte：逐字节喂给协议状态机。
 * - HandleCompleteFrame：校验并处理完整帧。
 * - CalcChecksum：计算协议要求的累加和校验。
 * - ClampPwmValue：把亮度映射到 0~1000，并做限幅保护。
 * - ApplyLedPwmOutput：把当前状态真正写入 TIM1 比较寄存器。
 * - SendPa4Feedback：按照协议发送 PA4 状态上报帧。
 */
static void StartUartReceiveIT(void);
static void ResetRxParser(void);
static void ParseRxByte(uint8_t byte);
static void HandleCompleteFrame(const uint8_t *frame, uint8_t length);
static uint8_t CalcChecksum(const uint8_t *frame, uint8_t length);
static uint16_t ClampPwmValue(float value);
static void ApplyLedPwmOutput(void);
static void SendPa4Feedback(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

typedef union
{
  /*
   * 联合体用于 4 字节与 float 之间的内存级映射。
   * 这里明确采用字节数组逐字节填充，避免使用指针强转。
   */
  float value;
  uint8_t bytes[4];
} FloatBytesUnion;

static void StartUartReceiveIT(void)
{
  /*
   * 重新开启下一次 1 字节中断接收。
   * 这种方式可以让串口持续不断地接收数据，同时每次中断只处理最小工作量。
   */
  (void)HAL_UART_Receive_IT(&huart2, &g_uart_rx_byte, 1);
}

static void ResetRxParser(void)
{
  /*
   * 解析器复位：重新回到“等待帧头”的初始状态。
   * 一旦发生帧头错误、长度错误或帧过长，就调用该函数丢弃当前缓存。
   */
  g_rx_index = 0U;
  g_rx_expected_len = 0U;
}

static uint8_t CalcChecksum(const uint8_t *frame, uint8_t length)
{
  /*
   * 协议规定：最后 1 字节是校验和，计算时只累加前面的所有字节。
   * 结果按 uint8_t 返回，本质上就是对 256 取模。
   */
  uint16_t sum = 0U;
  uint8_t i;

  if (length == 0U)
  {
    return 0U;
  }

  for (i = 0U; i < (uint8_t)(length - 1U); ++i)
  {
    sum += frame[i];
  }

  return (uint8_t)sum;
}

static uint16_t ClampPwmValue(float value)
{
  /*
  * 亮度范围约定为 0.0 ~ 1.0，映射到 0 ~ 1000。
   * 如果上位机发来非法值、过大值或 NaN，先压到安全范围，避免寄存器乱跳。
   */
  float scaled = value * 1000.0f;

  if (!(scaled > 0.0f))
  {
    return 0U;
  }

  if (scaled > 1000.0f)
  {
    return 1000U;
  }

  return (uint16_t)scaled;
}

static void ApplyLedPwmOutput(void)
{
  /*
  * 根据当前 LED 使能状态和目标亮度，决定最终要写入 TIM1 的比较值。
  * 由于 TIM1_CH1 已配置为低有效输出，所以：
  * - compare_value = 0  时，输出保持高电平，LED 熄灭；
  * - compare_value 越大，低电平占空比越高，LED 越亮。
   */
  uint16_t compare_value = 0U;

  if (v_led_enabled != 0U)
  {
    compare_value = ClampPwmValue(v_target_brightness);
  }

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, compare_value);
}

static void HandleCompleteFrame(const uint8_t *frame, uint8_t length)
{
  /*
   * 这里处理一整帧协议数据：
   * 1. 先检查长度。
   * 2. 再检查帧头。
   * 3. 然后检查校验和。
   * 4. 最后按功能码分别处理 LED 控制和亮度控制。
   */
  uint8_t command;

  if (length < 4U)
  {
    return;
  }

  if (frame[0] != 0x54U || frame[1] != 0xA5U)
  {
    return;
  }

  if (CalcChecksum(frame, length) != frame[length - 1U])
  {
    return;
  }

  command = frame[2];

  if (command == 0x01U)
  {
    /*
     * LED 控制指令：状态值 0=关，1=开，2=反转当前状态。
     * 中断里只记录请求，不直接改硬件输出。
     */
    uint8_t led_request = frame[3];

    if (led_request > 2U)
    {
      return;
    }

    v_led_request = led_request;
    v_pending_cmd = command;
    flag_update = 1U;
  }
  else if (command == 0x02U)
  {
    /*
     * 亮度控制指令：4 个字节按小端序组成 float。
     * 联合体的 bytes[] 逐字节赋值后，再读取 value 即可得到浮点数。
     */
    FloatBytesUnion brightness;

    brightness.bytes[0] = frame[3];
    brightness.bytes[1] = frame[4];
    brightness.bytes[2] = frame[5];
    brightness.bytes[3] = frame[6];

    v_target_brightness = brightness.value;
    v_pending_cmd = command;
    flag_update = 1U;
  }
}

static void ParseRxByte(uint8_t byte)
{
  /*
   * 这是一个非常轻量的“逐字节状态机”：
   * - 先找 0x54。
   * - 再找 0xA5。
   * - 然后根据功能码决定整帧长度。
   * - 收满后交给 HandleCompleteFrame 统一处理。
   */
  if (g_rx_index == 0U)
  {
    if (byte == 0x54U)
    {
      g_rx_frame[g_rx_index++] = byte;
    }

    return;
  }

  if (g_rx_index == 1U)
  {
    /* 第二个字节必须是 0xA5，否则说明帧头不完整或错位，直接丢弃。 */
    if (byte != 0xA5U)
    {
      ResetRxParser();

      if (byte == 0x54U)
      {
        g_rx_frame[g_rx_index++] = byte;
      }

      return;
    }

    g_rx_frame[g_rx_index++] = byte;
    return;
  }

  g_rx_frame[g_rx_index++] = byte;

  if (g_rx_index == 3U)
  {
    /* 第 3 个字节是功能码，根据功能码锁定后续帧长度。 */
    if (g_rx_frame[2] == 0x01U)
    {
      g_rx_expected_len = 5U;
    }
    else if (g_rx_frame[2] == 0x02U)
    {
      g_rx_expected_len = 8U;
    }
    else
    {
      ResetRxParser();
      return;
    }
  }

  if (g_rx_expected_len != 0U && g_rx_index == g_rx_expected_len)
  {
    HandleCompleteFrame(g_rx_frame, g_rx_expected_len);
    ResetRxParser();
    return;
  }

  if (g_rx_expected_len != 0U && g_rx_index > g_rx_expected_len)
  {
    ResetRxParser();
  }
}

static void SendPa4Feedback(void)
{
  /*
   * 上行反馈帧固定 4 字节：
   *   0x54 | 0xA5 | PA4状态 | 校验和
   * 这里直接读取 PA4 输入电平，并按协议打包发送。
   */
  uint8_t frame[4];
  uint8_t sum;

  frame[0] = 0x54U;
  frame[1] = 0xA5U;
  frame[2] = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET) ? 1U : 0U;
  sum = (uint8_t)(frame[0] + frame[1] + frame[2]);
  frame[3] = sum;

  (void)HAL_UART_Transmit(&huart2, frame, sizeof(frame), 10U);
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
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  /*
   * 初始化阶段需要做的事情：
   * 1. 启动 TIM1 PWM 输出。
   * 2. 清空协议解析状态。
   * 3. 初始化控制变量。
   * 4. 打开 UART 1 字节中断接收。
   */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  ResetRxParser();
  v_pending_cmd = 0U;
  v_led_request = 0U;
  v_led_enabled = 0U;
  v_target_brightness = 0.0f;
  flag_update = 0U;
  ApplyLedPwmOutput();
  StartUartReceiveIT();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  /*
   * 50Hz 调度基准时间点。
   * 约定：每 20ms 发送一次 PA4 状态反馈，完全不使用 HAL_Delay()。
   */
  uint32_t last_tick = HAL_GetTick();
  while (1)
  {
    if (flag_update != 0U)
    {
      /*
       * 主循环在这里“消费”中断阶段留下的标志位。
       * 先关中断再复制变量，是为了避免正在修改时读取到半更新数据。
       */
      uint8_t pending_cmd;
      uint8_t led_request;
      float target_brightness;

      __disable_irq();
      pending_cmd = v_pending_cmd;
      led_request = v_led_request;
      target_brightness = v_target_brightness;
      flag_update = 0U;
      __enable_irq();

      if (pending_cmd == 0x01U)
      {
        /*
         * LED 开关逻辑：
         * - 0 表示关灯；
         * - 1 表示开灯；
         * - 2 表示翻转当前状态。
         * 这里改变的是“使能状态”，真正的 PWM 输出由 ApplyLedPwmOutput 统一落到 TIM1。
         */
        if (led_request == 0U)
        {
          v_led_enabled = 0U;
        }
        else if (led_request == 1U)
        {
          v_led_enabled = 1U;
        }
        else
        {
          v_led_enabled ^= 1U;
        }

        ApplyLedPwmOutput();
      }
      else if (pending_cmd == 0x02U)
      {
        /*
         * 亮度请求：此时 target_brightness 已经在中断阶段解析完成。
         * 主循环只负责把结果写入 TIM1，不在中断里直接操作外设。
         */
        v_target_brightness = target_brightness;
        ApplyLedPwmOutput();
      }
    }

    if ((HAL_GetTick() - last_tick) >= 20U)
    {
      /*
       * 利用系统节拍做非阻塞式周期调度。
       * 20ms 对应 50Hz，满足上位机和下位机的通信频率要求。
       */
      last_tick += 20U;
      SendPa4Feedback();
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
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

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    /*
     * 串口中断回调里只做两件事：
     * 1. 立刻重新挂起下一字节接收。
     * 2. 把刚收到的 1 个字节送入状态机。
     * 这样中断非常短，不会阻塞系统其他任务。
     */
    uint8_t received_byte = g_uart_rx_byte;

    StartUartReceiveIT();
    ParseRxByte(received_byte);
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
