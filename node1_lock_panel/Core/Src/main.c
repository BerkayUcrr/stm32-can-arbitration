/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Node 1 - Door lock panel
  *
  *  - Shows lock state on red/green LEDs, toggled by the console button (PB10).
  *  - On CRASH_EVENT unlocks the doors and answers with UNLOCK_STATUS (0x015).
  *  - UNLOCK_STATUS has lower priority than Node 3's HAZARD_STATUS (0x010);
  *    when both are pending together this node loses arbitration and the
  *    MCP2515 sets MLOA. The on-board LED (PC13) then flashes three times.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mcp2515.h"
#include "can_protocol.h"
#include "dwt_timer.h"
#include "status_led.h"
#include "status_responder.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { DOORS_UNLOCKED = 0, DOORS_LOCKED = 1 } lock_state_t;

typedef struct {
    uint32_t crash_events;
    uint32_t arbitration_lost;
    uint32_t arbitration_won_or_alone;
    uint32_t tx_failures;
    uint32_t last_latency_us;
    mcp2515_errors_t can_errors;
} node1_stats_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BUTTON_PORT          GPIOB
#define BUTTON_PIN           GPIO_PIN_10
#define BUTTON_DEBOUNCE_MS   30U
#define CAN_CS_PORT          GPIOA
#define CAN_CS_PIN           GPIO_PIN_4
#define ERROR_POLL_MS        500U
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
static mcp2515_t     can = { &hspi1, CAN_CS_PORT, CAN_CS_PIN };
static responder_t   responder;
static status_led_t  board_led;
static lock_state_t  lock_state = DOORS_LOCKED;
volatile node1_stats_t g_node1;   /* watch in STM32CubeIDE Live Expressions */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
static void apply_lock_leds(lock_state_t s);
static void handle_can(void);
static void handle_button(void);
static void handle_responder(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void apply_lock_leds(lock_state_t s)
{
    HAL_GPIO_WritePin(GPIOB, LED_YESIL_Pin,   (s == DOORS_UNLOCKED) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, LED_KIRMIZI_Pin, (s == DOORS_LOCKED)   ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void handle_can(void)
{
    can_frame_t rx;
    uint8_t budget = 3;

    while (budget-- && mcp2515_receive(&can, &rx)) {
        if (rx.id != CAN_ID_CRASH_EVENT || rx.dlc < CRASH_EVENT_DLC || rx.data[0] != CRASH_EVENT_MAGIC)
            continue;

        g_node1.crash_events++;
        lock_state = DOORS_UNLOCKED;
        apply_lock_leds(lock_state);

        can_frame_t tx = { .id = CAN_ID_UNLOCK_STATUS, .dlc = STATUS_DLC };
        tx.data[0] = UNLOCK_STATUS_OPEN;
        tx.data[1] = rx.data[1];
        responder_start(&responder, &tx);
    }
}

static void handle_responder(void)
{
    responder_state_t now = responder_poll(&responder);
    if (now != RESPONDER_DONE && now != RESPONDER_FAILED) return;

    if (now == RESPONDER_DONE) {
        g_node1.last_latency_us = responder.latency_us;
        if (responder.lost_arbitration) {
            g_node1.arbitration_lost++;
            status_led_blink(&board_led, 3, 150, 150);
        } else {
            g_node1.arbitration_won_or_alone++;
        }
    } else {
        g_node1.tx_failures++;
        status_led_blink(&board_led, 10, 30, 30);
    }
    responder.state = RESPONDER_IDLE;
}

static void handle_button(void)
{
    static GPIO_PinState stable = GPIO_PIN_SET;
    static GPIO_PinState last_raw = GPIO_PIN_SET;
    static uint32_t changed_at = 0;

    GPIO_PinState raw = HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN);
    uint32_t now = HAL_GetTick();

    if (raw != last_raw) {
        last_raw = raw;
        changed_at = now;
    }
    if (raw != stable && (now - changed_at) >= BUTTON_DEBOUNCE_MS) {
        stable = raw;
        if (stable == GPIO_PIN_RESET) {
            lock_state = (lock_state == DOORS_LOCKED) ? DOORS_UNLOCKED : DOORS_LOCKED;
            apply_lock_leds(lock_state);
        }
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
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  dwt_init();
  status_led_init(&board_led, GPIOC, GPIO_PIN_13, true);
  responder_init(&responder, &can);

  HAL_Delay(100);

  static const uint16_t accept[] = { CAN_ID_CRASH_EVENT };
  bool can_ok = (mcp2515_init(&can) == MCP2515_OK) &&
                (mcp2515_set_std_filters(&can, accept, 1) == MCP2515_OK) &&
                (mcp2515_get_mode(&can) == MCP_MODE_NORMAL);

  HAL_GPIO_WritePin(GPIOB, LED_KIRMIZI_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, LED_YESIL_Pin, GPIO_PIN_RESET);
  HAL_Delay(1000);
  HAL_GPIO_WritePin(GPIOB, LED_KIRMIZI_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, LED_YESIL_Pin, GPIO_PIN_SET);
  HAL_Delay(1000);

  if (can_ok) {
      status_led_blink(&board_led, 3, 150, 150);
  } else {
      status_led_blink(&board_led, 0, 30, 30);
  }
  apply_lock_leds(lock_state);
  uint32_t last_error_poll = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      if (can_ok) {
          handle_can();
          handle_responder();
      }
      handle_button();
      status_led_update(&board_led);

      if (can_ok && (HAL_GetTick() - last_error_poll) >= ERROR_POLL_MS) {
          last_error_poll = HAL_GetTick();
          mcp2515_errors_t e;
          mcp2515_get_errors(&can, &e);
          g_node1.can_errors = e;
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED_KIRMIZI_Pin|LED_YESIL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_KIRMIZI_Pin LED_YESIL_Pin */
  GPIO_InitStruct.Pin = LED_KIRMIZI_Pin|LED_YESIL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
