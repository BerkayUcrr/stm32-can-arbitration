/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Node 3 - Rear hazard lights (4x WS2812)
  *
  *  - Normal state: daytime running light (cool white).
  *  - On CRASH_EVENT: amber sweep animation repeated HAZARD_CYCLES times and
  *    HAZARD_STATUS (0x010) reply. 0x010 has higher priority than Node 1's
  *    UNLOCK_STATUS (0x015), so this node is expected to win arbitration:
  *      PC13 on for 2 s     -> sent without losing arbitration (expected)
  *      PC13 fast flashes   -> lost arbitration or TX failed
  *  - Everything is non-blocking; CAN is serviced during the animation.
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
#include "ws2812.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { LIGHT_DAYTIME = 0, LIGHT_HAZARD } light_mode_t;

typedef struct {
    uint32_t crash_events;
    uint32_t arbitration_won;
    uint32_t arbitration_lost;
    uint32_t tx_failures;
    uint32_t last_latency_us;
    mcp2515_errors_t can_errors;
} node3_stats_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define HAZARD_CYCLES      12U
#define ERROR_POLL_MS      500U

#define AMBER_R  255U
#define AMBER_G  100U
#define AMBER_B  0U
#define DRL_R    50U
#define DRL_G    80U
#define DRL_B    90U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim4;
DMA_HandleTypeDef hdma_tim4_ch1;

/* USER CODE BEGIN PV */
/* One sweep: all off, light LEDs one by one, hold, all off */
typedef struct { int8_t lit; uint16_t ms; } anim_step_t;
static const anim_step_t sweep[] = {
    { 0, 100 }, { 1, 80 }, { 2, 80 }, { 3, 80 }, { 4, 80 }, { 4, 250 }, { 0, 300 }
};
#define SWEEP_STEPS (sizeof sweep / sizeof sweep[0])

static mcp2515_t    can = { &hspi1, SPI_CS_GPIO_Port, SPI_CS_Pin };
static responder_t  responder;
static status_led_t board_led;

static light_mode_t mode = LIGHT_DAYTIME;
static uint8_t  anim_cycle;
static uint8_t  anim_step;
static uint32_t anim_step_at;
static bool     frame_pending;

volatile node3_stats_t g_node3;   /* watch in STM32CubeIDE Live Expressions */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
static void render_step(void);
static void start_hazard(void);
static void update_lights(void);
static void handle_can(void);
static void handle_responder(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void render_step(void)
{
    int8_t lit = sweep[anim_step].lit;
    for (uint8_t i = 0; i < WS2812_LED_COUNT; i++) {
        if (i < (uint8_t)lit) ws2812_set(i, AMBER_R, AMBER_G, AMBER_B);
        else                  ws2812_set(i, 0, 0, 0);
    }
    frame_pending = true;
}

static void start_hazard(void)
{
    mode = LIGHT_HAZARD;
    anim_cycle = 0;
    anim_step = 0;
    anim_step_at = HAL_GetTick();
    render_step();
}

static void update_lights(void)
{
    if (mode == LIGHT_HAZARD && (HAL_GetTick() - anim_step_at) >= sweep[anim_step].ms) {
        anim_step_at += sweep[anim_step].ms;
        if (++anim_step >= SWEEP_STEPS) {
            anim_step = 0;
            if (++anim_cycle >= HAZARD_CYCLES) {
                mode = LIGHT_DAYTIME;
                ws2812_fill(DRL_R, DRL_G, DRL_B);
                frame_pending = true;
            }
        }
        if (mode == LIGHT_HAZARD) render_step();
    }

    if (frame_pending && ws2812_show()) frame_pending = false;
}

static void handle_can(void)
{
    can_frame_t rx;
    uint8_t budget = 3;

    while (budget-- && mcp2515_receive(&can, &rx)) {
        if (rx.id != CAN_ID_CRASH_EVENT || rx.dlc < CRASH_EVENT_DLC || rx.data[0] != CRASH_EVENT_MAGIC)
            continue;

        g_node3.crash_events++;

        can_frame_t tx = { .id = CAN_ID_HAZARD_STATUS, .dlc = STATUS_DLC };
        tx.data[0] = HAZARD_STATUS_ACTIVE;
        tx.data[1] = rx.data[1];
        responder_start(&responder, &tx);

        start_hazard();
    }
}

static void handle_responder(void)
{
    responder_state_t now = responder_poll(&responder);
    if (now != RESPONDER_DONE && now != RESPONDER_FAILED) return;

    if (now == RESPONDER_DONE && !responder.lost_arbitration) {
        g_node3.arbitration_won++;
        g_node3.last_latency_us = responder.latency_us;
        status_led_hold(&board_led, 2000);
    } else {
        if (now == RESPONDER_DONE) g_node3.arbitration_lost++;
        else                       g_node3.tx_failures++;
        status_led_blink(&board_led, 10, 50, 50);
    }
    responder.state = RESPONDER_IDLE;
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
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  dwt_init();
  status_led_init(&board_led, GPIOC, GPIO_PIN_13, true);
  responder_init(&responder, &can);
  ws2812_init(&htim4, TIM_CHANNEL_1);

  HAL_Delay(100);

  static const uint16_t accept[] = { CAN_ID_CRASH_EVENT };
  bool can_ok = (mcp2515_init(&can) == MCP2515_OK) &&
                (mcp2515_set_std_filters(&can, accept, 1) == MCP2515_OK) &&
                (mcp2515_get_mode(&can) == MCP_MODE_NORMAL);

  if (can_ok) status_led_blink(&board_led, 3, 200, 200);
  else        status_led_blink(&board_led, 0, 30, 30);

  ws2812_fill(DRL_R, DRL_G, DRL_B);
  frame_pending = true;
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
      update_lights();
      status_led_update(&board_led);

      if (can_ok && (HAL_GetTick() - last_error_poll) >= ERROR_POLL_MS) {
          last_error_poll = HAL_GetTick();
          mcp2515_errors_t e;
          mcp2515_get_errors(&can, &e);
          g_node3.can_errors = e;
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

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

static void MX_SPI1_Init(void)
{
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

static void MX_TIM4_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 124;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) Error_Handler();

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

  HAL_TIM_MspPostInit(&htim4);
}

static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = SPI_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SPI_CS_GPIO_Port, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    ws2812_on_dma_complete(htim);
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
