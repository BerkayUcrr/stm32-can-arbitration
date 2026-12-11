/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Node 2 - Crash detection ECU
  *
  *  - Samples the MPU6050 Y axis at 200 Hz, relative to a baseline measured
  *    at start-up.
  *  - Two-stage detection: a sample below CRASH_ARM_MG arms the detector,
  *    a sample below CRASH_CONFIRM_MG within CRASH_CONFIRM_WINDOW_MS confirms.
  *  - On a confirmed crash it broadcasts CRASH_EVENT (0x001) followed by
  *    lowest-priority BUS_FILLER frames (0x7FF). Node 1 and Node 3 queue their
  *    status replies while a filler is on the bus, so both start at the same
  *    bit time and resolve by arbitration.
  *  - Records the arrival order and timing of HAZARD_STATUS (0x010) and
  *    UNLOCK_STATUS (0x015):
  *      PC13 on for 2 s      -> 0x010 arrived first (expected)
  *      PC13 fast flashes    -> wrong order
  *      PC13 5 slow flashes  -> a reply is missing
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mcp2515.h"
#include "mpu6050.h"
#include "can_protocol.h"
#include "dwt_timer.h"
#include "status_led.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { DET_IDLE = 0, DET_ARMED } detector_state_t;
typedef enum { ECU_MONITORING = 0, ECU_WAIT_REPLIES, ECU_COOLDOWN } ecu_state_t;
typedef enum { RESULT_NONE = 0, RESULT_ORDER_OK, RESULT_ORDER_WRONG, RESULT_REPLY_MISSING } result_t;

typedef struct {
    uint8_t  who_am_i;
    int16_t  baseline_mg;
    int16_t  last_delta_mg;
    int16_t  last_peak_mg;
    uint32_t crashes;
    uint32_t i2c_errors;
    uint32_t i2c_recoveries;
    result_t last_result;
    uint32_t order_ok_count;
    uint32_t hazard_rx_us;     /* after CRASH_EVENT request */
    uint32_t unlock_rx_us;
    uint32_t gap_us;           /* unlock - hazard */
    mcp2515_errors_t can_errors;
} node2_stats_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SAMPLE_PERIOD_MS          5U
#define CALIBRATION_SAMPLES       64U
#define CRASH_ARM_MG              (-500)
#define CRASH_CONFIRM_MG          (-1000)
#define CRASH_CONFIRM_WINDOW_MS   30U
#define REPLY_TIMEOUT_MS          100U
#define COOLDOWN_MS               3000U
#define I2C_MAX_CONSECUTIVE_ERR   5U
#define ERROR_POLL_MS             500U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
static mcp2515_t    can = { &hspi1, SPI_CS_GPIO_Port, SPI_CS_Pin };
static mpu6050_t    imu = { &hi2c1, 0 };
static status_led_t board_led;

static detector_state_t det_state = DET_IDLE;
static uint32_t det_armed_at;
static int16_t  det_peak_mg;

static ecu_state_t ecu_state = ECU_MONITORING;
static uint32_t crash_at_ms;
static uint32_t crash_at_cycles;
static uint8_t  crash_seq;
static uint8_t  fillers_queued;
static uint8_t  replies_seen;
static uint16_t first_reply_id;
static uint8_t  i2c_err_streak;

volatile node2_stats_t g_node2;   /* watch in STM32CubeIDE Live Expressions */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
static bool calibrate_baseline(void);
static bool sample_and_detect(int16_t *peak_mg);
static void broadcast_crash(int16_t peak_mg);
static void service_fillers(void);
static void collect_replies(void);
static void finish_round(void);
static void recover_i2c(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static bool calibrate_baseline(void)
{
    int32_t sum = 0;
    uint32_t ok = 0;

    for (uint32_t i = 0; i < CALIBRATION_SAMPLES; i++) {
        int16_t mg;
        if (mpu6050_read_accel_y_mg(&imu, &mg) == HAL_OK) {
            sum += mg;
            ok++;
        }
        HAL_Delay(SAMPLE_PERIOD_MS);
    }
    if (ok < CALIBRATION_SAMPLES / 2U) return false;

    g_node2.baseline_mg = (int16_t)(sum / (int32_t)ok);
    return true;
}

static void recover_i2c(void)
{
    HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();
    if (mpu6050_init(&imu) == HAL_OK) g_node2.i2c_recoveries++;
    i2c_err_streak = 0;
}

/* Returns true when a crash is confirmed; *peak_mg holds the strongest deceleration. */
static bool sample_and_detect(int16_t *peak_mg)
{
    int16_t mg;
    if (mpu6050_read_accel_y_mg(&imu, &mg) != HAL_OK) {
        g_node2.i2c_errors++;
        if (++i2c_err_streak >= I2C_MAX_CONSECUTIVE_ERR) recover_i2c();
        return false;
    }
    i2c_err_streak = 0;

    int16_t delta = (int16_t)(mg - g_node2.baseline_mg);
    g_node2.last_delta_mg = delta;
    uint32_t now = HAL_GetTick();

    switch (det_state) {
    case DET_IDLE:
        if (delta < CRASH_ARM_MG) {
            det_state = DET_ARMED;
            det_armed_at = now;
            det_peak_mg = delta;
        }
        break;

    case DET_ARMED:
        if (delta < det_peak_mg) det_peak_mg = delta;
        if (delta < CRASH_CONFIRM_MG) {
            det_state = DET_IDLE;
            *peak_mg = det_peak_mg;
            return true;
        }
        if ((now - det_armed_at) > CRASH_CONFIRM_WINDOW_MS) det_state = DET_IDLE;
        break;
    }
    return false;
}

static void broadcast_crash(int16_t peak_mg)
{
    crash_seq++;

    can_frame_t crash = { .id = CAN_ID_CRASH_EVENT, .dlc = CRASH_EVENT_DLC };
    crash.data[0] = CRASH_EVENT_MAGIC;
    crash.data[1] = crash_seq;
    crash.data[2] = (uint8_t)((uint16_t)peak_mg >> 8);
    crash.data[3] = (uint8_t)peak_mg;

    can_frame_t filler = { .id = CAN_ID_BUS_FILLER, .dlc = BUS_FILLER_DLC };

    mcp2515_load_tx(&can, 0, &crash, 3);
    mcp2515_load_tx(&can, 1, &filler, 0);
    mcp2515_load_tx(&can, 2, &filler, 0);

    crash_at_cycles = dwt_cycles();
    crash_at_ms = HAL_GetTick();
    mcp2515_request_to_send(&can, 0x07);

    fillers_queued = 2;
    replies_seen = 0;
    first_reply_id = 0;
    g_node2.hazard_rx_us = 0;
    g_node2.unlock_rx_us = 0;
    g_node2.gap_us = 0;
    g_node2.last_peak_mg = peak_mg;
    g_node2.crashes++;

    status_led_set(&board_led, true);
}

static void service_fillers(void)
{
    if (fillers_queued >= BUS_FILLER_COUNT) return;

    can_frame_t filler = { .id = CAN_ID_BUS_FILLER, .dlc = BUS_FILLER_DLC };
    for (uint8_t b = 1; b < MCP_TX_BUFFERS && fillers_queued < BUS_FILLER_COUNT; b++) {
        if (!mcp2515_tx_busy(&can, b)) {
            mcp2515_load_tx(&can, b, &filler, 0);
            mcp2515_request_to_send(&can, (uint8_t)(1U << b));
            fillers_queued++;
        }
    }
}

static void collect_replies(void)
{
    can_frame_t rx;
    while (mcp2515_receive(&can, &rx)) {
        if (rx.dlc < STATUS_DLC || rx.data[1] != crash_seq) continue;

        uint32_t t_us = dwt_cycles_to_us(dwt_cycles() - crash_at_cycles);

        if (rx.id == CAN_ID_HAZARD_STATUS && rx.data[0] == HAZARD_STATUS_ACTIVE && g_node2.hazard_rx_us == 0U) {
            g_node2.hazard_rx_us = t_us;
        } else if (rx.id == CAN_ID_UNLOCK_STATUS && rx.data[0] == UNLOCK_STATUS_OPEN && g_node2.unlock_rx_us == 0U) {
            g_node2.unlock_rx_us = t_us;
        } else {
            continue;
        }

        if (replies_seen == 0U) first_reply_id = (uint16_t)rx.id;
        replies_seen++;
    }
}

static void finish_round(void)
{
    result_t r;
    if (replies_seen < 2U) {
        r = RESULT_REPLY_MISSING;
        status_led_blink(&board_led, 5, 300, 300);
    } else if (first_reply_id == CAN_ID_HAZARD_STATUS) {
        r = RESULT_ORDER_OK;
        g_node2.order_ok_count++;
        g_node2.gap_us = g_node2.unlock_rx_us - g_node2.hazard_rx_us;
        status_led_hold(&board_led, 2000);
    } else {
        r = RESULT_ORDER_WRONG;
        status_led_blink(&board_led, 10, 50, 50);
    }
    g_node2.last_result = r;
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
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  dwt_init();
  status_led_init(&board_led, GPIOC, GPIO_PIN_13, true);
  HAL_Delay(100);

  static const uint16_t accept[] = { CAN_ID_HAZARD_STATUS, CAN_ID_UNLOCK_STATUS };
  bool can_ok = (mcp2515_init(&can) == MCP2515_OK) &&
                (mcp2515_set_std_filters(&can, accept, 2) == MCP2515_OK) &&
                (mcp2515_get_mode(&can) == MCP_MODE_NORMAL);

  bool imu_ok = (mpu6050_init(&imu) == HAL_OK);
  g_node2.who_am_i = imu.who_am_i;
  if (imu_ok) imu_ok = calibrate_baseline();

  if (!can_ok || !imu_ok) {
      status_led_blink(&board_led, 0, 30, 30);
      while (1) { status_led_update(&board_led); }
  }
  status_led_blink(&board_led, 3, 200, 200);

  uint32_t last_sample = HAL_GetTick();
  uint32_t last_error_poll = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t now = HAL_GetTick();

      switch (ecu_state) {
      case ECU_MONITORING:
          if ((now - last_sample) >= SAMPLE_PERIOD_MS) {
              last_sample += SAMPLE_PERIOD_MS;
              int16_t peak;
              if (sample_and_detect(&peak)) {
                  broadcast_crash(peak);
                  ecu_state = ECU_WAIT_REPLIES;
              }
          }
          break;

      case ECU_WAIT_REPLIES:
          service_fillers();
          collect_replies();
          if (replies_seen >= 2U || (now - crash_at_ms) >= REPLY_TIMEOUT_MS) {
              finish_round();
              ecu_state = ECU_COOLDOWN;
          }
          break;

      case ECU_COOLDOWN:
          if ((now - crash_at_ms) >= COOLDOWN_MS) {
              det_state = DET_IDLE;
              last_sample = now;
              ecu_state = ECU_MONITORING;
          }
          break;
      }

      status_led_update(&board_led);

      if ((now - last_error_poll) >= ERROR_POLL_MS) {
          last_error_poll = now;
          mcp2515_errors_t e;
          mcp2515_get_errors(&can, &e);
          g_node2.can_errors = e;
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
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI_CS_Pin */
  GPIO_InitStruct.Pin = SPI_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SPI_CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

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
