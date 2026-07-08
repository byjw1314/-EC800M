#include "ultrasonic.h"

#include <stdio.h>
#include "cmsis_os.h"
#include "uart1_shared.h"

typedef struct
{
  GPIO_TypeDef *trig_port;
  uint16_t trig_pin;
  GPIO_TypeDef *echo_port;
  uint16_t echo_pin;

  uint32_t last_echo_us;
  uint32_t stable_mm;
  uint32_t pending_mm;
  uint32_t recover_mm;
  uint8_t mode;
  uint8_t last_echo_level;
  uint8_t last_pulse_level;
  uint8_t has_stable;
  uint8_t pending_count;
  uint8_t hold_count;
  uint8_t recover_count;
  uint8_t near_count;
  uint8_t valid;
  uint8_t held;
  uint8_t agree;
  uint8_t required_agree;
  uint8_t miss_count;
  uint8_t last_status;
} UltrasonicSensor;

#define US_LEFT_TRIG_PORT          GPIOB
#define US_LEFT_TRIG_PIN           GPIO_PIN_10
#define US_LEFT_ECHO_PORT          GPIOA
#define US_LEFT_ECHO_PIN           GPIO_PIN_8
#define US_RIGHT_TRIG_PORT         GPIOB
#define US_RIGHT_TRIG_PIN          GPIO_PIN_11
#define US_RIGHT_ECHO_PORT         GPIOA
#define US_RIGHT_ECHO_PIN          GPIO_PIN_15

#define UART_BAUDRATE              115200U
#define US_MIN_MM                  250U
#define US_MAX_MM                  5000U
#define US_START_TIMEOUT_US        80000U
#define US_PULSE_TIMEOUT_US        70000U
#define US_UART_BIT_US             104U
#define US_UART_TIMEOUT_US         100000U

#define US_BURST_SAMPLES           5U
#define US_BURST_GAP_MS            60U
#define US_INTER_SENSOR_GUARD_MS   120U
#define US_CLUSTER_MIN_MM          150U
#define US_CLUSTER_PERCENT         6U
#define US_CLUSTER_REQUIRED        3U
#define US_CLUSTER_FALLBACK        2U
#define US_FALLBACK_AFTER_MISSES   3U

#define US_JUMP_MIN_MM             300U
#define US_JUMP_PERCENT            15U
#define US_CONFIRM_MIN_MM          250U
#define US_CONFIRM_PERCENT         10U
#define US_FAR_JUMP_MM             800U
#define US_JUMP_CONFIRM            1U
#define US_FAR_CONFIRM             1U
#define US_HOLD_MAX                1U
#define US_RECOVER_CONFIRM         1U

#define US_NEAR_ENTRY_MM           350U
#define US_NEAR_FALSE_MM           6000U
#define US_NEAR_CONFIRM            2U
#define US_WARMUP_MS               5000U
#define US_WARMUP_GAP_MS           80U

#define OBSTACLE_THRESHOLD_MM      2000U
#define CLOSE_THRESHOLD_MM         250U
#define OBSTACLE_MM                OBSTACLE_THRESHOLD_MM
#define STOP_MM                    CLOSE_THRESHOLD_MM
#define SIDE_DIFFERENCE_MM         250U
#define DECISION_CONFIRM_COUNT     1U

static UltrasonicSensor us_left = {
  US_LEFT_TRIG_PORT, US_LEFT_TRIG_PIN, US_LEFT_ECHO_PORT, US_LEFT_ECHO_PIN,
  0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
  US_CLUSTER_REQUIRED, 0U, 1U
};

static UltrasonicSensor us_right = {
  US_RIGHT_TRIG_PORT, US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PORT, US_RIGHT_ECHO_PIN,
  0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
  US_CLUSTER_REQUIRED, 0U, 1U
};

static CaneDecision active_decision = CANE_SENSOR_FAULT_BOTH;
static CaneDecision candidate_decision = CANE_SENSOR_FAULT_BOTH;
static uint8_t candidate_count = 0U;

static void Ultrasonic_GPIO_Init(void);
static void DWT_Delay_Init(void);
static void delay_us(uint32_t us);
static void delay_ms(uint32_t ms);
static uint32_t elapsed_us(uint32_t start_cycles);
static void UART1_WriteString(const char *s);
static void Ultrasonic_Warmup(void);
static void Ultrasonic_ReadPairBurst(void);
static uint8_t Ultrasonic_ReadRaw(UltrasonicSensor *sensor, uint32_t *distance_mm);
static uint8_t Ultrasonic_ReadUART(UltrasonicSensor *sensor, uint32_t *distance_mm);
static void Ultrasonic_UART_WriteByte(UltrasonicSensor *sensor, uint8_t data);
static uint8_t Ultrasonic_UART_ReadByte(UltrasonicSensor *sensor, uint8_t *data,
                                        uint32_t timeout_us);
static uint8_t Ultrasonic_ProcessBurst(UltrasonicSensor *sensor,
                                       uint32_t samples[US_BURST_SAMPLES],
                                       uint8_t count, uint8_t last_status);
static CaneDecision MakeDecision(uint32_t *danger_mm);
static void UpdateDecision(void);
static void ReportDecision(CaneDecision decision, uint32_t danger_mm);
static void ReportTelemetry(void);

void Ultrasonic_AppInit(void)
{
  Ultrasonic_GPIO_Init();
  UART1_SharedInit();
  DWT_Delay_Init();

  Ultrasonic_Warmup();
}

void Ultrasonic_TaskStep(void)
{
  Ultrasonic_ReadPairBurst();
  /* AComm owns B-side obstacle output; keep local status updated only. */
}

void Ultrasonic_GetStatus(Ultrasonic_Status_t *status)
{
  uint32_t left;
  uint32_t right;

  if (status == NULL)
  {
    return;
  }

  left = us_left.valid ? us_left.stable_mm : (US_MAX_MM + 1U);
  right = us_right.valid ? us_right.stable_mm : (US_MAX_MM + 1U);

  status->left_valid = us_left.valid;
  status->right_valid = us_right.valid;
  status->left_mm = us_left.stable_mm;
  status->right_mm = us_right.stable_mm;
  status->has_nearest = ((us_left.valid != 0U) || (us_right.valid != 0U)) ? 1U : 0U;
  status->nearest_mm = (left < right) ? left : right;
  if (status->has_nearest == 0U)
  {
    status->nearest_mm = 0U;
  }
}

static void Ultrasonic_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, US_LEFT_TRIG_PIN | US_RIGHT_TRIG_PIN, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = US_LEFT_TRIG_PIN | US_RIGHT_TRIG_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = US_LEFT_ECHO_PIN | US_RIGHT_ECHO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

static void DWT_Delay_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us)
{
  uint32_t start_cycles = DWT->CYCCNT;
  uint32_t wait_cycles = us * (SystemCoreClock / 1000000U);

  while ((DWT->CYCCNT - start_cycles) < wait_cycles)
  {
  }
}

static uint32_t elapsed_us(uint32_t start_cycles)
{
  return (DWT->CYCCNT - start_cycles) / (SystemCoreClock / 1000000U);
}

static void delay_ms(uint32_t ms)
{
  if (osKernelRunning() != 0)
  {
    (void)osDelay(ms);
  }
  else
  {
    HAL_Delay(ms);
  }
}

static uint8_t Ultrasonic_ReadRaw(UltrasonicSensor *sensor, uint32_t *distance_mm)
{
  uint32_t start;
  uint32_t pulse_start;
  uint32_t echo_us;
  GPIO_PinState idle_level;
  GPIO_PinState pulse_level;

  idle_level = HAL_GPIO_ReadPin(sensor->echo_port, sensor->echo_pin);
  delay_us(200U);
  idle_level = HAL_GPIO_ReadPin(sensor->echo_port, sensor->echo_pin);
  if (idle_level == GPIO_PIN_SET)
  {
    sensor->mode = 2U;
    sensor->last_echo_level = 1U;
    sensor->last_pulse_level = 0U;
    return Ultrasonic_ReadUART(sensor, distance_mm);
  }

  sensor->mode = 1U;
  pulse_level = GPIO_PIN_SET;
  sensor->last_echo_level = 0U;
  sensor->last_pulse_level = 1U;

  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_RESET);
  delay_us(2U);
  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_SET);
  delay_us(20U);
  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_RESET);

  start = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(sensor->echo_port, sensor->echo_pin) == idle_level)
  {
    if (elapsed_us(start) > US_START_TIMEOUT_US)
    {
      sensor->last_echo_level =
        (HAL_GPIO_ReadPin(sensor->echo_port, sensor->echo_pin) == GPIO_PIN_SET) ? 1U : 0U;
      return 1U;
    }
  }

  pulse_start = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(sensor->echo_port, sensor->echo_pin) == pulse_level)
  {
    if (elapsed_us(pulse_start) > US_PULSE_TIMEOUT_US)
    {
      sensor->last_echo_us = elapsed_us(pulse_start);
      return 2U;
    }
  }

  echo_us = elapsed_us(pulse_start);
  sensor->last_echo_us = echo_us;
  *distance_mm = (echo_us * 343U) / 2000U;
  if (*distance_mm < US_MIN_MM)
  {
    return 3U;
  }
  if (*distance_mm > US_MAX_MM)
  {
    return 4U;
  }
  return 0U;
}

static void Ultrasonic_UART_WriteByte(UltrasonicSensor *sensor, uint8_t data)
{
  uint8_t i;

  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_SET);
  delay_us(US_UART_BIT_US);
  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_RESET);
  delay_us(US_UART_BIT_US);

  for (i = 0U; i < 8U; i++)
  {
    HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin,
                      ((data >> i) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    delay_us(US_UART_BIT_US);
  }

  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_SET);
  delay_us(US_UART_BIT_US);
}

static uint8_t Ultrasonic_UART_ReadByte(UltrasonicSensor *sensor, uint8_t *data,
                                        uint32_t timeout_us)
{
  uint32_t start = DWT->CYCCNT;
  uint8_t value = 0U;
  uint8_t i;

  while (HAL_GPIO_ReadPin(sensor->echo_port, sensor->echo_pin) == GPIO_PIN_SET)
  {
    if (elapsed_us(start) > timeout_us)
    {
      return 1U;
    }
  }

  delay_us(US_UART_BIT_US + (US_UART_BIT_US / 2U));
  for (i = 0U; i < 8U; i++)
  {
    if (HAL_GPIO_ReadPin(sensor->echo_port, sensor->echo_pin) == GPIO_PIN_SET)
    {
      value |= (uint8_t)(1U << i);
    }
    delay_us(US_UART_BIT_US);
  }

  *data = value;
  return 0U;
}

static uint8_t Ultrasonic_ReadUART(UltrasonicSensor *sensor, uint32_t *distance_mm)
{
  uint8_t frame[4];
  uint8_t checksum;
  uint8_t i;

  sensor->mode = 2U;
  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_SET);
  delay_us(2000U);
  Ultrasonic_UART_WriteByte(sensor, 0x55U);

  for (i = 0U; i < 4U; i++)
  {
    uint32_t timeout = (i == 0U) ? US_UART_TIMEOUT_US : 5000U;
    if (Ultrasonic_UART_ReadByte(sensor, &frame[i], timeout) != 0U)
    {
      return 1U;
    }
  }

  checksum = (uint8_t)(frame[0] + frame[1] + frame[2]);
  if ((frame[0] != 0xFFU) || (frame[3] != checksum))
  {
    return 1U;
  }

  *distance_mm = ((uint32_t)frame[1] << 8) | frame[2];
  sensor->last_echo_us = 0U;
  if (*distance_mm < US_MIN_MM)
  {
    return 3U;
  }
  if (*distance_mm > US_MAX_MM)
  {
    return 4U;
  }
  return 0U;
}

static void Ultrasonic_Warmup(void)
{
  uint32_t start;
  uint32_t ignored_mm;

  start = HAL_GetTick();
  while ((HAL_GetTick() - start) < (US_WARMUP_MS / 2U))
  {
    (void)Ultrasonic_ReadRaw(&us_left, &ignored_mm);
    delay_ms(US_WARMUP_GAP_MS);
  }
  delay_ms(US_INTER_SENSOR_GUARD_MS);

  start = HAL_GetTick();
  while ((HAL_GetTick() - start) < (US_WARMUP_MS / 2U))
  {
    (void)Ultrasonic_ReadRaw(&us_right, &ignored_mm);
    delay_ms(US_WARMUP_GAP_MS);
  }
  delay_ms(US_INTER_SENSOR_GUARD_MS);
}

static void Ultrasonic_ReadPairBurst(void)
{
  uint32_t left_samples[US_BURST_SAMPLES];
  uint32_t right_samples[US_BURST_SAMPLES];
  uint8_t left_count = 0U;
  uint8_t right_count = 0U;
  uint8_t left_status = 1U;
  uint8_t right_status = 1U;
  uint8_t left_too_small = 0U;
  uint8_t right_too_small = 0U;
  uint8_t i;

  for (i = 0U; i < US_BURST_SAMPLES; i++)
  {
    uint32_t distance_mm = 0U;

    left_status = Ultrasonic_ReadRaw(&us_left, &distance_mm);
    if (left_status == 0U)
    {
      left_samples[left_count++] = distance_mm;
    }
    else if (left_status == 3U)
    {
      left_too_small = 1U;
    }
    if ((i + 1U) < US_BURST_SAMPLES)
    {
      delay_ms(US_BURST_GAP_MS);
    }
  }

  delay_ms(US_INTER_SENSOR_GUARD_MS);

  for (i = 0U; i < US_BURST_SAMPLES; i++)
  {
    uint32_t distance_mm = 0U;

    right_status = Ultrasonic_ReadRaw(&us_right, &distance_mm);
    if (right_status == 0U)
    {
      right_samples[right_count++] = distance_mm;
    }
    else if (right_status == 3U)
    {
      right_too_small = 1U;
    }
    if ((i + 1U) < US_BURST_SAMPLES)
    {
      delay_ms(US_BURST_GAP_MS);
    }
  }

  delay_ms(US_INTER_SENSOR_GUARD_MS);

  us_left.last_status = Ultrasonic_ProcessBurst(&us_left, left_samples,
                                                left_count,
                                                left_too_small ? 3U : left_status);
  us_right.last_status = Ultrasonic_ProcessBurst(&us_right, right_samples,
                                                 right_count,
                                                 right_too_small ? 3U : right_status);
  us_left.valid = (us_left.last_status == 0U) ? 1U : 0U;
  us_right.valid = (us_right.last_status == 0U) ? 1U : 0U;
}

static uint8_t Ultrasonic_ProcessBurst(UltrasonicSensor *sensor,
                                       uint32_t samples[US_BURST_SAMPLES],
                                       uint8_t count, uint8_t last_status)
{
  uint32_t cluster_limit;
  uint32_t candidate_mm;
  uint32_t difference;
  uint32_t jump_limit;
  uint32_t confirm_limit;
  uint32_t sum;
  uint8_t required_confirm;
  uint8_t required_agree;
  uint8_t best_start = 0U;
  uint8_t best_count = 0U;
  uint8_t i;
  uint8_t j;

  sensor->held = 0U;
  sensor->agree = 0U;
  required_agree = (sensor->miss_count >= US_FALLBACK_AFTER_MISSES) ?
                   US_CLUSTER_FALLBACK : US_CLUSTER_REQUIRED;
  sensor->required_agree = required_agree;
  if (last_status == 3U)
  {
    sensor->near_count = US_NEAR_CONFIRM;
    sensor->pending_count = 0U;
    sensor->hold_count = 0U;
    return 3U;
  }
  if (count == 0U)
  {
    if ((sensor->has_stable != 0U) && (sensor->stable_mm <= US_NEAR_ENTRY_MM))
    {
      if (sensor->near_count < US_NEAR_CONFIRM)
      {
        sensor->near_count++;
      }
      if (sensor->near_count >= US_NEAR_CONFIRM)
      {
        return 6U;
      }
    }
    if (sensor->has_stable != 0U)
    {
      sensor->held = 1U;
      sensor->pending_count = 0U;
      if (sensor->hold_count < 255U)
      {
        sensor->hold_count++;
      }
      if (sensor->hold_count <= US_HOLD_MAX)
      {
        return 0U;
      }
      if (sensor->miss_count < 255U)
      {
        sensor->miss_count++;
      }
      return last_status;
    }
    if (sensor->miss_count < 255U)
    {
      sensor->miss_count++;
    }
    return last_status;
  }

  for (i = 1U; i < count; i++)
  {
    uint32_t value = samples[i];
    j = i;
    while ((j > 0U) && (samples[j - 1U] > value))
    {
      samples[j] = samples[j - 1U];
      j--;
    }
    samples[j] = value;
  }

  for (i = 0U; i < count; i++)
  {
    uint8_t cluster_count = 1U;
    cluster_limit = (samples[i] * US_CLUSTER_PERCENT) / 100U;
    if (cluster_limit < US_CLUSTER_MIN_MM)
    {
      cluster_limit = US_CLUSTER_MIN_MM;
    }
    for (j = (uint8_t)(i + 1U); j < count; j++)
    {
      if ((samples[j] - samples[i]) > cluster_limit)
      {
        break;
      }
      cluster_count++;
    }
    if (cluster_count > best_count)
    {
      best_start = i;
      best_count = cluster_count;
    }
  }

  sensor->agree = best_count;
  if (best_count < required_agree)
  {
    if ((sensor->has_stable != 0U) && (sensor->stable_mm <= US_NEAR_ENTRY_MM))
    {
      if (sensor->near_count < US_NEAR_CONFIRM)
      {
        sensor->near_count++;
      }
      if (sensor->near_count >= US_NEAR_CONFIRM)
      {
        return 6U;
      }
    }

    if (sensor->has_stable != 0U)
    {
      sensor->held = 1U;
      sensor->recover_count = 0U;
      if (sensor->hold_count < 255U)
      {
        sensor->hold_count++;
      }
      if (sensor->hold_count <= US_HOLD_MAX)
      {
        return 0U;
      }
    }
    if (sensor->miss_count < 255U)
    {
      sensor->miss_count++;
    }
    return 5U;
  }

  sum = 0U;
  for (i = best_start; i < (uint8_t)(best_start + best_count); i++)
  {
    sum += samples[i];
  }
  candidate_mm = (sum + (best_count / 2U)) / best_count;

  if (sensor->has_stable == 0U)
  {
    sensor->stable_mm = candidate_mm;
    sensor->has_stable = 1U;
    sensor->pending_count = 0U;
    sensor->hold_count = 0U;
    sensor->near_count = 0U;
    sensor->recover_count = 0U;
    sensor->miss_count = 0U;
    sensor->required_agree = US_CLUSTER_REQUIRED;
    return 0U;
  }
  sensor->recover_count = 0U;

  if ((sensor->stable_mm <= US_NEAR_ENTRY_MM) &&
      (candidate_mm >= US_NEAR_FALSE_MM))
  {
    if (sensor->near_count < US_NEAR_CONFIRM)
    {
      sensor->near_count++;
    }
    if (sensor->near_count >= US_NEAR_CONFIRM)
    {
      sensor->pending_count = 0U;
      return 6U;
    }
    sensor->held = 1U;
    return 0U;
  }
  sensor->near_count = 0U;

  difference = (candidate_mm > sensor->stable_mm) ?
               (candidate_mm - sensor->stable_mm) :
               (sensor->stable_mm - candidate_mm);
  jump_limit = (sensor->stable_mm * US_JUMP_PERCENT) / 100U;
  if (jump_limit < US_JUMP_MIN_MM)
  {
    jump_limit = US_JUMP_MIN_MM;
  }

  if (difference <= jump_limit)
  {
    sensor->stable_mm = candidate_mm;
    sensor->pending_count = 0U;
    sensor->hold_count = 0U;
    sensor->recover_count = 0U;
    sensor->miss_count = 0U;
    sensor->required_agree = US_CLUSTER_REQUIRED;
    return 0U;
  }

  /* A confirmed nearer object is safety-critical and must be followed now. */
  if (candidate_mm < sensor->stable_mm)
  {
    sensor->stable_mm = candidate_mm;
    sensor->pending_count = 0U;
    sensor->hold_count = 0U;
    sensor->recover_count = 0U;
    sensor->miss_count = 0U;
    sensor->required_agree = US_CLUSTER_REQUIRED;
    return 0U;
  }

  /* A sudden farther value is commonly a missed/foreign echo: confirm it. */
  required_confirm = US_JUMP_CONFIRM;
  if ((candidate_mm - sensor->stable_mm) >= US_FAR_JUMP_MM)
  {
    required_confirm = US_FAR_CONFIRM;
  }

  confirm_limit = (candidate_mm * US_CONFIRM_PERCENT) / 100U;
  if (confirm_limit < US_CONFIRM_MIN_MM)
  {
    confirm_limit = US_CONFIRM_MIN_MM;
  }
  difference = (candidate_mm > sensor->pending_mm) ?
               (candidate_mm - sensor->pending_mm) :
               (sensor->pending_mm - candidate_mm);
  if ((sensor->pending_count > 0U) && (difference <= confirm_limit))
  {
    sensor->pending_count++;
  }
  else
  {
    sensor->pending_mm = candidate_mm;
    sensor->pending_count = 1U;
  }

  if (sensor->pending_count >= required_confirm)
  {
    sensor->stable_mm = candidate_mm;
    sensor->pending_count = 0U;
    sensor->hold_count = 0U;
    sensor->miss_count = 0U;
    sensor->required_agree = US_CLUSTER_REQUIRED;
    return 0U;
  }

  sensor->held = 1U;
  if (sensor->hold_count < 255U)
  {
    sensor->hold_count++;
  }
  if (sensor->hold_count <= US_HOLD_MAX)
  {
    return 0U;
  }
  if (sensor->miss_count < 255U)
  {
    sensor->miss_count++;
  }
  return 5U;
}

static CaneDecision MakeDecision(uint32_t *danger_mm)
{
  uint32_t left = us_left.valid ? us_left.stable_mm : (US_MAX_MM + 1U);
  uint32_t right = us_right.valid ? us_right.stable_mm : (US_MAX_MM + 1U);
  uint32_t nearest = (left < right) ? left : right;

  *danger_mm = (nearest <= US_MAX_MM) ? nearest : 0U;

  if ((us_left.last_status == 3U) || (us_left.last_status == 6U) ||
      (us_right.last_status == 3U) || (us_right.last_status == 6U))
  {
    *danger_mm = US_MIN_MM;
    return CANE_STOP;
  }
  if ((us_left.valid == 0U) && (us_right.valid == 0U))
  {
    return CANE_SENSOR_FAULT_BOTH;
  }
  if (nearest <= STOP_MM)
  {
    return CANE_STOP;
  }
  if (us_left.valid == 0U)
  {
    return CANE_SENSOR_FAULT_LEFT;
  }
  if (us_right.valid == 0U)
  {
    return CANE_SENSOR_FAULT_RIGHT;
  }
  if (nearest > OBSTACLE_MM)
  {
    return CANE_NORMAL;
  }
  if ((left <= OBSTACLE_MM) && (right > (left + SIDE_DIFFERENCE_MM)))
  {
    return CANE_TURN_RIGHT;
  }
  if ((right <= OBSTACLE_MM) && (left > (right + SIDE_DIFFERENCE_MM)))
  {
    return CANE_TURN_LEFT;
  }
  return CANE_OBSTACLE;
}

static void UpdateDecision(void)
{
  uint32_t danger_mm;
  CaneDecision next = MakeDecision(&danger_mm);

  if (next == active_decision)
  {
    candidate_decision = next;
    candidate_count = 0U;
    return;
  }

  if (next == CANE_STOP)
  {
    active_decision = next;
    candidate_count = 0U;
    ReportDecision(active_decision, danger_mm);
    return;
  }

  if (next != candidate_decision)
  {
    candidate_decision = next;
    candidate_count = 1U;
  }
  else if (candidate_count < 255U)
  {
    candidate_count++;
  }

  if (candidate_count >= DECISION_CONFIRM_COUNT)
  {
    active_decision = candidate_decision;
    candidate_count = 0U;
    ReportDecision(active_decision, danger_mm);
  }
}

static void ReportDecision(CaneDecision decision, uint32_t danger_mm)
{
  char msg[48];

  switch (decision)
  {
    case CANE_NORMAL:
      UART1_WriteString("#NORMAL\r\n");
      break;
    case CANE_OBSTACLE:
      snprintf(msg, sizeof(msg), "#OBSTACLE:%lu.%lucm\r\n",
               (unsigned long)(danger_mm / 10U),
               (unsigned long)(danger_mm % 10U));
      UART1_WriteString(msg);
      break;
    case CANE_TURN_LEFT:
      snprintf(msg, sizeof(msg), "#TURN_LEFT:%lu.%lucm\r\n",
               (unsigned long)(danger_mm / 10U),
               (unsigned long)(danger_mm % 10U));
      UART1_WriteString(msg);
      break;
    case CANE_TURN_RIGHT:
      snprintf(msg, sizeof(msg), "#TURN_RIGHT:%lu.%lucm\r\n",
               (unsigned long)(danger_mm / 10U),
               (unsigned long)(danger_mm % 10U));
      UART1_WriteString(msg);
      break;
    case CANE_STOP:
      snprintf(msg, sizeof(msg), "#STOP:%lu.%lucm\r\n",
               (unsigned long)(danger_mm / 10U),
               (unsigned long)(danger_mm % 10U));
      UART1_WriteString(msg);
      break;
    case CANE_SENSOR_FAULT_LEFT:
      UART1_WriteString("#SENSOR_FAULT:LEFT\r\n");
      break;
    case CANE_SENSOR_FAULT_RIGHT:
      UART1_WriteString("#SENSOR_FAULT:RIGHT\r\n");
      break;
    default:
      UART1_WriteString("#SENSOR_FAULT:BOTH\r\n");
      break;
  }
}

static void ReportTelemetry(void)
{
  char msg[96];
  char left_value[16];
  char right_value[16];
  const char *obstacle_side = "NONE";
  uint32_t obstacle_mm = 0U;
  uint8_t has_obstacle = 0U;
  uint8_t all_clear = 0U;

  if (us_left.valid != 0U)
  {
    snprintf(left_value, sizeof(left_value), "%lu.%lucm",
             (unsigned long)(us_left.stable_mm / 10U),
             (unsigned long)(us_left.stable_mm % 10U));
  }
  else
  {
    if (us_left.last_status == 3U)
    {
      snprintf(left_value, sizeof(left_value), "DIST_TOO_SMALL");
    }
    else if (us_left.last_status == 4U)
    {
      snprintf(left_value, sizeof(left_value), "OUT_OF_RANGE");
    }
    else if (us_left.last_status == 5U)
    {
      snprintf(left_value, sizeof(left_value), "SEARCHING");
    }
    else if (us_left.last_status == 6U)
    {
      snprintf(left_value, sizeof(left_value), "DIST_TOO_SMALL");
    }
    else
    {
      snprintf(left_value, sizeof(left_value), "ERR%u", us_left.last_status);
    }
  }

  if (us_right.valid != 0U)
  {
    snprintf(right_value, sizeof(right_value), "%lu.%lucm",
             (unsigned long)(us_right.stable_mm / 10U),
             (unsigned long)(us_right.stable_mm % 10U));
  }
  else
  {
    if (us_right.last_status == 3U)
    {
      snprintf(right_value, sizeof(right_value), "DIST_TOO_SMALL");
    }
    else if (us_right.last_status == 4U)
    {
      snprintf(right_value, sizeof(right_value), "OUT_OF_RANGE");
    }
    else if (us_right.last_status == 5U)
    {
      snprintf(right_value, sizeof(right_value), "SEARCHING");
    }
    else if (us_right.last_status == 6U)
    {
      snprintf(right_value, sizeof(right_value), "DIST_TOO_SMALL");
    }
    else
    {
      snprintf(right_value, sizeof(right_value), "ERR%u", us_right.last_status);
    }
  }

  if ((us_left.valid != 0U) && (us_left.stable_mm >= CLOSE_THRESHOLD_MM) &&
      (us_left.stable_mm < OBSTACLE_THRESHOLD_MM))
  {
    has_obstacle = 1U;
    obstacle_side = "LEFT";
    obstacle_mm = us_left.stable_mm;
  }

  if ((us_right.valid != 0U) && (us_right.stable_mm >= CLOSE_THRESHOLD_MM) &&
      (us_right.stable_mm < OBSTACLE_THRESHOLD_MM))
  {
    if ((has_obstacle == 0U) || (us_right.stable_mm < obstacle_mm))
    {
      has_obstacle = 1U;
      obstacle_side = "RIGHT";
      obstacle_mm = us_right.stable_mm;
    }
  }

  if ((us_left.valid != 0U) && (us_right.valid != 0U) &&
      ((us_left.stable_mm < CLOSE_THRESHOLD_MM) || (us_left.stable_mm >= OBSTACLE_THRESHOLD_MM)) &&
      ((us_right.stable_mm < CLOSE_THRESHOLD_MM) || (us_right.stable_mm >= OBSTACLE_THRESHOLD_MM)))
  {
    all_clear = 1U;
  }

  snprintf(msg, sizeof(msg),
           "#DIST:L=%s,R=%s\r\n",
           left_value, right_value);
  UART1_WriteString(msg);

  if (has_obstacle != 0U)
  {
    snprintf(msg, sizeof(msg), "#OBSTACLE:YES,SIDE=%s,D=%lu.%lucm\r\n",
             obstacle_side,
             (unsigned long)(obstacle_mm / 10U),
             (unsigned long)(obstacle_mm % 10U));
    UART1_WriteString(msg);

    if (obstacle_mm < CLOSE_THRESHOLD_MM)
    {
      UART1_WriteString("#VERY_CLOSE:YES\r\n");
    }
  }
  else
  {
    (void)all_clear;
  }
}

static void UART1_WriteString(const char *s)
{
  UART1_SharedWriteString(s);
}
