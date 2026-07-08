#include "tof_app.h"

#include <stdio.h>
#include <string.h>

#include "vl53l5cx_api.h"
#include "uart1_shared.h"

#define TOF_I2C_ADDRESS              VL53L5CX_DEFAULT_I2C_ADDRESS
#define TOF_POLL_PERIOD_MS           200U
#define TOF_OUTPUT_PERIOD_MS         1000U
#define TOF_I2C_SHORT_TIMEOUT_MS     1000U
#define TOF_I2C_LONG_TIMEOUT_MS      10000U
#define TOF_VALID_STATUS_1           5U
#define TOF_VALID_STATUS_2           9U
#define TOF_CALIBRATION_TIME_MS      5000U
#define TOF_GROUND_THRESHOLD_MM      150U

I2C_HandleTypeDef hi2c1;

static VL53L5CX_Configuration tof_dev;
static VL53L5CX_ResultsData tof_results;
static uint8_t tof_started;
static uint32_t tof_last_poll_tick;
static uint8_t tof_calibrated;
static uint32_t tof_calibration_start_tick;
static uint32_t tof_last_output_tick;
static uint8_t tof_calibration_wait_reported;
static uint32_t tof_baseline_sum_mm;
static uint16_t tof_baseline_samples;
static uint16_t tof_baseline_mm;
static TOF_Status_t tof_status;

static void MX_I2C1_Init(void);
static void TOF_Print(const char *text);
static void TOF_I2C_BusRecover(void);
static void TOF_I2C_Scan(void);
static uint8_t TOF_GetGroundDistance(uint16_t *distance_mm, uint8_t *valid_count);
static uint16_t TOF_GetMedian(uint16_t *values, uint8_t count);
static int32_t TOF_GetTick(void);
static int32_t TOF_I2C_Write(uint16_t dev_addr, uint16_t reg_addr, uint8_t *data, uint16_t size);
static int32_t TOF_I2C_Read(uint16_t dev_addr, uint16_t reg_addr, uint8_t *data, uint16_t size);

HAL_StatusTypeDef TOF_App_Init(void)
{
  uint8_t status;
  uint8_t is_alive = 0U;

  MX_I2C1_Init();

  memset(&tof_dev, 0, sizeof(tof_dev));
  tof_dev.platform.address = TOF_I2C_ADDRESS;
  tof_dev.platform.Write = TOF_I2C_Write;
  tof_dev.platform.Read = TOF_I2C_Read;
  tof_dev.platform.GetTick = TOF_GetTick;

  TOF_I2C_Scan();
  status = vl53l5cx_is_alive(&tof_dev, &is_alive);
  if ((status != VL53L5CX_STATUS_OK) || (is_alive == 0U))
  {
    char line[64];
    snprintf(line, sizeof(line), "#TOF_INIT:ALIVE_FAIL,STATUS=%u,ALIVE=%u\r\n",
             (unsigned int)status,
             (unsigned int)is_alive);
    (void)line;
    return HAL_ERROR;
  }

  status = vl53l5cx_init(&tof_dev);
  if (status != VL53L5CX_STATUS_OK)
  {
    char line[56];
    snprintf(line, sizeof(line), "#TOF_INIT:FIRMWARE_FAIL,STATUS=%u\r\n",
             (unsigned int)status);
    (void)line;
    return HAL_ERROR;
  }

  status = vl53l5cx_set_resolution(&tof_dev, VL53L5CX_RESOLUTION_4X4);
  status |= vl53l5cx_set_ranging_frequency_hz(&tof_dev, 5U);

  status |= vl53l5cx_start_ranging(&tof_dev);
  if (status != VL53L5CX_STATUS_OK)
  {
    char line[56];
    snprintf(line, sizeof(line), "#TOF_INIT:START_FAIL,STATUS=%u\r\n",
             (unsigned int)status);
    (void)line;
    return HAL_ERROR;
  }

  tof_started = 1U;
  tof_calibrated = 0U;
  tof_calibration_start_tick = HAL_GetTick();
  tof_baseline_sum_mm = 0U;
  tof_baseline_samples = 0U;
  tof_baseline_mm = 0U;
  tof_last_poll_tick = HAL_GetTick();
  tof_last_output_tick = HAL_GetTick();
  tof_calibration_wait_reported = 0U;
  memset(&tof_status, 0, sizeof(tof_status));

  return HAL_OK;
}

void TOF_App_Process(void)
{
  uint8_t status;
  uint8_t is_ready = 0U;
  uint16_t ground_distance = 0U;
  uint8_t valid_count = 0U;
  uint32_t now_tick;
  char line[96];

  if (tof_started == 0U)
  {
    return;
  }

  now_tick = HAL_GetTick();

  if ((now_tick - tof_last_poll_tick) < TOF_POLL_PERIOD_MS)
  {
    return;
  }
  tof_last_poll_tick = now_tick;

  status = vl53l5cx_check_data_ready(&tof_dev, &is_ready);
  if ((status != VL53L5CX_STATUS_OK) || (is_ready == 0U))
  {
    return;
  }

  status = vl53l5cx_get_ranging_data(&tof_dev, &tof_results);
  if (status != VL53L5CX_STATUS_OK)
  {
    (void)status;
    return;
  }

  if (TOF_GetGroundDistance(&ground_distance, &valid_count) == 0U)
  {
    if ((now_tick - tof_last_output_tick) >= TOF_OUTPUT_PERIOD_MS)
    {
      tof_last_output_tick = now_tick;
      if (tof_calibrated == 0U)
      {
        (void)line;
      }
      else
      {
        tof_status.valid = 0U;
        tof_status.state = TOF_GROUND_NORMAL;
        (void)line;
      }
    }
    return;
  }

  if (tof_calibrated == 0U)
  {
    tof_baseline_sum_mm += ground_distance;
    tof_baseline_samples++;

    if (tof_calibration_wait_reported == 0U)
    {
      tof_calibration_wait_reported = 1U;
      (void)line;
    }

    if ((now_tick - tof_calibration_start_tick) >= TOF_CALIBRATION_TIME_MS)
    {
      tof_baseline_mm = (uint16_t)(tof_baseline_sum_mm / tof_baseline_samples);
      tof_calibrated = 1U;
      tof_last_output_tick = now_tick;
      snprintf(line, sizeof(line), "#TOF_BALANCE:DONE,BASE=%u.%ucm,SAMPLES=%u\r\n",
               (unsigned int)(tof_baseline_mm / 10U),
               (unsigned int)(tof_baseline_mm % 10U),
               (unsigned int)tof_baseline_samples);
      (void)line;
    }

    return;
  }

  if ((now_tick - tof_last_output_tick) < TOF_OUTPUT_PERIOD_MS)
  {
    return;
  }
  tof_last_output_tick = now_tick;

  {
    int32_t diff_mm = (int32_t)ground_distance - (int32_t)tof_baseline_mm;
    uint32_t abs_diff_mm = (diff_mm >= 0) ? (uint32_t)diff_mm : (uint32_t)(-diff_mm);
    char sign = (diff_mm >= 0) ? '+' : '-';
    const char *state = "NORMAL";
    const char *protocol = "#NORMAL";

    if (diff_mm > (int32_t)TOF_GROUND_THRESHOLD_MM)
    {
      state = "AOXIAN";
      protocol = "#AOXIAN";
      tof_status.state = TOF_GROUND_AOXIAN;
    }
    else if (diff_mm < -(int32_t)TOF_GROUND_THRESHOLD_MM)
    {
      state = "TUQI";
      protocol = "#TUQI";
      tof_status.state = TOF_GROUND_TUQI;
    }

    tof_status.valid = 1U;
    tof_status.ground_mm = ground_distance;
    tof_status.baseline_mm = tof_baseline_mm;
    tof_status.diff_mm = diff_mm;
    tof_status.abs_diff_mm = abs_diff_mm;
    if (protocol[1] == 'N')
    {
      tof_status.state = TOF_GROUND_NORMAL;
      snprintf(line, sizeof(line),
               "GROUND:%u.%ucm BASE:%u.%ucm DIFF:%c%lu.%lucm VALID:%u STATE:%s\r\n#NORMAL\r\n",
               (unsigned int)(ground_distance / 10U),
               (unsigned int)(ground_distance % 10U),
               (unsigned int)(tof_baseline_mm / 10U),
               (unsigned int)(tof_baseline_mm % 10U),
               sign,
               (unsigned long)(abs_diff_mm / 10U),
               (unsigned long)(abs_diff_mm % 10U),
               (unsigned int)valid_count,
               state);
    }
    else
    {
      snprintf(line, sizeof(line),
               "GROUND:%u.%ucm BASE:%u.%ucm DIFF:%c%lu.%lucm VALID:%u STATE:%s\r\n%s:%lu.%lucm\r\n",
               (unsigned int)(ground_distance / 10U),
               (unsigned int)(ground_distance % 10U),
               (unsigned int)(tof_baseline_mm / 10U),
               (unsigned int)(tof_baseline_mm % 10U),
               sign,
               (unsigned long)(abs_diff_mm / 10U),
               (unsigned long)(abs_diff_mm % 10U),
               (unsigned int)valid_count,
               state,
               protocol,
               (unsigned long)(abs_diff_mm / 10U),
               (unsigned long)(abs_diff_mm % 10U));
    }
    (void)line;
  }
}

void TOF_GetStatus(TOF_Status_t *status)
{
  if (status == NULL)
  {
    return;
  }

  *status = tof_status;
}

static void TOF_Print(const char *text)
{
  UART1_SharedWriteString(text);
}

static void TOF_I2C_Scan(void)
{
  uint8_t address;
  uint8_t found = 0U;
  char line[40];
  GPIO_PinState scl_state;
  GPIO_PinState sda_state;

  scl_state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
  sda_state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);
  snprintf(line, sizeof(line), "#I2C_LINES:SCL=%u,SDA=%u\r\n",
           (unsigned int)(scl_state == GPIO_PIN_SET),
           (unsigned int)(sda_state == GPIO_PIN_SET));
  (void)line;
  for (address = 1U; address < 0x7FU; address++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(address << 1), 1U, 10U) == HAL_OK)
    {
      found++;
      snprintf(line, sizeof(line), "#I2C_ADDR:0x%02X\r\n", (unsigned int)address);
      (void)line;
    }
  }

  if (found == 0U)
  {
    (void)found;
  }
  else
  {
    snprintf(line, sizeof(line), "#I2C_SCAN:DONE,COUNT=%u\r\n", (unsigned int)found);
    (void)line;
  }
}

static void TOF_I2C_BusRecover(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  uint8_t i;

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C1_CLK_ENABLE();

  __HAL_RCC_I2C1_FORCE_RESET();
  __HAL_RCC_I2C1_RELEASE_RESET();

  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(2U);

  for (i = 0U; i < 9U; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1U);
  }

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(2U);
}

static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  HAL_I2C_DeInit(&hi2c1);
  TOF_I2C_BusRecover();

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
}

static uint8_t TOF_GetGroundDistance(uint16_t *distance_mm, uint8_t *valid_count)
{
  static const uint8_t ground_roi[] = {9U, 10U, 13U, 14U};
  uint16_t values[VL53L5CX_RESOLUTION_4X4];
  uint8_t count = 0U;
  uint8_t i;

  for (i = 0U; i < (uint8_t)(sizeof(ground_roi) / sizeof(ground_roi[0])); i++)
  {
    uint8_t zone = ground_roi[i];
    uint8_t target_status = tof_results.target_status[zone];
    int16_t distance = tof_results.distance_mm[zone];

    if (((target_status == TOF_VALID_STATUS_1) || (target_status == TOF_VALID_STATUS_2)) && (distance > 0))
    {
      values[count++] = (uint16_t)distance;
    }
  }

  if (count == 0U)
  {
    uint8_t zone;

    for (zone = 0U; zone < VL53L5CX_RESOLUTION_4X4; zone++)
    {
      uint8_t target_status = tof_results.target_status[zone];
      int16_t distance = tof_results.distance_mm[zone];

      if (((target_status == TOF_VALID_STATUS_1) || (target_status == TOF_VALID_STATUS_2)) && (distance > 0))
      {
        values[count++] = (uint16_t)distance;
      }
    }
  }

  if (count == 0U)
  {
    *valid_count = 0U;
    return 0U;
  }

  *distance_mm = TOF_GetMedian(values, count);
  *valid_count = count;
  return 1U;
}

static uint16_t TOF_GetMedian(uint16_t *values, uint8_t count)
{
  uint8_t i;

  for (i = 1U; i < count; i++)
  {
    uint16_t key = values[i];
    int8_t j = (int8_t)i - 1;

    while ((j >= 0) && (values[j] > key))
    {
      values[j + 1] = values[j];
      j--;
    }

    values[j + 1] = key;
  }

  if ((count & 1U) == 0U)
  {
    return (uint16_t)(((uint32_t)values[(count / 2U) - 1U] + values[count / 2U]) / 2U);
  }

  return values[count / 2U];
}

static int32_t TOF_GetTick(void)
{
  return (int32_t)HAL_GetTick();
}

static int32_t TOF_I2C_Write(uint16_t dev_addr, uint16_t reg_addr, uint8_t *data, uint16_t size)
{
  uint32_t timeout = (size > 1024U) ? TOF_I2C_LONG_TIMEOUT_MS : TOF_I2C_SHORT_TIMEOUT_MS;

  if (HAL_I2C_Mem_Write(&hi2c1, dev_addr, reg_addr, I2C_MEMADD_SIZE_16BIT, data, size, timeout) == HAL_OK)
  {
    return 0;
  }

  return -1;
}

static int32_t TOF_I2C_Read(uint16_t dev_addr, uint16_t reg_addr, uint8_t *data, uint16_t size)
{
  uint32_t timeout = (size > 1024U) ? TOF_I2C_LONG_TIMEOUT_MS : TOF_I2C_SHORT_TIMEOUT_MS;

  if (HAL_I2C_Mem_Read(&hi2c1, dev_addr, reg_addr, I2C_MEMADD_SIZE_16BIT, data, size, timeout) == HAL_OK)
  {
    return 0;
  }

  return -1;
}
