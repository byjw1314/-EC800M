#include "imu_jy61p_app.h"

#include "cmsis_os.h"
#include "gps_app.h"
#include "jy61p.h"
#include "uart1_shared.h"
#include <stdio.h>

UART_HandleTypeDef huart6;

static uint8_t imu_rx_byte;
static uint32_t last_counted_frame_ms;
static uint32_t last_report_ms;
static uint8_t valid_sample_count;
static uint8_t calibration_start_reported;
static uint8_t calibration_done_reported;

static void MX_USART6_UART_Init(void);
static void UART1_WriteString(const char *s);
static void IMU_Report(const JY61P_Data_t *d);

void IMU_JY61P_AppInit(void)
{
  MX_USART6_UART_Init();
  HAL_UART_Receive_IT(&huart6, &imu_rx_byte, 1);
  JY61P_Init(&huart6);
}

void IMU_JY61P_TaskStep(void)
{
  const JY61P_Data_t *data;
  uint32_t now = HAL_GetTick();
  uint8_t should_report = 0U;

  JY61P_Process(now);
  data = JY61P_GetData();

  if (JY61P_IsCalibrated() == 0U)
  {
    if (calibration_start_reported == 0U)
    {
      (void)now;
      calibration_start_reported = 1U;
    }
    valid_sample_count = 0U;
    last_counted_frame_ms = 0U;
    last_report_ms = now;
    return;
  }

  if (calibration_done_reported == 0U)
  {
    (void)now;
    calibration_done_reported = 1U;
  }

  if (data->data_valid == 0U)
  {
    valid_sample_count = 0U;
    last_counted_frame_ms = 0U;
  }
  else if (data->last_frame_ms != last_counted_frame_ms)
  {
    last_counted_frame_ms = data->last_frame_ms;
    if (valid_sample_count < 3U)
    {
      valid_sample_count++;
    }

    if ((valid_sample_count >= 3U) && ((now - last_report_ms) >= 1000U))
    {
      valid_sample_count = 0U;
      last_report_ms = now;
      should_report = 1U;
    }
  }

  if (should_report != 0U)
  {
    (void)data;
  }
}

static void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;

  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
}

static void IMU_Report(const JY61P_Data_t *d)
{
  char line[96];
  int n;
  int tilt10 = (int)(d->tilt_deg * 10.0f);
  int acc100 = (int)(d->acceleration_g * 100.0f);

  n = snprintf(line, sizeof(line),
               "#IMU:STATE=%s,TILT=%d.%01d,ACC=%d.%02dg%s\r\n",
               JY61P_StateName(d->state),
               tilt10 / 10, (tilt10 < 0 ? -tilt10 : tilt10) % 10,
               acc100 / 100, (acc100 < 0 ? -acc100 : acc100) % 100,
               d->data_valid ? "" : ",NO_DATA");
  if (n > 0)
  {
    UART1_WriteString(line);
  }
}

static void UART1_WriteString(const char *s)
{
  UART1_SharedWriteString(s);
}

void IMU_JY61P_GetStatus(uint8_t *fallen, uint16_t *tilt_deg_x10)
{
  const JY61P_Data_t *data = JY61P_GetData();

  if (fallen != NULL)
  {
    *fallen = ((data->data_valid != 0U) && (data->state == CANE_FALLEN)) ? 1U : 0U;
  }
  if (tilt_deg_x10 != NULL)
  {
    *tilt_deg_x10 = (uint16_t)(data->tilt_deg * 10.0f);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    JY61P_RxByte(imu_rx_byte);
    HAL_UART_Receive_IT(&huart6, &imu_rx_byte, 1);
  }
  else if (huart->Instance == USART2)
  {
    GPS_AppRxCpltCallback(huart);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UART_Receive_IT(&huart6, &imu_rx_byte, 1);
  }
  else if (huart->Instance == USART2)
  {
    GPS_AppErrorCallback(huart);
  }
}
