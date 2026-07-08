#include "gps_app.h"

#include "cmsis_os.h"
#include "gps.h"

UART_HandleTypeDef huart2;

static uint8_t gps_rx_byte;
static uint32_t gps_last_report_ms;

static void MX_USART2_UART_Init(void);

void GPS_AppInit(void)
{
  GPS_Init();
  MX_USART2_UART_Init();
  gps_last_report_ms = HAL_GetTick();

  if (HAL_UART_Receive_IT(&huart2, &gps_rx_byte, 1U) == HAL_OK)
  {
    (void)gps_last_report_ms;
  }
  else
  {
    (void)gps_last_report_ms;
  }
}

void GPS_AppTaskStep(void)
{
  /* GPS is parsed continuously; AComm owns the B-side POS output. */
  gps_last_report_ms = HAL_GetTick();
}

void GPS_AppRxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    GPS_ProcessByte(gps_rx_byte);
    HAL_UART_Receive_IT(&huart2, &gps_rx_byte, 1U);
  }
}

void GPS_AppErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UART_Receive_IT(&huart2, &gps_rx_byte, 1U);
  }
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;

  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}
