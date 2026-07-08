#include "uart1_shared.h"

#include "cmsis_os.h"

#define UART1_BAUDRATE 115200U

static osMutexId uart1_mutex;

void UART1_SharedInit(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  uint32_t pclk;

  if (uart1_mutex == NULL)
  {
    osMutexDef(uart1Mutex);
    uart1_mutex = osMutexCreate(osMutex(uart1Mutex));
  }

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  USART1->CR1 = 0U;
  USART1->CR2 = 0U;
  USART1->CR3 = 0U;
  pclk = HAL_RCC_GetPCLK2Freq();
  USART1->BRR = (pclk + (UART1_BAUDRATE / 2U)) / UART1_BAUDRATE;
  USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void UART1_SharedWriteString(const char *text)
{
  uint32_t timeout;

  if (text == NULL)
  {
    return;
  }

  if ((USART1->CR1 & USART_CR1_UE) == 0U)
  {
    UART1_SharedInit();
  }

  if ((osKernelRunning() != 0) && (uart1_mutex != NULL))
  {
    (void)osMutexWait(uart1_mutex, osWaitForever);
  }

  while (*text != '\0')
  {
    timeout = 100000U;
    while ((USART1->SR & USART_SR_TXE) == 0U)
    {
      if (timeout-- == 0U)
      {
        break;
      }
    }
    if (timeout == 0U)
    {
      break;
    }
    USART1->DR = (uint8_t)(*text++);
  }

  if ((osKernelRunning() != 0) && (uart1_mutex != NULL))
  {
    (void)osMutexRelease(uart1_mutex);
  }
}