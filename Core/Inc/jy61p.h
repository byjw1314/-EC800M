#ifndef __JY61P_H
#define __JY61P_H

#include "stm32f4xx_hal.h"

typedef enum
{
  CANE_NORMAL = 0,
  CANE_TILTED,
  CANE_FALLEN
} CaneState_t;

typedef struct
{
  float ax, ay, az;
  float roll, pitch, yaw;
  float acceleration_g;
  float tilt_deg;
  uint32_t last_frame_ms;
  uint8_t data_valid;
  CaneState_t state;
} JY61P_Data_t;

void JY61P_Init(UART_HandleTypeDef *huart);
void JY61P_RxByte(uint8_t byte);
void JY61P_Process(uint32_t now_ms);
const JY61P_Data_t *JY61P_GetData(void);
uint8_t JY61P_IsCalibrated(void);
const char *JY61P_StateName(CaneState_t state);

#endif
