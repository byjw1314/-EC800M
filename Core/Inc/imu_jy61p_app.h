#ifndef __IMU_JY61P_APP_H
#define __IMU_JY61P_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart6;

void IMU_JY61P_AppInit(void);
void IMU_JY61P_TaskStep(void);
void IMU_JY61P_GetStatus(uint8_t *fallen, uint16_t *tilt_deg_x10);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_JY61P_APP_H */
