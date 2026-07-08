#ifndef __GPS_APP_H
#define __GPS_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart2;

void GPS_AppInit(void);
void GPS_AppTaskStep(void);
void GPS_AppRxCpltCallback(UART_HandleTypeDef *huart);
void GPS_AppErrorCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* __GPS_APP_H */
