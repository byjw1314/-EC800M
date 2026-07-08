#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum
{
  CANE_NORMAL = 0,
  CANE_OBSTACLE,
  CANE_TURN_LEFT,
  CANE_TURN_RIGHT,
  CANE_STOP,
  CANE_SENSOR_FAULT_BOTH,
  CANE_SENSOR_FAULT_LEFT,
  CANE_SENSOR_FAULT_RIGHT
} CaneDecision;

typedef struct
{
  uint8_t left_valid;
  uint8_t right_valid;
  uint8_t has_nearest;
  uint32_t left_mm;
  uint32_t right_mm;
  uint32_t nearest_mm;
} Ultrasonic_Status_t;

void Ultrasonic_AppInit(void);
void Ultrasonic_TaskStep(void);
void Ultrasonic_GetStatus(Ultrasonic_Status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* __ULTRASONIC_H */
