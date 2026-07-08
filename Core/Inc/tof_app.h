#ifndef TOF_APP_H
#define TOF_APP_H

#include "main.h"

typedef enum
{
  TOF_GROUND_NORMAL = 0,
  TOF_GROUND_TUQI,
  TOF_GROUND_AOXIAN
} TOF_GroundState_t;

typedef struct
{
  uint8_t valid;
  TOF_GroundState_t state;
  uint16_t ground_mm;
  uint16_t baseline_mm;
  int32_t diff_mm;
  uint32_t abs_diff_mm;
} TOF_Status_t;

HAL_StatusTypeDef TOF_App_Init(void);
void TOF_App_Process(void);
void TOF_GetStatus(TOF_Status_t *status);

#endif /* TOF_APP_H */
