#include "a_comm.h"

#include <stdio.h>

#include "gps.h"
#include "imu_jy61p_app.h"
#include "tof_app.h"
#include "ultrasonic.h"
#include "uart1_shared.h"

#define ACOMM_OBSTACLE_MIN_MM       250U
#define ACOMM_OBSTACLE_THRESHOLD_MM 2000U
#define ACOMM_OBSTACLE_REPEAT_MS    3000U
#define ACOMM_GROUND_REPEAT_MS      3000U
#define ACOMM_FALL_REPEAT_MS        5000U
#define ACOMM_POS_PERIOD_MS         60000U

static uint8_t last_obstacle_active;
static uint32_t last_obstacle_distance_mm;
static uint32_t last_obstacle_send_ms;
static TOF_GroundState_t last_ground_state;
static uint32_t last_ground_send_ms;
static uint8_t last_fall_active;
static uint32_t last_fall_send_ms;
static uint32_t last_pos_send_ms;

static void AComm_SendObstacle(uint32_t distance_mm);
static void AComm_SendGroundEvent(const TOF_Status_t *status);
static void AComm_SendFall(void);
static void AComm_SendPosition(void);
static void AComm_FormatPosition(const GPS_Fix_t *fix, char *line, uint16_t line_size);
static void AComm_FormatCoordE7(char *out, uint16_t out_size, int32_t coord_e7);

void AComm_Init(void)
{
  UART1_SharedInit();
  UART1_SharedWriteString("BOOT,STM32F407_UART_READY\r\n");
  last_obstacle_active = 0U;
  last_obstacle_distance_mm = 0U;
  last_obstacle_send_ms = 0U;
  last_ground_state = TOF_GROUND_NORMAL;
  last_ground_send_ms = 0U;
  last_fall_active = 0U;
  last_fall_send_ms = 0U;
  last_pos_send_ms = HAL_GetTick() - ACOMM_POS_PERIOD_MS;
}

void AComm_TaskStep(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t fallen = 0U;
  uint16_t tilt10 = 0U;
  Ultrasonic_Status_t ultrasonic_status;
  TOF_Status_t tof_status;

  IMU_JY61P_GetStatus(&fallen, &tilt10);
  if (fallen != 0U)
  {
    if ((last_fall_active == 0U) || ((now - last_fall_send_ms) >= ACOMM_FALL_REPEAT_MS))
    {
      AComm_SendFall();
      AComm_SendPosition();
      last_fall_send_ms = now;
    }
    last_fall_active = 1U;
    return;
  }
  last_fall_active = 0U;

  Ultrasonic_GetStatus(&ultrasonic_status);
  if ((ultrasonic_status.has_nearest != 0U) &&
      (ultrasonic_status.nearest_mm >= ACOMM_OBSTACLE_MIN_MM) &&
      (ultrasonic_status.nearest_mm < ACOMM_OBSTACLE_THRESHOLD_MM))
  {
    uint32_t diff = (ultrasonic_status.nearest_mm > last_obstacle_distance_mm) ?
                    (ultrasonic_status.nearest_mm - last_obstacle_distance_mm) :
                    (last_obstacle_distance_mm - ultrasonic_status.nearest_mm);

    if ((last_obstacle_active == 0U) || (diff >= 100U) ||
        ((now - last_obstacle_send_ms) >= ACOMM_OBSTACLE_REPEAT_MS))
    {
      AComm_SendObstacle(ultrasonic_status.nearest_mm);
      AComm_SendPosition();
      last_obstacle_send_ms = now;
      last_obstacle_distance_mm = ultrasonic_status.nearest_mm;
    }
    last_obstacle_active = 1U;
  }
  else
  {
    last_obstacle_active = 0U;
  }

  TOF_GetStatus(&tof_status);
  if ((tof_status.valid != 0U) && (tof_status.state != TOF_GROUND_NORMAL))
  {
    if ((tof_status.state != last_ground_state) ||
        ((now - last_ground_send_ms) >= ACOMM_GROUND_REPEAT_MS))
    {
      AComm_SendGroundEvent(&tof_status);
      AComm_SendPosition();
      last_ground_send_ms = now;
    }
  }
  last_ground_state = tof_status.state;

  if ((now - last_pos_send_ms) >= ACOMM_POS_PERIOD_MS)
  {
    AComm_SendPosition();
    last_pos_send_ms = now;
  }
}

static void AComm_SendObstacle(uint32_t distance_mm)
{
  char line[24];
  snprintf(line, sizeof(line), "OBS,%lu.%02lu\r\n",
           (unsigned long)(distance_mm / 1000U),
           (unsigned long)((distance_mm % 1000U) / 10U));
  UART1_SharedWriteString(line);
}

static void AComm_SendGroundEvent(const TOF_Status_t *status)
{
  char line[32];
  const char *type = (status->state == TOF_GROUND_TUQI) ? "TUQI" : "AOXIAN";
  uint32_t diff_mm = status->abs_diff_mm;

  snprintf(line, sizeof(line), "%s,%lu.%02lu\r\n",
           type,
           (unsigned long)(diff_mm / 1000U),
           (unsigned long)((diff_mm % 1000U) / 10U));
  UART1_SharedWriteString(line);
}

static void AComm_SendFall(void)
{
  UART1_SharedWriteString("FALL\r\n");
}

static void AComm_SendPosition(void)
{
  GPS_Fix_t fix;
  char line[72];

  (void)GPS_GetFix(&fix);
  AComm_FormatPosition(&fix, line, sizeof(line));
  UART1_SharedWriteString(line);
}

static void AComm_FormatPosition(const GPS_Fix_t *fix, char *line, uint16_t line_size)
{
  char lat[20];
  char lon[20];

  if ((fix == NULL) || (line == NULL) || (line_size == 0U))
  {
    return;
  }

  if (fix->valid == 0U)
  {
    snprintf(line, line_size, "POS,NO_FIX\r\n");
    return;
  }

  AComm_FormatCoordE7(lat, sizeof(lat), fix->latitude_e7);
  AComm_FormatCoordE7(lon, sizeof(lon), fix->longitude_e7);
  snprintf(line, line_size, "POS,%s,%s,0.00\r\n", lat, lon);
}

static void AComm_FormatCoordE7(char *out, uint16_t out_size, int32_t coord_e7)
{
  uint32_t abs_value;
  uint32_t whole;
  uint32_t frac6;

  if ((out == NULL) || (out_size == 0U))
  {
    return;
  }

  if (coord_e7 < 0)
  {
    abs_value = (uint32_t)(-coord_e7);
    whole = abs_value / 10000000U;
    frac6 = (abs_value % 10000000U) / 10U;
    snprintf(out, out_size, "-%lu.%06lu", (unsigned long)whole, (unsigned long)frac6);
  }
  else
  {
    abs_value = (uint32_t)coord_e7;
    whole = abs_value / 10000000U;
    frac6 = (abs_value % 10000000U) / 10U;
    snprintf(out, out_size, "%lu.%06lu", (unsigned long)whole, (unsigned long)frac6);
  }
}