#include "jy61p.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>

/* Smart-cane thresholds. Tune these after mounting and field tests. */
#define CALIBRATION_TIME_MS       5000U
#define TILT_THRESHOLD_DEG        25.0f
#define TILT_CONFIRM_MS           700U
#define FALL_TILT_DEG             45.0f
#define FALL_TILT_CONFIRM_MS      1200U
#define IMPACT_THRESHOLD_G        2.30f
#define FREE_FALL_THRESHOLD_G     0.45f
#define MOTION_DELTA_G             0.12f
#define EVENT_WINDOW_MS           4000U
#define RECOVERY_TILT_DEG         15.0f
#define RECOVERY_CONFIRM_MS       5000U
#define DATA_TIMEOUT_MS           1000U
#define JY61P_POWER_ON_DELAY_MS   800U
#define CONFIG_RETRY_MS           1000U

static JY61P_Data_t imu;
static UART_HandleTypeDef *jy61p_uart;
static uint8_t frame[11];
static uint8_t frame_pos;
static uint32_t start_ms;
static uint32_t last_config_ms;
static uint32_t calibration_samples;
static float baseline_roll_sum;
static float baseline_pitch_sum;
static float baseline_roll;
static float baseline_pitch;
static uint8_t config_confirmed;
static uint8_t calibration_started;
static uint8_t calibrated;
static uint32_t tilt_since;
static uint32_t fall_tilt_since;
static uint32_t recovery_since;
static uint32_t motion_event_ms;

static void jy61p_delay_ms(uint32_t ms)
{
  if (osKernelRunning() != 0)
  {
    (void)osDelay(ms);
  }
  else
  {
    HAL_Delay(ms);
  }
}

static void configure_fast_output(UART_HandleTypeDef *huart)
{
  /* WIT/JY61P register protocol:
     unlock, output only acceleration+angle (RSW=0x000A), rate=20 Hz.
     The save command stores the output mode in the module so it starts
     streaming immediately on later power-ups. */
  static const uint8_t unlock[] = {0xFF, 0xAA, 0x69, 0x88, 0xB5};
  static const uint8_t output[] = {0xFF, 0xAA, 0x02, 0x0A, 0x00};
  static const uint8_t rate[]   = {0xFF, 0xAA, 0x03, 0x07, 0x00};
  static const uint8_t save[]   = {0xFF, 0xAA, 0x00, 0x00, 0x00};

  HAL_UART_Transmit(huart, (uint8_t *)unlock, sizeof(unlock), 20);
  jy61p_delay_ms(100);
  HAL_UART_Transmit(huart, (uint8_t *)output, sizeof(output), 20);
  jy61p_delay_ms(50);
  HAL_UART_Transmit(huart, (uint8_t *)rate, sizeof(rate), 20);
  jy61p_delay_ms(50);
  HAL_UART_Transmit(huart, (uint8_t *)save, sizeof(save), 20);
  jy61p_delay_ms(100);
}

static void request_output_config(uint32_t now, uint8_t force)
{
  if (jy61p_uart == NULL) return;
  if (!force && config_confirmed) return;
  if (!force && (now - last_config_ms < CONFIG_RETRY_MS)) return;

  configure_fast_output(jy61p_uart);
  last_config_ms = HAL_GetTick();
}

static void reset_reference(uint32_t now)
{
  frame_pos = 0;
  start_ms = now;
  calibration_samples = 0;
  baseline_roll_sum = 0.0f;
  baseline_pitch_sum = 0.0f;
  baseline_roll = 0.0f;
  baseline_pitch = 0.0f;
  calibration_started = 0;
  calibrated = 0;
  tilt_since = 0;
  fall_tilt_since = 0;
  recovery_since = 0;
  motion_event_ms = 0;
  imu.tilt_deg = 0.0f;
  imu.state = CANE_NORMAL;
}

static int16_t le_i16(const uint8_t *p)
{
  return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static float angle_difference(float angle, float reference)
{
  float d = angle - reference;
  while (d > 180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

static void decode_frame(const uint8_t *f)
{
  uint8_t i;
  uint8_t sum = 0;
  for (i = 0; i < 10; ++i) sum = (uint8_t)(sum + f[i]);
  if (sum != f[10]) return;

  if (f[1] == 0x51)
  {
    imu.ax = (float)le_i16(&f[2]) * 16.0f / 32768.0f;
    imu.ay = (float)le_i16(&f[4]) * 16.0f / 32768.0f;
    imu.az = (float)le_i16(&f[6]) * 16.0f / 32768.0f;
    imu.acceleration_g = sqrtf(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az);
    imu.last_frame_ms = HAL_GetTick();
  }
  else if (f[1] == 0x53)
  {
    imu.roll  = (float)le_i16(&f[2]) * 180.0f / 32768.0f;
    imu.pitch = (float)le_i16(&f[4]) * 180.0f / 32768.0f;
    imu.yaw   = (float)le_i16(&f[6]) * 180.0f / 32768.0f;
    imu.last_frame_ms = HAL_GetTick();
    imu.data_valid = 1;
    config_confirmed = 1;
  }
}

void JY61P_Init(UART_HandleTypeDef *huart)
{
  memset(&imu, 0, sizeof(imu));
  jy61p_uart = huart;
  reset_reference(HAL_GetTick());
  jy61p_delay_ms(JY61P_POWER_ON_DELAY_MS);
  request_output_config(HAL_GetTick(), 1);
}

void JY61P_RxByte(uint8_t byte)
{
  if (frame_pos == 0)
  {
    if (byte == 0x55) frame[frame_pos++] = byte;
    return;
  }

  frame[frame_pos++] = byte;
  if (frame_pos == 2 && (frame[1] < 0x50 || frame[1] > 0x5A))
  {
    frame_pos = (byte == 0x55) ? 1 : 0;
    if (frame_pos) frame[0] = 0x55;
    return;
  }

  if (frame_pos == sizeof(frame))
  {
    decode_frame(frame);
    frame_pos = 0;
  }
}

void JY61P_Process(uint32_t now)
{
  float dr, dp;

  if (!imu.data_valid)
  {
    request_output_config(now, 0);
    return;
  }
  if (now - imu.last_frame_ms > DATA_TIMEOUT_MS)
  {
    imu.data_valid = 0;
    config_confirmed = 0;
    reset_reference(now);
    request_output_config(now, 0);
    return;
  }

  if (!calibrated)
  {
    if (!calibration_started)
    {
      reset_reference(now);
      calibration_started = 1;
    }
    if (now - start_ms < CALIBRATION_TIME_MS)
    {
      baseline_roll_sum += imu.roll;
      baseline_pitch_sum += imu.pitch;
      calibration_samples++;
      return;
    }
    if (calibration_samples == 0) return;
    baseline_roll = baseline_roll_sum / (float)calibration_samples;
    baseline_pitch = baseline_pitch_sum / (float)calibration_samples;
    calibrated = 1;
  }

  dr = angle_difference(imu.roll, baseline_roll);
  dp = angle_difference(imu.pitch, baseline_pitch);
  imu.tilt_deg = sqrtf(dr * dr + dp * dp);
  if (imu.tilt_deg > 90.0f) imu.tilt_deg = 90.0f;

  if (imu.tilt_deg >= FALL_TILT_DEG)
  {
    imu.state = CANE_FALLEN;
    fall_tilt_since = now;
  }
  else
  {
    fall_tilt_since = 0;
  }

  if (imu.state != CANE_FALLEN)
  {
    if (imu.tilt_deg >= TILT_THRESHOLD_DEG)
    {
      if (tilt_since == 0) tilt_since = now;
      if (now - tilt_since >= TILT_CONFIRM_MS) imu.state = CANE_TILTED;
    }
    else
    {
      tilt_since = 0;
      imu.state = CANE_NORMAL;
    }
  }
  else if (imu.tilt_deg <= RECOVERY_TILT_DEG)
  {
    if (recovery_since == 0) recovery_since = now;
    if (now - recovery_since >= RECOVERY_CONFIRM_MS)
    {
      imu.state = CANE_NORMAL;
      recovery_since = 0;
      motion_event_ms = 0;
    }
  }
  else
  {
    recovery_since = 0;
  }
}

const JY61P_Data_t *JY61P_GetData(void)
{
  return &imu;
}

uint8_t JY61P_IsCalibrated(void)
{
  return calibrated;
}

const char *JY61P_StateName(CaneState_t state)
{
  if (state == CANE_TILTED) return "TILT";
  if (state == CANE_FALLEN) return "FALL";
  return "NORMAL";
}
