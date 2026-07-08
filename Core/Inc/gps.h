#ifndef __GPS_H
#define __GPS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef struct
{
  uint8_t valid;
  int32_t latitude_e7;
  int32_t longitude_e7;
  uint8_t satellites;
  uint16_t hdop_x10;
  char utc_time[11];
} GPS_Fix_t;

typedef struct
{
  uint32_t rx_bytes;
  uint32_t nmea_sentences;
  uint32_t gga_sentences;
  uint32_t last_rx_ms;
  uint8_t fix_valid;
  uint8_t satellites;
} GPS_Debug_t;

void GPS_Init(void);
void GPS_ProcessByte(uint8_t byte);
uint8_t GPS_GetFix(GPS_Fix_t *fix);
void GPS_FormatFix(const GPS_Fix_t *fix, char *buffer, uint16_t buffer_size);
void GPS_GetDebug(GPS_Debug_t *debug);

#ifdef __cplusplus
}
#endif

#endif /* __GPS_H */
