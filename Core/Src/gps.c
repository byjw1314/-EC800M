#include "gps.h"

#include <string.h>

#define GPS_LINE_MAX_LEN 96U

static char gps_line[GPS_LINE_MAX_LEN];
static uint16_t gps_line_index;
static GPS_Fix_t latest_fix;
static GPS_Debug_t gps_debug;
static volatile uint8_t fix_updated;

static uint8_t gps_parse_gga(char *sentence);
static char *gps_next_field(char **cursor);
static uint8_t gps_parse_coord(const char *value, const char *hemisphere,
                               uint8_t degree_digits, int32_t *out_e7);
static uint32_t gps_parse_uint(const char *text);
static void gps_copy_time(char *dst, const char *src);
static void gps_append_int(char **out, uint16_t *left, int32_t value);
static void gps_append_text(char **out, uint16_t *left, const char *text);
static void gps_append_coord(char **out, uint16_t *left, int32_t coord_e7);

void GPS_Init(void)
{
  gps_line_index = 0U;
  memset(&latest_fix, 0, sizeof(latest_fix));
  memset(&gps_debug, 0, sizeof(gps_debug));
  fix_updated = 0U;
}

void GPS_ProcessByte(uint8_t byte)
{
  gps_debug.rx_bytes++;
  gps_debug.last_rx_ms = HAL_GetTick();

  if (byte == '$')
  {
    gps_line_index = 0U;
    gps_line[gps_line_index++] = (char)byte;
    return;
  }

  if (gps_line_index == 0U)
  {
    return;
  }

  if ((byte == '\n') || (byte == '\r'))
  {
    if (gps_line_index > 6U)
    {
      gps_line[gps_line_index] = '\0';
      gps_debug.nmea_sentences++;
      if (gps_parse_gga(gps_line) != 0U)
      {
        fix_updated = 1U;
      }
    }
    gps_line_index = 0U;
    return;
  }

  if (gps_line_index < (GPS_LINE_MAX_LEN - 1U))
  {
    gps_line[gps_line_index++] = (char)byte;
  }
  else
  {
    gps_line_index = 0U;
  }
}

uint8_t GPS_GetFix(GPS_Fix_t *fix)
{
  uint8_t updated;

  if (fix == 0)
  {
    return 0U;
  }

  __disable_irq();
  *fix = latest_fix;
  updated = fix_updated;
  fix_updated = 0U;
  __enable_irq();

  return updated;
}

void GPS_GetDebug(GPS_Debug_t *debug)
{
  if (debug == 0)
  {
    return;
  }

  __disable_irq();
  *debug = gps_debug;
  __enable_irq();
}

void GPS_FormatFix(const GPS_Fix_t *fix, char *buffer, uint16_t buffer_size)
{
  char *out = buffer;
  uint16_t left = buffer_size;

  if ((fix == 0) || (buffer == 0) || (buffer_size == 0U))
  {
    return;
  }

  buffer[0] = '\0';

  if (fix->valid == 0U)
  {
    gps_append_text(&out, &left, "#GPS:NO_FIX\r\n");
    return;
  }

  gps_append_text(&out, &left, "#GPS:");
  gps_append_coord(&out, &left, fix->latitude_e7);
  gps_append_text(&out, &left, ",");
  gps_append_coord(&out, &left, fix->longitude_e7);
  gps_append_text(&out, &left, ",SAT=");
  gps_append_int(&out, &left, fix->satellites);
  gps_append_text(&out, &left, ",HDOP=");
  gps_append_int(&out, &left, fix->hdop_x10 / 10U);
  gps_append_text(&out, &left, ".");
  gps_append_int(&out, &left, fix->hdop_x10 % 10U);
  gps_append_text(&out, &left, ",UTC=");
  gps_append_text(&out, &left, fix->utc_time);
  gps_append_text(&out, &left, "\r\n");
}

static uint8_t gps_parse_gga(char *sentence)
{
  char *cursor = sentence;
  char *talker;
  char *utc;
  char *lat;
  char *lat_ns;
  char *lon;
  char *lon_ew;
  char *quality;
  char *satellites;
  char *hdop;
  GPS_Fix_t parsed;

  talker = gps_next_field(&cursor);
  if ((strcmp(talker, "$GPGGA") != 0) && (strcmp(talker, "$GNGGA") != 0) &&
      (strcmp(talker, "$BDGGA") != 0))
  {
    return 0U;
  }

  gps_debug.gga_sentences++;

  utc = gps_next_field(&cursor);
  lat = gps_next_field(&cursor);
  lat_ns = gps_next_field(&cursor);
  lon = gps_next_field(&cursor);
  lon_ew = gps_next_field(&cursor);
  quality = gps_next_field(&cursor);
  satellites = gps_next_field(&cursor);
  hdop = gps_next_field(&cursor);

  memset(&parsed, 0, sizeof(parsed));
  gps_copy_time(parsed.utc_time, utc);
  parsed.valid = (gps_parse_uint(quality) > 0U) ? 1U : 0U;
  parsed.satellites = (uint8_t)gps_parse_uint(satellites);
  parsed.hdop_x10 = (uint16_t)gps_parse_uint(hdop);
  gps_debug.fix_valid = parsed.valid;
  gps_debug.satellites = parsed.satellites;

  while ((*hdop >= '0') && (*hdop <= '9'))
  {
    hdop++;
  }
  if (*hdop == '.')
  {
    hdop++;
    if ((*hdop >= '0') && (*hdop <= '9'))
    {
      parsed.hdop_x10 = (uint16_t)((parsed.hdop_x10 * 10U) +
                                   (uint16_t)(*hdop - '0'));
    }
    else
    {
      parsed.hdop_x10 = (uint16_t)(parsed.hdop_x10 * 10U);
    }
  }
  else
  {
    parsed.hdop_x10 = (uint16_t)(parsed.hdop_x10 * 10U);
  }

  if (parsed.valid != 0U)
  {
    if ((gps_parse_coord(lat, lat_ns, 2U, &parsed.latitude_e7) == 0U) ||
        (gps_parse_coord(lon, lon_ew, 3U, &parsed.longitude_e7) == 0U))
    {
      parsed.valid = 0U;
    }
  }

  __disable_irq();
  latest_fix = parsed;
  __enable_irq();

  return 1U;
}

static char *gps_next_field(char **cursor)
{
  char *field = *cursor;

  while ((**cursor != ',') && (**cursor != '*') && (**cursor != '\0'))
  {
    (*cursor)++;
  }

  if ((**cursor == ',') || (**cursor == '*'))
  {
    **cursor = '\0';
    (*cursor)++;
  }

  return field;
}

static uint8_t gps_parse_coord(const char *value, const char *hemisphere,
                               uint8_t degree_digits, int32_t *out_e7)
{
  uint32_t degrees = 0U;
  uint32_t minutes = 0U;
  uint32_t fraction = 0U;
  uint32_t fraction_scale = 1U;
  uint8_t i;
  int32_t coord;

  if ((value == 0) || (hemisphere == 0) || (out_e7 == 0))
  {
    return 0U;
  }

  for (i = 0U; i < degree_digits; i++)
  {
    if ((value[i] < '0') || (value[i] > '9'))
    {
      return 0U;
    }
    degrees = (degrees * 10U) + (uint32_t)(value[i] - '0');
  }

  value += degree_digits;
  for (i = 0U; i < 2U; i++)
  {
    if ((value[i] < '0') || (value[i] > '9'))
    {
      return 0U;
    }
    minutes = (minutes * 10U) + (uint32_t)(value[i] - '0');
  }

  value += 2U;
  if (*value == '.')
  {
    value++;
    while ((*value >= '0') && (*value <= '9') && (fraction_scale < 10000000U))
    {
      fraction = (fraction * 10U) + (uint32_t)(*value - '0');
      fraction_scale *= 10U;
      value++;
    }
  }

  coord = (int32_t)((degrees * 10000000U) +
                   ((minutes * 10000000U) / 60U) +
                   (uint32_t)(((uint64_t)fraction * 10000000ULL) /
                              fraction_scale / 60ULL));

  if ((*hemisphere == 'S') || (*hemisphere == 'W'))
  {
    coord = -coord;
  }
  else if ((*hemisphere != 'N') && (*hemisphere != 'E'))
  {
    return 0U;
  }

  *out_e7 = coord;
  return 1U;
}

static uint32_t gps_parse_uint(const char *text)
{
  uint32_t value = 0U;

  while ((text != 0) && (*text >= '0') && (*text <= '9'))
  {
    value = (value * 10U) + (uint32_t)(*text - '0');
    text++;
  }

  return value;
}

static void gps_copy_time(char *dst, const char *src)
{
  uint8_t i;

  for (i = 0U; i < 10U; i++)
  {
    if ((src == 0) || (src[i] == '\0'))
    {
      break;
    }
    dst[i] = src[i];
  }
  dst[i] = '\0';
}

static void gps_append_text(char **out, uint16_t *left, const char *text)
{
  while ((*text != '\0') && (*left > 1U))
  {
    **out = *text;
    (*out)++;
    text++;
    (*left)--;
  }
  **out = '\0';
}

static void gps_append_int(char **out, uint16_t *left, int32_t value)
{
  char temp[12];
  char digit[2];
  uint8_t index = 0U;
  uint8_t negative = 0U;
  uint32_t unsigned_value;

  if (value < 0)
  {
    negative = 1U;
    unsigned_value = (uint32_t)(-value);
  }
  else
  {
    unsigned_value = (uint32_t)value;
  }

  do
  {
    temp[index++] = (char)('0' + (unsigned_value % 10U));
    unsigned_value /= 10U;
  } while ((unsigned_value > 0U) && (index < sizeof(temp)));

  if (negative != 0U)
  {
    gps_append_text(out, left, "-");
  }

  while (index > 0U)
  {
    digit[0] = temp[--index];
    digit[1] = '\0';
    gps_append_text(out, left, digit);
  }
}

static void gps_append_coord(char **out, uint16_t *left, int32_t coord_e7)
{
  char digit[2];
  int32_t whole;
  int32_t fraction;
  int32_t divider = 1000000;

  if (coord_e7 < 0)
  {
    gps_append_text(out, left, "-");
    coord_e7 = -coord_e7;
  }

  whole = coord_e7 / 10000000;
  fraction = coord_e7 % 10000000;

  gps_append_int(out, left, whole);
  gps_append_text(out, left, ".");

  while (divider > 0)
  {
    digit[0] = (char)('0' + (fraction / divider));
    digit[1] = '\0';
    gps_append_text(out, left, digit);
    fraction %= divider;
    divider /= 10;
  }
}
