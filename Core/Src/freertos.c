#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "a_comm.h"
#include "gps_app.h"
#include "imu_jy61p_app.h"
#include "main.h"
#include "tof_app.h"
#include "ultrasonic.h"

#define GPS_DIAGNOSTIC_ONLY 0

osThreadId ultrasonicTaskHandle;
osThreadId imuTaskHandle;
osThreadId tofTaskHandle;
osThreadId gpsTaskHandle;
osThreadId aCommTaskHandle;

static void StartUltrasonicTask(void const * argument);
static void StartImuTask(void const * argument);
static void StartTofTask(void const * argument);
static void StartGpsTask(void const * argument);
static void StartACommTask(void const * argument);

void MX_FREERTOS_Init(void)
{
#if GPS_DIAGNOSTIC_ONLY == 0
  osThreadDef(ultrasonicTask, StartUltrasonicTask, osPriorityAboveNormal, 0, 512);
  ultrasonicTaskHandle = osThreadCreate(osThread(ultrasonicTask), NULL);

  osThreadDef(imuTask, StartImuTask, osPriorityNormal, 0, 512);
  imuTaskHandle = osThreadCreate(osThread(imuTask), NULL);

  osThreadDef(tofTask, StartTofTask, osPriorityHigh, 0, 1536);
  tofTaskHandle = osThreadCreate(osThread(tofTask), NULL);

  osThreadDef(gpsTask, StartGpsTask, osPriorityNormal, 0, 512);
  gpsTaskHandle = osThreadCreate(osThread(gpsTask), NULL);

  osThreadDef(aCommTask, StartACommTask, osPriorityAboveNormal, 0, 512);
  aCommTaskHandle = osThreadCreate(osThread(aCommTask), NULL);
#else
  osThreadDef(gpsTask, StartGpsTask, osPriorityNormal, 0, 512);
  gpsTaskHandle = osThreadCreate(osThread(gpsTask), NULL);
#endif
}

static void StartUltrasonicTask(void const * argument)
{
  (void)argument;

  Ultrasonic_AppInit();

  for (;;)
  {
    Ultrasonic_TaskStep();
    osDelay(5);
  }
}

static void StartImuTask(void const * argument)
{
  (void)argument;

  IMU_JY61P_AppInit();

  for (;;)
  {
    IMU_JY61P_TaskStep();
    osDelay(10);
  }
}

static void StartTofTask(void const * argument)
{
  (void)argument;

  osDelay(1000);

  while (TOF_App_Init() != HAL_OK)
  {
    osDelay(3000);
  }

  for (;;)
  {
    TOF_App_Process();
    osDelay(20);
  }
}

static void StartGpsTask(void const * argument)
{
  (void)argument;

  GPS_AppInit();

  for (;;)
  {
    GPS_AppTaskStep();
    osDelay(50);
  }
}

static void StartACommTask(void const * argument)
{
  (void)argument;

  AComm_Init();

  for (;;)
  {
    AComm_TaskStep();
    osDelay(100);
  }
}
