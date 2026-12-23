// Copyright 2020 <Zach Whitehead>
// OpenPPG
#include "Arduino.h"
#include "sp140/device_settings.h"
#include "sp140/time_utils.h"
#include "sp140/ble/ota_service.h"
#include "esp_ota_ops.h"

#include <cmath>

#include "../../inc/sp140/esp32s3-config.h"
#include "../../inc/sp140/structs.h"  // data structs
#include "../../inc/sp140/utilities.h"
#include <Adafruit_NeoPixel.h>  // RGB LED
#include <ArduinoJson.h>
#include <CircularBuffer.hpp>  // smooth out readings
#include <SPI.h>
#include <Wire.h>

// ESP32S3 (CAN) specific libraries here
#include "esp_task_wdt.h"

#include "../../inc/sp140/alert_display.h"
#include "../../inc/sp140/altimeter.h"
#include "../../inc/sp140/system_monitors.h"
#include "../../inc/sp140/task_timing.h"
#include "../../inc/sp140/ble.h"
#include "../../inc/sp140/ble/ble_core.h"
#include "../../inc/sp140/ble/ble_utils.h"
#include "../../inc/sp140/ble/config_service.h"
#include "../../inc/sp140/ble/fastlink_service.h"
#include "../../inc/sp140/bms.h"
#include "../../inc/sp140/climb_efficiency.h"
#include "../../inc/sp140/monitor_config.h"
#include "../../inc/sp140/thermal_headroom.h"
#include "../../inc/sp140/esc.h"
#include "../../inc/sp140/esc_config_relay.h"
#include "../../inc/sp140/esc_flasher_relay.h"
#include "../../inc/sp140/globals.h"  // device config
#include "../../inc/sp140/lvgl/lvgl_alerts.h"
#include "../../inc/sp140/lvgl/lvgl_climb_efficiency.h"
#include "../../inc/sp140/lvgl/lvgl_core.h"
#include "../../inc/sp140/lvgl/lvgl_main_screen.h"
#include "../../inc/sp140/lvgl/lvgl_updates.h"
#include "sp140/lvgl/lvgl_ota.h"
#include "../../inc/sp140/simple_monitor.h"
#include "../../inc/sp140/telemetry_hub.h"

#include "../../inc/sp140/buzzer.h"
#include "../../inc/sp140/device_state.h"
#include "../../inc/sp140/diagnostics.h"
#ifdef OPENPPG_FACTORY_QC
#include "../../inc/sp140/first_boot_qc.h"
#endif  // OPENPPG_FACTORY_QC
#include "../../inc/sp140/led.h"
#include "../../inc/sp140/mode.h"
#include "../../inc/sp140/throttle.h"
#include "../../inc/sp140/vibration_pwm.h"

// FreeRTOS task utilities for stack watermark logging
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// Forward declarations
void disarmSystem();
bool armSystem();
void afterCruiseEnd();
void setupTasks();
void createAllSyncPrimitives();
void audioTask(void* parameter);
void webSerialTask(void* parameter);
void toggleArm();
void toggleCruise();
void syncESCTelemetry();

// Global variable for shared SPI
SPIClass *hardwareSPI = nullptr;

// Store CS pins as globals to avoid accessing protected members
int8_t displayCS = -1;
int8_t bmsCS = MCP_CS;

#define BUTTON_DEBOUNCE_TIME_MS 50
#define FIRST_CLICK_MAX_HOLD_MS                                                \
  500  // Maximum time for first click to be considered a click
#define SECOND_HOLD_TIME_MS 2000  // How long to hold on second press to arm
#define CRUISE_HOLD_TIME_MS 2000
#define BUTTON_SEQUENCE_TIMEOUT_MS 1500  // Time window for arm/disarm sequence
#define PERFORMANCE_MODE_HOLD_MS 3000  // Longer hold time for performance mode
#define BLE_PAIRING_HOLD_MS 10000      // Hold duration to enter BLE pairing mode

// Throttle control constants (incl. CRUISE_MAX_PWM) are in inc/sp140/throttle.h
#define CRUISE_DISENGAGE_POT_THRESHOLD_PERCENTAGE                              \
  0.80  // Current pot must be >= this % of activation value to disengage
#define CRUISE_DISENGAGE_GRACE_PERIOD_MS                                       \
  2000  // Delay before checking pot disengagement after cruise activation

// Button state tracking
volatile bool buttonPressed = false;
volatile uint32_t buttonPressStartTime = 0;
volatile uint32_t buttonReleaseStartTime = 0;
volatile bool armSequenceStarted = false;
TaskHandle_t buttonTaskHandle = NULL;

UBaseType_t uxCoreAffinityMask0 = (1 << 0);  // Core 0
UBaseType_t uxCoreAffinityMask1 = (1 << 1);  // Core 1

HardwareConfig board_config;
bool bmsCanInitialized = false;
bool escTwaiInitialized = false;

UnifiedBatteryData unifiedBatteryData = {0.0f, 0.0f, 0.0f, 0.0f};  // volts, amps, power, soc

// Throttle PWM smoothing buffer is managed in throttle.cpp

Adafruit_NeoPixel pixels(1, 21, NEO_GRB + NEO_KHZ800);
uint32_t led_color = STATUS_LED_RED;  // current LED color

// Global variable for device state
volatile DeviceState currentState = DISARMED;

SemaphoreHandle_t stateMutex;
SemaphoreHandle_t lvglMutex;

// WebSerial worker
TaskHandle_t webSerialTaskHandle = NULL;

// Variable to track the current screen page
ScreenPage currentScreenPage = MAIN_SCREEN;

// Function to switch screen pages safely
void switchScreenPage(ScreenPage newPage) {
  if (xSemaphoreTake(lvglMutex, portMAX_DELAY) == pdTRUE) {
    currentScreenPage = newPage;
    // Potentially add code here to initialize the new screen if needed
    xSemaphoreGive(lvglMutex);
  } else {
    USBSerial.println("Failed to acquire LVGL mutex for screen switch");
  }
}

// -----------------------------------------------
// Periodic FreeRTOS stack high-watermark logger
// -----------------------------------------------
// Forward declarations for task handles used by the logger
extern TaskHandle_t blinkLEDTaskHandle;
extern TaskHandle_t throttleTaskHandle;
extern TaskHandle_t watchdogTaskHandle;
extern TaskHandle_t uiTaskHandle;
extern TaskHandle_t bmsTaskHandle;
extern TaskHandle_t monitoringTaskHandle;
extern TaskHandle_t audioTaskHandle;
extern TaskHandle_t webSerialTaskHandle;
extern TaskHandle_t buttonTaskHandle;
extern TaskHandle_t vibeTaskHandle;

// Forward declarations for tasks defined in other compilation units
extern void vibeTask(void *parameter);
extern void buttonHandlerTask(void *parameter);

void changeDeviceState(DeviceState newState) {
  DeviceState oldState;

  // Fast critical section — update state, then release immediately. Side effects
  // (NVS writes, queue sends, melodies, I2C) run OUTSIDE the mutex to prevent
  // blocking other tasks that read currentState. BLE notify is handled in
  // bleNotifyTask.
  if (xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE) {
    oldState = currentState;
    currentState = newState;

    xSemaphoreGive(stateMutex);
  } else {
    return;  // Should never happen with portMAX_DELAY
  }

  // Side effects outside the mutex
  USBSerial.print("Device State Changed to: ");
  switch (newState) {
  case DISARMED:
    USBSerial.println("DISARMED");
    break;
  case ARMED:
    USBSerial.println("ARMED");
    break;
  case ARMED_CRUISING:
    USBSerial.println("ARMED_CRUISING");
    break;
  }

  // Handle state transition actions
  switch (newState) {
  case DISARMED:
    disarmSystem();
    break;
  case ARMED:
    if (oldState == DISARMED) {
      armSystem();
    } else if (oldState == ARMED_CRUISING) {
      afterCruiseEnd();
    }
    break;
  case ARMED_CRUISING:
    // Cruise references are recorded in toggleCruise() before the state
    // change, and the throttle task latches its own output on entry, so
    // there is nothing left to do here.
    break;
  }
}

uint32_t armedAtMillis = 0;
uint32_t cruisedAtMillisMilis = 0;
unsigned long armedSecs = 0;

TaskHandle_t blinkLEDTaskHandle = NULL;
TaskHandle_t throttleTaskHandle = NULL;
TaskHandle_t watchdogTaskHandle = NULL;
TaskHandle_t uiTaskHandle = NULL;
TaskHandle_t bmsTaskHandle = NULL;
TaskHandle_t vibeTaskHandle = NULL;       // Vibration motor task
TaskHandle_t monitoringTaskHandle = NULL;  // Sensor monitoring task
TaskHandle_t ctrlSensorTaskHandle = NULL;
TaskHandle_t bleNotifyTaskHandle = NULL;

QueueHandle_t melodyQueue = NULL;
TaskHandle_t audioTaskHandle = NULL;

QueueHandle_t throttleUpdateQueue = NULL;
QueueHandle_t vibeQueue = NULL;  // Vibration motor queue

// Output the throttle task last commanded while ARMED. Written only by the
// throttle task; read by toggleCruise() to gate cruise activation.
static volatile uint16_t armedOutputPwm = ESC_MIN_PWM;

unsigned long lastDisarmTime = 0;
const unsigned long DISARM_COOLDOWN = 500;  // 500ms cooldown

// Timestamps updated by core tasks for watchdog monitoring
volatile uint32_t lastThrottleRunMs = 0;
volatile uint32_t lastUiRunMs = 0;
volatile uint32_t lastBmsRunMs = 0;

#pragma message "Warning: OpenPPG software is in beta"

// Build date/time for logging
const char *buildDate = __DATE__ " " __TIME__;

// Initialize shared SPI and chip select pins
void setupSPI(const HardwareConfig &board_config) {
  USBSerial.println("Setting up SPI bus");

  // Store CS pins
  displayCS = board_config.tft_cs;
  bmsCS = MCP_CS;

  // Configure both CS pins as outputs and set HIGH (deselected)
  pinMode(displayCS, OUTPUT);
  digitalWrite(displayCS, HIGH);

  pinMode(bmsCS, OUTPUT);
  digitalWrite(bmsCS, HIGH);

  // Initialize hardware SPI for use by both display and BMS
  hardwareSPI = new SPIClass(HSPI);
  // Use the board_config pins instead of the defines
  hardwareSPI->begin(board_config.spi_sclk, board_config.spi_miso,
                     board_config.spi_mosi, -1);
}

void watchdogTask(void *parameter) {
#ifndef OPENPPG_DEBUG
  // Register this task with the hardware Task WDT; only this task feeds it
  ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
#endif
  for (;;) {
    diagnosticsRefreshHeartbeat();
#ifndef OPENPPG_DEBUG
    esp_task_wdt_reset();
#endif
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void blinkLEDTask(void *pvParameters) {
  (void)pvParameters;  // this is a standard idiom to avoid compiler warnings
                      // about unused parameters.

  for (;;) {
    blinkLED();                     // call blinkLED function
    vTaskDelay(pdMS_TO_TICKS(500));  // wait for 500ms
  }
  vTaskDelete(NULL);  // should never reach this
}

void throttleTask(void *pvParameters) {
  (void)pvParameters;  // this is a standard idiom to avoid compiler warnings
                      // about unused parameters.

#ifndef OPENPPG_DEBUG
  // Subscribe the safety-critical control loop to the hardware Task Watchdog so
  // a genuine stall of this 50 Hz loop reboots the device into a clean,
  // motor-idle state. Deliberately ONLY this task (and the watchdog task) are
  // watched — a stalled UI or BMS task must NOT reboot a flying device.
  esp_task_wdt_add(NULL);
#endif

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t throttleTicks = pdMS_TO_TICKS(20);  // 50 Hz
  for (;;) {
    handleThrottle();
    lastThrottleRunMs = timeMillis();
#ifndef OPENPPG_DEBUG
    esp_task_wdt_reset();  // control loop ran this cycle — pet the watchdog
#endif
    vTaskDelayUntil(&lastWake, throttleTicks);
  }
  vTaskDelete(NULL);  // should never reach this
}

// Keep a periodic task locked to its original phase while skipping every slot
// that elapsed during an overrun. Resetting the base to now would turn cadence
// into work time + period and halve a near-budget UI frame rate.
static void delayUntilNextPeriod(TickType_t* lastWake, TickType_t period) {
  const TickType_t now = xTaskGetTickCount();
  *lastWake = static_cast<TickType_t>(phaseAlignedWakeBase(
      static_cast<uint32_t>(*lastWake), static_cast<uint32_t>(now),
      static_cast<uint32_t>(period)));
  vTaskDelayUntil(lastWake, period);
}

// Sole BMP3xx I2C producer. Each conversion supplies pressure and temperature;
// all consumers read one coherent snapshot rather than forcing conversions.
void barometerTask(void *pvParameters) {
  (void)pvParameters;
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t sampleTicks = pdMS_TO_TICKS(40);  // 25 Hz
  for (;;) {
    sampleBarometer(deviceData);
    delayUntilNextPeriod(&lastWake, sampleTicks);
  }
}

// Lightweight task: reads controller sensors and writes to TelemetryHub at 10Hz.
// Uses CACHED barometer/CPU values — barometerTask is the sole BMP reader, and
// this task is the sole runtime owner of tsens refresh. Other tasks only
// consume the atomically published CPU temperature.
void ctrlSensorTask(void *pvParameters) {
  (void)pvParameters;
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t sensorTicks = pdMS_TO_TICKS(100);  // 10 Hz

  for (;;) {
    const unsigned long now = timeMillis();
    BarometerSnapshot barometer = {};
    getBarometerSnapshot(&barometer);
    float mt = refreshCpuTemperature();
    uint16_t pr = getLastThrottleRaw();
    telemetryHubWriteController(
        barometer.relativeAltitude, barometer.temperatureC,
        barometer.pressureHpa, barometer.verticalSpeedMps, mt, pr, now);
    vTaskDelayUntil(&lastWake, sensorTicks);
  }
}

void bleNotifyTask(void *pvParameters) {
  (void)pvParameters;

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t notifyTicks = pdMS_TO_TICKS(20);  // 50 Hz

  // Mirror state changes to the dedicated device-state characteristic,
  // edge-triggered (fires only on an actual arm/disarm/cruise change).
  uint8_t lastNotifiedState = 0xFF;

  for (;;) {
    TelemetryHub hub = {};
    if (telemetryHubRead(&hub, pdMS_TO_TICKS(2))) {
      publishFastLinkTelemetry(hub, currentState);
    }

    // Push ESC config-relay status + result blob over notify (config-service
    // GATT reads return null on this stack; notify is reliable).
    pumpEscRelayNotify();

    if (!isOtaInProgress()) {
      setAndNotifyOnChange(pDeviceStateCharacteristic,
                           static_cast<uint8_t>(currentState), lastNotifiedState);
    }

    // Check for stalled OTA updates
    checkOtaTimeout();

    vTaskDelayUntil(&lastWake, notifyTicks);
  }
}

// Climb yield (issue #57). Fed from the UI task only, from the published
// barometer snapshot, so it needs no locking.
static ClimbEfficiencyEstimator climbEfficiency;

// Thermal headroom for the power bar, with the live alert thresholds.
static ThermalHeadroom makeThermalHeadroom() {
  ThermalHeadroomConfig c;
  const Thresholds* limits[THERMAL_PART_COUNT] = {
    &motorTempThresholds, &escMosTempThresholds, &escCapTempThresholds,
    &escMcuTempThresholds, &bmsCellTempThresholds, &bmsTempThresholds,
    &bmsTempThresholds};
  for (int i = 0; i < THERMAL_PART_COUNT; ++i) {
    c.parts[i].warnC = limits[i]->warnHigh;
    c.parts[i].critC = limits[i]->critHigh;
  }
  return ThermalHeadroom(c);
}
static ThermalHeadroom thermalHeadroom = makeThermalHeadroom();

static void updateThermalHeadroom(const TelemetryHub& hub) {
  float temps[THERMAL_PART_COUNT];
  for (float& t : temps) t = NAN;
  if (hub.esc.escState == TelemetryState::CONNECTED) {
    temps[THERMAL_MOTOR] = hub.esc.motor_temp;
    temps[THERMAL_ESC_MOS] = hub.esc.mos_temp;
    temps[THERMAL_ESC_CAP] = hub.esc.cap_temp;
    temps[THERMAL_ESC_MCU] = hub.esc.mcu_temp;
  }
  float soc = NAN;
  if (hub.bms.bmsState == TelemetryState::CONNECTED) {
    const float cells[] = {hub.bms.t1_temperature, hub.bms.t2_temperature,
                           hub.bms.t3_temperature, hub.bms.t4_temperature};
    for (float c : cells) {
      if (!isnan(c) && (isnan(temps[THERMAL_BATTERY]) || c > temps[THERMAL_BATTERY])) {
        temps[THERMAL_BATTERY] = c;
      }
    }
    temps[THERMAL_BMS_MOS] = hub.bms.mos_temperature;
    temps[THERMAL_BMS_BALANCE] = hub.bms.balance_temperature;
    soc = hub.bms.soc;
  }
  thermalHeadroom.update(timeMillis(), unifiedBatteryData.power, temps, soc);
}

void refreshDisplay() {
  // Guard against calls before main_screen is set up
  if (main_screen == NULL) {
    return;
  }

  // Full-screen firmware update. Only this (UI) task touches the OTA screen; it
  // reads a status copy without taking the OTA lock. Never shown while armed:
  // an armed controller keeps its flight display (OTA START is refused then).
  static OtaScreen otaScreen;
  static uint32_t lastOtaPaintMs = 0;
  OtaStatus ota;
  const uint32_t now = timeMillis();
  const bool showOta = currentState == DISARMED && readOtaScreen(ota);
  if (showOta || otaScreen.screen) {
    if (xSemaphoreTake(lvglMutex, pdMS_TO_TICKS(40)) != pdTRUE) return;
    if (showOta) {
      const bool phaseChanged = !otaScreen.screen || otaScreen.phase != ota.phase ||
                                otaScreen.error != ota.error;
      if (phaseChanged || now - lastOtaPaintMs >= 250) {
        if (phaseChanged) {
          USBSerial.printf("OTA screen: %s (%s) %u%%\n", otaPhaseName(ota.phase),
                           otaErrorName(ota.error), otaProgressPercent(ota));
        }
        showOtaScreen(otaScreen, ota, deviceData.theme == 1);
        lastOtaPaintMs = now;
      }
      updateLvgl();
    } else {
      hideOtaScreen(otaScreen, main_screen);
      USBSerial.println("OTA screen: closed");
    }
    xSemaphoreGive(lvglMutex);
    if (showOta) return;
  }

  // Snapshot outside lvglMutex. This is a short memory copy and never takes the
  // I2C mutex, preserving the no-nested-lock rule for display rendering.
  static float lastGoodAltitude = 0.0f;
  BarometerSnapshot barometer = {};
  const bool barometerValid = getBarometerSnapshot(&barometer);
  if (barometerValid) {
    lastGoodAltitude = barometer.relativeAltitude;
  }
  const float currentRelativeAltitude = barometerValid
      ? barometer.relativeAltitude
      : lastGoodAltitude;

  // A failed baro read is a gap, not a repeat of the last altitude: holding
  // the value would read as level flight.
  climbEfficiency.update(timeMillis(),
                         barometerValid ? barometer.relativeAltitude : NAN,
                         unifiedBatteryData.power, currentState != DISARMED);

  // Atomic snapshot of ESC/BMS telemetry from the hub. Reading the live globals
  // here would race the throttle task, which writes escTelemetryData
  // field-by-field on the other core (torn read). A function-static snapshot
  // means a rare hub-mutex timeout simply reuses the previous frame's data —
  // this never blocks the UI task and never shows a half-updated struct.
  static TelemetryHub uiHub = {};
  telemetryHubRead(&uiHub, pdMS_TO_TICKS(5));
  updateThermalHeadroom(uiHub);

  if (xSemaphoreTake(lvglMutex, pdMS_TO_TICKS(40)) == pdTRUE) {
    // Determine the altitude to show on the display
    float altitudeToShow = 0.0f;  // Default to 0
    if (currentState != DISARMED) {
      altitudeToShow =
          currentRelativeAltitude;  // Show relative altitude when armed/cruising
    }
    bool isArmed = (currentState != DISARMED);
    bool isCruising = (currentState == ARMED_CRUISING);

    // Select the appropriate screen update function based on the current page
    switch (currentScreenPage) {
    case MAIN_SCREEN:
      updateLvglMainScreen(deviceData, uiHub.esc, uiHub.bms,
                           unifiedBatteryData, altitudeToShow, isArmed,
                           isCruising, armedAtMillis);
      {
        const ThermalHeadroomResult& heat = thermalHeadroom.result();
        const ClimbBarZones zones = climbBarZones(
            climbEfficiency.result(), heat.valid ? heat.warnPowerKw : NAN,
            heat.valid ? heat.critPowerKw : NAN, climbEfficiency.config());
        updateClimbEfficiencyDisplay(climbEfficiency.result(), zones,
                                     unifiedBatteryData.power, isArmed);
      }
      break;
    // Add cases for other screens here later
    // case SETTINGS_SCREEN:
    //   updateLvglSettingsScreen(...);
    //   break;
    default:
      // Handle unknown screen state if necessary
      break;
    }

    // Handle synchronized alert updates (counter + display together)
    AlertUIUpdate alertUpdate;
    if (xQueueReceive(alertUIQueue, &alertUpdate, 0) == pdTRUE) {
      // Update counter display
      updateAlertCounterDisplay(alertUpdate.counts);

      // Handle critical display (top, in altitude area)
      if (alertUpdate.showCritical) {
        lv_showAlertTextWithLevel(alertUpdate.criticalId,
                                  alertUpdate.criticalLevel, true);
      } else {
        lv_hideCriticalText();
      }

      // Handle warning display (below critical)
      if (alertUpdate.showWarning) {
        lv_showAlertTextWithLevel(alertUpdate.warningId,
                                  alertUpdate.warningLevel, false);
      } else {
        lv_hideWarningText();
      }

      // Control critical border and vibration based on state
      static bool lastCriticalState = false;
      if (alertUpdate.criticalAlertsActive != lastCriticalState) {
        if (alertUpdate.criticalAlertsActive) {
          USBSerial.println("[UI] Starting critical border flash");
          startCriticalBorderFlashDirect();  // Direct control - we already have
                                            // the mutex
        } else {
          USBSerial.println("[UI] Stopping critical border flash");
          stopCriticalBorderFlashDirect();  // Direct control - we already have
                                           // the mutex
        }
        lastCriticalState = alertUpdate.criticalAlertsActive;
      }
    }

    // General LVGL update handler
    updateLvgl();

    xSemaphoreGive(lvglMutex);
  } else {
    // Avoid spamming the serial log; skip this frame if mutex busy
  }
}

void monitoringTask(void *pvParameters) {
  for (;;) {
    TelemetryHub hub = {};
    if (telemetryHubRead(&hub, pdMS_TO_TICKS(5)) && monitoringEnabled) {
      checkAllSensorsWithData(hub.esc, hub.bms);
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// UI task: fixed ~30 Hz refresh and snapshot publish
void uiTask(void *pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t uiTicks = pdMS_TO_TICKS(33);  // ~30 Hz, matches LV_DEF_REFR_PERIOD
  for (;;) {
    refreshDisplay();
    lastUiRunMs = timeMillis();
    delayUntilNextPeriod(&lastWake, uiTicks);
  }
}

// BMS task: 10 Hz polling and unified battery update
void bmsTask(void *pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t bmsTicks = pdMS_TO_TICKS(100);  // 10 Hz
  for (;;) {
    if (bmsCanInitialized) {
      updateBMSData();
      // Coherent-snapshot gate: report CONNECTED only after the pack-voltage
      // and cell-voltage frames have both arrived, so monitors and the UI
      // never see the half-populated data a fresh link starts with.
      //
      // Latched on purpose. This orders the first few frames at link-up and
      // has no legitimate work to do afterwards — re-evaluating it every cycle
      // would let a live-but-faulted pack (one collapsed cell) read as "no
      // data" and silently drop the BMS out of the alert system entirely.
      // Genuine link loss is still caught by isConnected() below.
      static bool bmsSnapshotEverCoherent = false;
      if (bms_can->isConnected(BMS_LINK_TIMEOUT_MS)) {
        if (!bmsSnapshotEverCoherent && bmsSnapshotCoherent(bmsTelemetryData)) {
          bmsSnapshotEverCoherent = true;
        }
        bmsTelemetryData.bmsState = bmsSnapshotEverCoherent
            ? TelemetryState::CONNECTED
            : TelemetryState::NOT_CONNECTED;
      } else {
        bmsTelemetryData.bmsState = TelemetryState::NOT_CONNECTED;
      }
    } else {
      bmsTelemetryData.bmsState = TelemetryState::NOT_CONNECTED;
    }
    telemetryHubWriteBms(bmsTelemetryData);

    if (bmsTelemetryData.bmsState == TelemetryState::CONNECTED) {
      unifiedBatteryData.volts = bmsTelemetryData.battery_voltage;
      unifiedBatteryData.amps = bmsTelemetryData.battery_current;
      unifiedBatteryData.soc = bmsTelemetryData.soc;
      unifiedBatteryData.power = bmsTelemetryData.power;
    } else if (escTelemetryData.escState == TelemetryState::CONNECTED) {
      unifiedBatteryData.volts = escTelemetryData.volts;
      unifiedBatteryData.amps = escTelemetryData.amps;
      unifiedBatteryData.power =
          escTelemetryData.amps * escTelemetryData.volts / 1000.0;
      unifiedBatteryData.soc = 0.0;
    } else {
      unifiedBatteryData.volts = 0.0;
      unifiedBatteryData.amps = 0.0;
      unifiedBatteryData.soc = 0.0;
      unifiedBatteryData.power = 0.0;
    }

    lastBmsRunMs = timeMillis();
    vTaskDelayUntil(&lastWake, bmsTicks);
  }
}

void loadHardwareConfig() {
  board_config = s3_config;  // ESP32S3 is only supported board

  // Throttle input is initialized via initThrottleInput()
}

void printBootMessage() {
  USBSerial.print(F("Booting up V"));
  USBSerial.print(VERSION_STRING);
  USBSerial.print(F(" git:"));
  USBSerial.println(GIT_REV);
}

void setupBarometer() {
  const int bmp_enabler = 9;
  pinMode(bmp_enabler, OUTPUT);
  digitalWrite(bmp_enabler, HIGH);  // barometer fix for V2 board
}


void setupLED() {
  pinMode(board_config.led_sw, OUTPUT);  // set up the internal LED2 pin
  if (board_config.enable_neopixel) {
    pixels.begin();
    setLEDColor(led_color);
  }
}

void setupAnalogRead() {
  // Initialize throttle ADC input (12-bit range on ESP32)
  initThrottleInput();
}

// Hardware Task Watchdog timeout, in SECONDS. NOTE: esp_task_wdt_init() takes
// seconds, not milliseconds — the previous value of 3000 was a ~50 minute
// timeout that effectively disabled the watchdog. 5 s is long enough that
// normal operation (boot splash, BLE/flash work) can never trip it, yet short
// enough to recover a genuine firmware hang. By the time it fires, the ESC's
// own ~300 ms throttle-loss failsafe has already idled the motor.
#define WDT_TIMEOUT_SECONDS 5

void setupWatchdog() {
#ifndef OPENPPG_DEBUG
  // Initialize Task Watchdog (reboot on timeout). The idle-task checks on both
  // cores are deliberately DISABLED in sdkconfig
  // (CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0/CPU1=n) so the watchdog scope is
  // exactly the tasks that explicitly subscribe (throttleTask + watchdogTask).
  // Otherwise any non-safety task (UI/BMS/BLE) monopolizing a core for >5 s
  // would panic-reboot a flying device — the opposite of the intent.
  ESP_ERROR_CHECK(esp_task_wdt_init(WDT_TIMEOUT_SECONDS, true));
#endif  // OPENPPG_DEBUG
}

#define TAG "OpenPPG"

/**
 * Phase 2a: Create all RTOS mutexes and semaphores
 * Must be called before any tasks are created
 */
void createAllSyncPrimitives() {
  USBSerial.println("Creating sync primitives...");

  // LVGL display mutex - protects all LVGL operations
  lvglMutex = xSemaphoreCreateMutex();
  if (lvglMutex == NULL) {
    USBSerial.println("Error creating LVGL mutex");
  }

  // State mutex - protects device state transitions
  stateMutex = xSemaphoreCreateMutex();
  if (stateMutex == NULL) {
    USBSerial.println("Error creating state mutex");
  }

  // Create all queues
  throttleUpdateQueue = xQueueCreate(1, sizeof(uint16_t));
  if (throttleUpdateQueue == NULL) {
    USBSerial.println("Error creating throttle update queue");
  }

  // Melody queue for audio task - MUST be created before audioTask
  melodyQueue = xQueueCreate(5, sizeof(MelodyRequest));
  if (melodyQueue == NULL) {
    USBSerial.println("Error creating melody queue");
  }

  // Telemetry hub mutex - protects shared telemetry data between
  // sensor-producer tasks (ESC/BMS/controller) and the BLE notify task.
  telemetryHubInit();
}

/**
 * Phase 6: Create all FreeRTOS tasks
 * Called AFTER all hardware, UI, and services are initialized
 * Tasks can start running immediately - no sync semaphores needed
 */
void setupTasks() {
  xTaskCreate(blinkLEDTask, "blinkLed", 2560, NULL, 1, &blinkLEDTaskHandle);
  xTaskCreatePinnedToCore(throttleTask, "throttle", 4352, NULL, 3,
                          &throttleTaskHandle, 0);
  // A low-priority producer sustains 25 Hz without starving BLE/OTA during an
  // expensive display redraw.
  xTaskCreatePinnedToCore(barometerTask, "Barometer", 3072, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(uiTask, "UI", 5888, NULL, 2, &uiTaskHandle, 1);
  xTaskCreatePinnedToCore(bmsTask, "BMS", 2304, NULL, 2, &bmsTaskHandle, 1);
  xTaskCreate(ctrlSensorTask, "CtrlSensor", 4096, NULL, 2,
              &ctrlSensorTaskHandle);
  // 8 KB stack: bleNotifyTask calls notify() (deep NimBLE GATT/ATT/L2CAP/HCI
  // path) for telemetry and device-state; a smaller stack overflows on notify.
  xTaskCreatePinnedToCore(bleNotifyTask, "BLENotify", 8192, NULL, 1,
                          &bleNotifyTaskHandle, 1);
  xTaskCreatePinnedToCore(buttonHandlerTask, "ButtonHandler", 4096, NULL, 2,
                          &buttonTaskHandle, 0);
  xTaskCreatePinnedToCore(audioTask, "Audio", 1536, NULL, 1, &audioTaskHandle,
                          1);
  xTaskCreatePinnedToCore(watchdogTask, "watchdog", 1536, NULL, 3,
                          &watchdogTaskHandle, 0);
  xTaskCreate(webSerialTask, "WebSerial",
              6144,  // Diagnostics JSON serialization needs more stack headroom
              NULL, 1, &webSerialTaskHandle);
  xTaskCreate(monitoringTask, "Monitoring", 4864, NULL, 1,
              &monitoringTaskHandle);
  xTaskCreatePinnedToCore(vibeTask, "Vibration", 1536, NULL, 2, &vibeTaskHandle,
                          1);
}

// =============================================================================
// MAIN SETUP FUNCTION - PHASED BOOT SEQUENCE
// =============================================================================

/**
 * Initializes the device in deterministic phases.
 * No tasks are created until all their dependencies exist.
 */
void setup() {
  // =========================================================================
  // PHASE 1: Serial and Early Config
  // =========================================================================
  USBSerial.begin(115200);
  USBSerial.print("Build date/time: ");
  USBSerial.println(buildDate);
  diagnosticsInit();

#ifdef OPENPPG_FACTORY_QC
  // Capture QC boot context BEFORE refreshDeviceData(): on a fresh unit
  // refreshDeviceData() writes defaults into the "openppg" namespace, which
  // would make a brand-new factory board look like an existing fleet unit.
  qcCaptureBootContext();
#endif  // OPENPPG_FACTORY_QC

  // Load device config from EEPROM first - may contain pin mappings
  refreshDeviceData();
  printBootMessage();

  // Log OTA partition info
  const esp_partition_t* running = esp_ota_get_running_partition();
  const esp_partition_t* boot = esp_ota_get_boot_partition();
  if (running != nullptr && boot != nullptr) {
    USBSerial.printf("OTA: Running partition %s @ 0x%06lx, boot %s @ 0x%06lx\n",
                     running->label, (unsigned long)running->address,
                     boot->label, (unsigned long)boot->address);
  }

  // =========================================================================
  // PHASE 2: Create ALL RTOS Primitives (before any tasks)
  // =========================================================================
  createAllSyncPrimitives();

  // =========================================================================
  // PHASE 3: Hardware Initialization
  // =========================================================================
  USBSerial.println("Initializing hardware...");

  // Temporary fix for BMP3xx I2C mode - TODO remove
  digitalWrite(42, HIGH);
  pinMode(42, OUTPUT);

  // Load board-specific hardware config
  loadHardwareConfig();

  // I2C bus setup for altimeter
  const int SDA_PIN = 44;
  const int SCL_PIN = 41;
  Wire.setPins(SDA_PIN, SCL_PIN);
  if (!setupAltimeter()) {
    USBSerial.println("Error initializing BMP3xx barometer");
  }

  setupLED();  // Defaults to RED
  setupAnalogRead();
  pinMode(board_config.button_top, INPUT_PULLUP);  // Button GPIO only, task created later
  setupWatchdog();

  // Buzzer and vibration motor
  if (ENABLE_BUZZ) {
    initBuzz();
  }
  if (ENABLE_VIBE) {
    initVibeMotor();
  }

  setLEDColor(STATUS_LED_YELLOW);  // Indicate boot in progress

  // SPI bus (shared between display and BMS CAN)
  setupSPI(board_config);

  // Display initialization
  setupLvglDisplay(deviceData, board_config.tft_dc, board_config.tft_rst, hardwareSPI);
  initAlertDisplay();

  // BMS CAN interface
  #ifndef SCREEN_DEBUG
    initBMSCAN(hardwareSPI);
  #endif

  // ESC interface
  initESC();
  setESCThrottle(ESC_DISARMED_PWM);

  // =========================================================================
  // PHASE 4: UI Startup (blocking - no tasks running yet)
  // =========================================================================
  USBSerial.println("Starting UI...");

  // Haptic feedback that boot is progressing
  pulseVibeMotor();

  // Check for performance mode activation (button held during boot)
  if (digitalRead(board_config.button_top) == LOW) {
    perfModeSwitch();
  }

  setLEDColor(STATUS_LED_GREEN);

  // Show splash screen (blocking)
  lv_obj_t* splash_screen = NULL;
  if (xSemaphoreTake(lvglMutex, portMAX_DELAY) == pdTRUE) {
    displayLvglSplash(deviceData, 2000);
    splash_screen = lv_screen_active();
    // Keep mutex held through main screen setup
  } else {
    USBSerial.println("Failed to acquire LVGL mutex for splash");
  }

  // Setup main screen after splash
  USBSerial.println("Setting up main screen...");
  if (main_screen == NULL) {
    setupMainScreen(deviceData.theme == 1);
  }

  // Force the first main-screen repaint before other tasks can contend for SPI.
  if (main_screen != NULL) {
    lv_obj_invalidate(main_screen);
    lv_refr_now(main_display);
    if (splash_screen != NULL && splash_screen != main_screen) {
      lv_obj_delete(splash_screen);
      splash_screen = NULL;
    }
    USBSerial.println("Main screen loaded");
  } else {
    USBSerial.println("Error: Main screen object is NULL after setup attempt");
  }

  // Release LVGL mutex
  if (lvglMutex != NULL && xSemaphoreGetMutexHolder(lvglMutex) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(lvglMutex);
  }

#ifdef OPENPPG_FACTORY_QC
  // =========================================================================
  // PHASE 4.5: Factory QC (fresh factory units / serial-requested rerun ONLY;
  // the installed fleet is back-filled and never enters this flow). Blocking
  // guided flow — display + hardware are up, no app tasks are running yet.
  // =========================================================================
  if (qcShouldRun()) {
    runFirstBootQc();
  }
#endif  // OPENPPG_FACTORY_QC

  // =========================================================================
  // PHASE 5: Services Initialization
  // =========================================================================
  USBSerial.println("Initializing services...");

  // BLE stack (services created, advertising NOT started yet)
  setupBLE();

  // Monitoring system (disabled initially)
  initSimpleMonitor();

  // Send initial device data
  send_device_data();

  // =========================================================================
  // PHASE 6: Create ALL Tasks
  // Tasks can start immediately - all dependencies exist
  // =========================================================================
  setupTasks();

  // =========================================================================
  // PHASE 7: Start External Interfaces
  // =========================================================================
  USBSerial.println("Starting external interfaces...");

  // Start BLE advertising (now safe - UI is ready, tasks are running). Kept
  // before the validation below so a new image that can't advertise rolls back.
  restartBLEAdvertising();
  USBSerial.println("BLE advertising started");

  // Enable sensor monitoring
  enableMonitoring();

  // Check if this is first boot after OTA update and validate if needed
  esp_ota_img_states_t ota_state;
  bool firmwareValid = true;
  if (esp_ota_get_state_partition(running, &ota_state) == ESP_OK) {
    if (ota_state == ESP_OTA_IMG_PENDING_VERIFY) {
      // First boot after OTA - if we made it this far, firmware is good
      USBSerial.println("OTA: First boot after update - validating firmware");
      firmwareValid = esp_ota_mark_app_valid_cancel_rollback() == ESP_OK;
      USBSerial.println(firmwareValid ? "OTA: Firmware marked valid - Rollback protection active" :
                                       "OTA: Firmware validation failed");
    }
  }
  // Update result screen (one-shot receipt written before the OTA reboot).
  finishOtaBoot(firmwareValid);

  USBSerial.println("=== Boot complete ===");
}

// main loop - all work is done in tasks
void loop() {
  vTaskDelay(pdMS_TO_TICKS(25));
}


// Add new button handler task
void buttonHandlerTask(void *parameter) {
  uint32_t lastDebounceTime = 0;
  bool lastButtonState = HIGH;
  bool buttonState;
  bool pairingHoldHandled = false;
  bool consumeUpdateRelease = false;

  while (true) {
    buttonState = digitalRead(board_config.button_top);
    uint32_t currentTime = timeMillis();

    // Consume all gestures during the update, including a held button's final
    // release. No stale click/hold may arm, change mode, or clear BLE bonds.
    // On a result screen a press only dismisses it; input is normal after it.
    // Only while disarmed: the button must always be able to disarm.
    if (otaFilterButton(currentState == DISARMED, buttonState == LOW, consumeUpdateRelease)) {
      armSequenceStarted = false;
      buttonPressed = false;
      pairingHoldHandled = false;
      lastButtonState = buttonState;
      lastDebounceTime = currentTime;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    // Debounce
    if ((currentTime - lastDebounceTime) > BUTTON_DEBOUNCE_TIME_MS) {
      if (buttonState != lastButtonState) {
        lastDebounceTime = currentTime;

        if (buttonState == LOW) {  // Button pressed
          buttonPressed = true;
          pairingHoldHandled = false;
          buttonPressStartTime = currentTime;
          USBSerial.println("Button pressed");
          USBSerial.print("Arm sequence state: ");
          USBSerial.println(armSequenceStarted ? "ACTIVE" : "INACTIVE");
        } else {  // Button released
          buttonPressed = false;
          buttonReleaseStartTime = currentTime;

          uint32_t holdDuration = buttonReleaseStartTime - buttonPressStartTime;
          USBSerial.print("Button released after ");
          USBSerial.print(holdDuration);
          USBSerial.println("ms");

          // Disarmed long hold toggles performance mode on release.
          if (currentState == DISARMED &&
              holdDuration >= PERFORMANCE_MODE_HOLD_MS &&
              holdDuration < BLE_PAIRING_HOLD_MS &&
              !pairingHoldHandled) {
            perfModeSwitch();
            lastButtonState = buttonState;
            continue;
          }

          // Only start arm sequence if it was a quick click
          if (!armSequenceStarted && holdDuration < FIRST_CLICK_MAX_HOLD_MS) {
            armSequenceStarted = true;
            USBSerial.println("Quick click detected - arm sequence started");
          }
        }

        lastButtonState = buttonState;
      }

      // Handle arm sequence first
      if (armSequenceStarted) {
        // Only check for timeout if we're waiting for the second press
        // (button is not currently pressed)
        if (!buttonPressed && (currentTime - buttonReleaseStartTime) >
                                  BUTTON_SEQUENCE_TIMEOUT_MS) {
          armSequenceStarted = false;
          USBSerial.println("Arm sequence timed out - waiting too long between "
                            "click and hold");
        }

        // If button is pressed, check for arm completion
        if (buttonPressed) {
          uint32_t currentHoldTime = currentTime - buttonPressStartTime;

          // Complete arm sequence if held long enough
          if (currentHoldTime >= SECOND_HOLD_TIME_MS) {
            USBSerial.println("Arm sequence complete - toggling arm state");
            toggleArm();
            armSequenceStarted = false;
            buttonPressed = false;
            buttonPressStartTime =
                currentTime;  // Reset to prevent immediate cruise activation
          }
        }
      } else if (buttonPressed) {  // Only handle other button actions if we're not in an arm sequence
        uint32_t currentHoldTime = currentTime - buttonPressStartTime;

        // Long hold while disarmed: enter BLE pairing mode (clears bonds).
        if (currentState == DISARMED &&
            currentHoldTime >= BLE_PAIRING_HOLD_MS && !pairingHoldHandled) {
          enterBLEPairingMode();
          pulseVibeMotor();
          USBSerial.println("[BLE] Pairing mode activated via button hold");
          pairingHoldHandled = true;
        }

        // Handle cruise control (when armed or cruising and held long enough)
        if ((currentState == ARMED || currentState == ARMED_CRUISING) &&
            currentHoldTime >= CRUISE_HOLD_TIME_MS) {
          USBSerial.println("Cruise control button activated");
          toggleCruise();
          buttonPressed = false;
          buttonPressStartTime = currentTime;
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void printTime(const char *label) {
  USBSerial.print(label);
  USBSerial.println(timeMillis());
}

void disarmESC() {
  // Throttle task sends ESC_DISARMED_PWM on its next 20ms cycle
  // when it sees DISARMED state — no direct CAN write needed here
  // to avoid race condition with throttle task's canard instance
}

// reset smoothing
void resetSmoothing() { throttleFilterClear(); }

void resumeLEDTask() {
  vTaskResume(blinkLEDTaskHandle);  // blink LED while disarmed
}

void runDisarmAlert() {
  u_int16_t disarm_melody[] = {1568, 1047};
  playMelody(disarm_melody, 2);
  queueEscMotorBeepDisarm();
  pulseVibeMotor();
}

void updateArmedTime() {
  uint16_t newArmedTime = round(armedSecs / 60);
  if (newArmedTime <= UINT16_MAX - deviceData.armed_time) {
    deviceData.armed_time += newArmedTime;
  } else {
    // If adding the new time would cause an overflow, set the value to the
    // maximum
    deviceData.armed_time = UINT16_MAX;
  }
}

void disarmSystem() {
  disarmESC();
  resetSmoothing();
  resumeLEDTask();
  runDisarmAlert();

  // Calculate elapsed armed time in seconds before updating hour meter
  if (armedAtMillis > 0) {
    unsigned long currentMillis = timeMillis();
    armedSecs = (currentMillis - armedAtMillis) / 1000;
  }

  updateArmedTime();
  writeDeviceData();

  // DISARM_COOLDOWN (500ms, checked in toggleArm) prevents immediate re-arm —
  // no need to block this task for 500ms.
  lastDisarmTime = timeMillis();
}

void handleArmFail() {
  startArmFailIconFlash();
  handleArmFailMelody();
  pulseVibeMotor();
}

void toggleArm() {
  if (currentState == DISARMED) {
    // Held through changeDeviceState(ARMED) so a BLE update START can't slip
    // in between this check and the transition (see OtaArmGuard).
    OtaArmGuard otaGuard(pdMS_TO_TICKS(100));
    if (!otaGuard.held() || isOtaInProgress()) {
      USBSerial.println("Arm blocked: OTA update in progress");
      return;
    }
    // An update result is still on screen (the button task normally swallows
    // the gesture first).
    if (otaBlocksInput()) {
      USBSerial.println("Arm blocked: OTA result on screen");
      return;
    }

    // Block arming while an ESC config-relay or firmware-relay session is in
    // flight (the ESC may be mid-reboot / in the bootloader). Mirrors the OTA
    // interlock above.
    if (escConfigRelayIsActive() || escFlasherRelayIsActive()) {
      USBSerial.println("Arm blocked: ESC config/firmware relay in progress");
      return;
    }

    // Check if enough time has passed since last disarm
    if (timeMillis() - lastDisarmTime >= DISARM_COOLDOWN) {
      if (!throttleEngaged()) {
        // Establish AGL from an already-published fresh conversion before the
        // state transition. Never arm with an uninitialized/stale datum.
        if (!setGroundAltitude(deviceData)) {
          USBSerial.println("Arm blocked: no fresh barometer sample");
          handleArmFail();
          return;
        }
        changeDeviceState(ARMED);
      } else {
        handleArmFail();
      }
    }
    // If we're still in the cooldown period, do nothing
  } else {
    changeDeviceState(DISARMED);
  }
}

void toggleCruise() {
  switch (currentState) {
  case ARMED:
    if (isOtaInProgress()) {
      USBSerial.println("Cruise blocked: OTA update in progress");
      break;
    }

    // Check if throttle is engaged (not at zero)
    if (throttleEngaged()) {
      // Cruise holds the exact output being flown, so refuse (never clamp)
      // when that output is above the cruise max shared by both modes.
      if (!isCruiseOutputAllowed(armedOutputPwm)) {
        startCruiseIconFlash();
        USBSerial.println("Cruise blocked: output above cruise max");
      } else {
        // Record the override reference before the state flips: the throttle
        // task checks it from its first ARMED_CRUISING tick.
        cruisedPotVal = readThrottleRaw();
        cruisedAtMillis = timeMillis();
        changeDeviceState(ARMED_CRUISING);
        pulseVibeMotor();
      }
    } else {
      // Throttle not engaged enough to set level, flash the icon
      startCruiseIconFlash();
      USBSerial.println("Cruise activation failed: Throttle not engaged.");
    }
    break;
  case ARMED_CRUISING:
    changeDeviceState(ARMED);  // Disengage cruise
    pulseVibeMotor();
    break;
  case DISARMED:
    // Do nothing
    break;
  }
}

bool throttleSafe(int threshold = POT_ENGAGEMENT_LEVEL) {
  return readThrottleRaw() < threshold;
}

/**
 * Checks if cruise control should be disengaged based on potentiometer override
 * @param potVal Current raw potentiometer value
 * @return true if cruise should be disengaged, false otherwise
 */
bool shouldDisengageCruise(int potVal) {
  unsigned long timeSinceCruiseStart = timeMillis() - cruisedAtMillis;

  // Only check for disengagement *after* the grace period has passed
  if (timeSinceCruiseStart > CRUISE_DISENGAGE_GRACE_PERIOD_MS) {
    // Calculate the disengagement threshold based on the *raw potentiometer
    // value* when cruise was engaged
    int disengageThresholdPotVal =
        (int)(cruisedPotVal * CRUISE_DISENGAGE_POT_THRESHOLD_PERCENTAGE);

    // If the *current raw potentiometer value* is greater than or equal to the
    // threshold
    if (potVal >= disengageThresholdPotVal) {
      USBSerial.print("Cruise override: potVal ");
      USBSerial.print(potVal);
      USBSerial.print(" >= threshold ");
      USBSerial.println(disengageThresholdPotVal);
      return true;
    }
  }
  return false;
}

/**
 * Handles throttle control when in ARMED_CRUISING state
 * @param potVal Current raw potentiometer value
 */
void handleCruisingThrottle(int potVal) {
  // Check for cruise disengagement via potentiometer override
  if (shouldDisengageCruise(potVal)) {
    changeDeviceState(ARMED);  // Transition back to normal ARMED state
    pulseVibeMotor();
  }
}

// (moved throttling logic into throttle.cpp helpers)

/**
 * Main throttle handling function - processes potentiometer input and controls
 * ESC based on device state Called every 20ms from throttleTask
 *
 * States handled:
 * - DISARMED: ESC off, reset smoothing buffers
 * - ARMED_CRUISING: Maintain cruise speed, check for potentiometer override
 * - ARMED: Normal throttle control with ramping and performance mode limits
 */
void handleThrottle() {
  static uint16_t cruiseSetpointPWM = ESC_MIN_PWM;
  static int prevPwm = ESC_MIN_PWM;  // Previous PWM for ramping
  static bool wasCruising = false;
  uint16_t newPWM;

  // Read state once so the cruise latch and the switch below agree
  const DeviceState state = currentState;

  // Entering cruise: hold exactly the output this task was already sending.
  // Latching here (not via the queue from another task) means no tick can run
  // cruise on a stale setpoint. See cruiseOutputTick().
  const bool cruising = (state == ARMED_CRUISING);
  const bool enteringCruise = cruising && !wasCruising;
  wasCruising = cruising;

  // Cruise setpoint written over BLE. Drained every tick so a write left over
  // from an earlier cruise is never applied; used only while cruising.
  const bool haveBleSetpoint =
      xQueueReceive(throttleUpdateQueue, &newPWM, 0) == pdTRUE;

  int finalPwm = ESC_DISARMED_PWM;

  // Handle throttle based on current device state
  switch (state) {
  case DISARMED:
    readThrottleRaw();  // Keep pot_raw updated for telemetry even when disarmed
    resetThrottleState(prevPwm);
    armedOutputPwm = ESC_MIN_PWM;
    finalPwm = ESC_DISARMED_PWM;
    break;

  case ARMED_CRUISING: {
    handleCruisingThrottle(readThrottleRaw());
    // A new setpoint is range-checked and reached through the mode ramp, like
    // the lever; prevPwm tracks the output so leaving cruise ramps from it.
    const uint16_t heldSetpoint = cruiseSetpointPWM;
    finalPwm = cruiseOutputTick(enteringCruise, haveBleSetpoint ? &newPWM : nullptr,
                                cruiseSetpointPWM, prevPwm,
                                deviceData.performance_mode);
    if (enteringCruise) {
      USBSerial.print("Cruise PWM latched at: ");
      USBSerial.println(cruiseSetpointPWM);
    } else if (cruiseSetpointPWM != heldSetpoint) {
      USBSerial.print("Cruise setpoint updated to: ");
      USBSerial.println(cruiseSetpointPWM);
    }
    break;
  }

  case ARMED:
    int smoothedPwm = getSmoothedThrottlePwm(deviceData.performance_mode);
    finalPwm =
        applyModeRampClamp(smoothedPwm, prevPwm, deviceData.performance_mode);
    armedOutputPwm = finalPwm;
    break;
  }

  // Suppress the ESC control/telemetry command during a config/firmware relay
  // session. setESCThrottle() pings the ESC every cycle and the ESC answers with
  // a burst of high-rate telemetry; that flood overruns the CAN RX buffer and the
  // SaveConfig reply gets dropped, so the write times out. flash-qc works because
  // its bus is quiet. A session only runs while DISARMED, but a relay request
  // reports "active" from the moment it is queued, before the session rejects it
  // for being armed — so a client writing relay commands in flight would drop a
  // throttle frame per write. Never suppress the command unless DISARMED.
  // readESCTelemetry() still runs — it pumps the bus and drives the relay state
  // machine.
  if (currentState != DISARMED ||
      (!escConfigRelayIsActive() && !escFlasherRelayIsActive())) {
    setESCThrottle(finalPwm);
  }

  // Read/Sync ESC Telemetry (runs in all armed states)
  readESCTelemetry();
  syncESCTelemetry();
}

// Declare the static variable from esc.cpp as extern here so sync can access it
// extern unsigned long lastEscTimeUpdateMillis;  // REMOVED - Using struct
// member now

void syncESCTelemetry() {
  // Update ESC state based first on TWAI init, then on time since last update
  // received
  if (!escTwaiInitialized) {
    escTelemetryData.escState = TelemetryState::NOT_CONNECTED;
  }

  const AlertCounts escBmsAlerts = getEscBmsAlertCounts();
  const bool hasCriticalEscOrBmsAlert = escBmsAlerts.criticalCount > 0;
  const bool hasWarningEscOrBmsAlert = escBmsAlerts.warningCount > 0;
  EscStatusLightMode escStatusLightMode = EscStatusLightMode::OFF;
  if (escTelemetryData.escState == TelemetryState::CONNECTED) {
    if (currentState == DISARMED) {
      if (hasCriticalEscOrBmsAlert) {
        escStatusLightMode = EscStatusLightMode::DISARMED_CRITICAL;
      } else if (hasWarningEscOrBmsAlert) {
        escStatusLightMode = EscStatusLightMode::DISARMED_WARNING;
      } else {
        escStatusLightMode = EscStatusLightMode::DISARMED_NOMINAL;
      }
    } else if (hasCriticalEscOrBmsAlert) {
      escStatusLightMode = EscStatusLightMode::FLIGHT_CRITICAL;
    } else if (hasWarningEscOrBmsAlert) {
      escStatusLightMode = EscStatusLightMode::FLIGHT_WARNING;
    } else {
      escStatusLightMode = EscStatusLightMode::FLIGHT_NOMINAL;
    }
  }
  requestEscStatusLightMode(escStatusLightMode);

  telemetryHubWriteEsc(escTelemetryData);
}

bool throttleEngaged() { return !throttleSafe(); }

// average the pot buffer
// averagePotBuffer moved to throttle.cpp as throttleFilterAverage()

// get the PPG ready to fly
bool armSystem() {
  uint16_t arm_melody[] = {1047, 1568};
  // const unsigned int arm_vibes[] = { 1, 85, 1, 85, 1, 85, 1 };
  // Throttle task handles ESC commands exclusively to avoid
  // race condition on the shared canard CAN bus instance

  armedAtMillis = timeMillis();
  armedSecs = 0;  // Reset armed seconds for new session

  vTaskSuspend(blinkLEDTaskHandle);
  setLEDs(HIGH);  // solid LED while armed
  playMelody(arm_melody, 2);
  queueEscMotorBeepArm();
  // runVibePattern(arm_vibes, 7);
  pulseVibeMotor();  // Ensure this is the active call
  return true;
}

void afterCruiseEnd() {
  // Instead of clearing the buffer which causes throttle to drop to 0,
  // pre-populate it with the current throttle position to ensure smooth
  // transition
  int currentPotVal = readThrottleRaw();
  int currentPwmVal =
      potRawToModePwm(currentPotVal, deviceData.performance_mode);

  // Pre-fill the buffer with current pot value for smooth transition
  throttleFilterReset(currentPwmVal);

  cruisedPotVal = 0;
  // pulseVibeMotor();
}

void playCruiseSound() {
  if (ENABLE_BUZZ) {
    uint16_t notify_melody[] = {1976};
    playMelody(notify_melody, 1);
  }
}

void audioTask(void *parameter) {
  MelodyRequest request;

  for (;;) {
    if (xQueueReceive(melodyQueue, &request, portMAX_DELAY) == pdTRUE) {
      if (!ENABLE_BUZZ)
        continue;

      TickType_t nextWakeTime = xTaskGetTickCount();
      for (int i = 0; i < request.size; i++) {
        startTone(request.notes[i]);
        TickType_t delayTicks = pdMS_TO_TICKS(request.duration);
        if (delayTicks == 0) {
          delayTicks = 1;
        }  // Ensure non-zero delay
        vTaskDelayUntil(&nextWakeTime, delayTicks);
        // Add silence gap between notes for distinct separation
        if (i < request.size - 1) {
          stopTone();
          vTaskDelayUntil(&nextWakeTime, pdMS_TO_TICKS(80));
        }
      }
      stopTone();
    }
  }
}

bool initBMSCAN(SPIClass *spi) {
  USBSerial.println("Initializing BMS CAN...");

  // Ensure Display CS is HIGH (deselected) before working with BMS
  digitalWrite(displayCS, HIGH);

  // Create the BMS_CAN instance with the provided SPI
  bms_can = new BMS_CAN(bmsCS, MCP_BAUDRATE, spi);

  if (!bms_can->begin()) {
    USBSerial.println("Error initializing BMS_CAN");
    bmsCanInitialized = false;  // BMS initialization failed
    return false;
  }
  USBSerial.println("BMS CAN initialized successfully");
  if (!configureBMSCANReceive(spi)) {
    // Still usable with one receive buffer; dropped frames are still counted.
    USBSerial.println("BMS CAN: receive rollover not enabled");
  }
  bmsCanInitialized = true;  // BMS successfully initialized
  return true;
}

// WebSerial command handling task
void webSerialTask(void *pvParameters) {
  while (true) {
    if (USBSerial.available()) {
      // Check if we're allowed to process commands
      if (currentState == DISARMED) {
        poll_serial_commands();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));  // Check every 100ms
  }
}
