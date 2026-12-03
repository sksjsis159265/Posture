// ============================================================
// Posture Monitor - MCU sketch (STM32 on Arduino UNO Q)
//
// Sensors -> Bridge -> Linux (Python main.py)
//   - VL53L0X distance (head-monitor), I2C
// Linux -> Bridge -> MCU
//   - set_led_level(0..4): traffic-light LEDs (see below)
//
// Wiring (everything 3.3 V, never 5 V):
//   VL53L0X : VIN -> 3.3V, GND -> GND, SDA -> SDA, SCL -> SCL
//   LEDs (each with its OWN 220 ohm resistor, long leg toward the pin):
//     red    : D8  -- 220 ohm -- LED -- GND
//     yellow : D9  -- 220 ohm -- LED -- GND
//     green  : D10 -- 220 ohm -- LED -- GND
//
// Library: "VL53L0X" by Pololu (add it in App Lab's library manager)
//
// Bridge functions provided to Python:
//   get_distance()  -> mm (int), -1 if no valid reading
//   set_led_level(int) -> 0 all off, 1 green on (good), 2 yellow on (bad < hold),
//                         3 red blinking (alert), 4 green blinking (calibrating)
//   set_alert(bool)     -> kept for older main.py: true = level 3, false = level 0
//
// The seat pressure sensors (FSR 406) were dropped from the project, so
// their code is removed here as well.
// ============================================================

#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <VL53L0X.h>

// ---------- Pins ----------
const int RED_LED_PIN = 8;
const int YELLOW_LED_PIN = 9;
const int GREEN_LED_PIN = 10;

// ---------- Timing ----------
const uint32_t DISTANCE_INTERVAL_MS = 50;   // 20 Hz
const uint32_t LED_BLINK_MS = 250;          // 2 blinks per second
const uint32_t ALERT_TIMEOUT_MS = 3000;     // LED off if Linux stops talking
const uint32_t LOG_INTERVAL_MS = 1000;
const uint32_t DISTANCE_RETRY_MS = 3000;      // sensor not answering: try init again this often
const uint16_t DISTANCE_TIMEOUT_MS = 150;     // one reading; continuous mode measures every ~33 ms
const uint8_t MAX_DISTANCE_TIMEOUTS = 10;     // this many in a row = sensor gone (power/wire lost)

const uint16_t OUT_OF_RANGE_MM = 8000;      // VL53L0X gives ~8190 when nothing is in range

VL53L0X sensor;
bool distance_ready = false;

// Latest values. Written in loop(), read by Bridge callbacks.
volatile int32_t latest_distance_mm = -1;
volatile int32_t led_level = 0;
volatile uint32_t last_alert_cmd_ms = 0;

uint32_t last_distance_ms = 0;
uint32_t last_blink_ms = 0;
uint32_t last_log_ms = 0;
uint32_t last_init_try_ms = 0;
uint8_t distance_timeouts = 0;
bool led_state = false;

// ---------- Bridge callbacks ----------
// Keep these short. Do NOT call Monitor.print() or Bridge.call() inside
// them; that can deadlock the Bridge.
int32_t get_distance() { return latest_distance_mm; }

void set_led_level(int32_t level) {
  led_level = (level < 0 || level > 4) ? 0 : level;
  last_alert_cmd_ms = millis();
}

void set_alert(bool on) {
  set_led_level(on ? 3 : 0);
}

// Start (or restart) the VL53L0X. Called at power-up and again every few
// seconds while it does not answer, so a loose 3.3V/GND/SDA/SCL wire that is
// pushed back in works again without restarting the app.
bool start_distance_sensor() {
  sensor.setTimeout(DISTANCE_TIMEOUT_MS);
  if (!sensor.init()) {
    return false;
  }
  sensor.startContinuous();
  return true;
}

void write_leds(bool red, bool yellow, bool green) {
  digitalWrite(RED_LED_PIN, red ? HIGH : LOW);
  digitalWrite(YELLOW_LED_PIN, yellow ? HIGH : LOW);
  digitalWrite(GREEN_LED_PIN, green ? HIGH : LOW);
}

void setup() {
  Bridge.begin();
  Monitor.begin();

  // Register Bridge functions first, so Python can always find them even if
  // the sensor setup below fails or hangs.
  Bridge.provide("get_distance", get_distance);
  Bridge.provide("set_alert", set_alert);
  Bridge.provide("set_led_level", set_led_level);
  Monitor.println("[MCU] sketch v5 (distance + 3 LEDs) started");

  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(YELLOW_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  // Self-test at power-up: each pin alone for 1.5 s, announced on Monitor.
  // Exactly ONE LED should light at each step.
  Monitor.println("[LED TEST] D8 only  -> RED should be on");
  write_leds(true, false, false);  delay(1500);
  Monitor.println("[LED TEST] D9 only  -> YELLOW should be on");
  write_leds(false, true, false);  delay(1500);
  Monitor.println("[LED TEST] D10 only -> GREEN should be on");
  write_leds(false, false, true);  delay(1500);
  write_leds(false, false, false);
  Monitor.println("[LED TEST] done");

  Wire.begin();   // header SDA/SCL. For Qwiic: Wire1.begin(); sensor.setBus(&Wire1);
  distance_ready = start_distance_sensor();
  last_init_try_ms = millis();
  if (distance_ready) {
    Monitor.println("[VL53L0X] init OK");
  } else {
    Monitor.println("[VL53L0X] init FAILED - check 3.3V/GND/SDA/SCL (0x29). Retrying every 3 s");
  }
}

void loop() {
  uint32_t now = millis();

  // ---- VL53L0X ----
  if (!distance_ready && now - last_init_try_ms >= DISTANCE_RETRY_MS) {
    last_init_try_ms = now;
    if (start_distance_sensor()) {
      distance_ready = true;
      distance_timeouts = 0;
      Monitor.println("[VL53L0X] init OK (retry)");
    }
  }
  if (distance_ready && now - last_distance_ms >= DISTANCE_INTERVAL_MS) {
    last_distance_ms = now;
    uint16_t mm = sensor.readRangeContinuousMillimeters();
    if (sensor.timeoutOccurred()) {
      latest_distance_mm = -1;
      distance_timeouts++;
      if (distance_timeouts >= MAX_DISTANCE_TIMEOUTS) {
        distance_ready = false;
        distance_timeouts = 0;
        last_init_try_ms = now;
        Monitor.println("[VL53L0X] no reply - check 3.3V/GND/SDA/SCL. Retrying every 3 s");
      }
    } else {
      distance_timeouts = 0;
      latest_distance_mm = (mm >= OUT_OF_RANGE_MM) ? -1 : (int32_t)mm;
    }
  }

  // ---- LEDs ----
  // If Linux stops sending (app stopped), switch everything off.
  int32_t level = (now - last_alert_cmd_ms < ALERT_TIMEOUT_MS) ? led_level : 0;
  if (now - last_blink_ms >= LED_BLINK_MS) {
    last_blink_ms = now;
    led_state = !led_state;           // shared blink phase
  }
  switch (level) {
    case 1: write_leds(false, false, true);        break;  // good
    case 2: write_leds(false, true, false);        break;  // bad, not yet alert
    case 3: write_leds(led_state, false, false);   break;  // alert, red blinks
    case 4: write_leds(false, false, led_state);   break;  // calibrating
    default: write_leds(false, false, false);      break;  // off
  }

  // ---- Monitor log ----
  if (now - last_log_ms >= LOG_INTERVAL_MS) {
    last_log_ms = now;
    Monitor.print("[MCU] distance_mm=");
    Monitor.print((int)latest_distance_mm);
    Monitor.print(" led_level=");
    Monitor.println((int)level);
  }
}
