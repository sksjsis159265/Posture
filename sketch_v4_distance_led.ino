// ============================================================
// Posture Monitor - MCU sketch (STM32 on Arduino UNO Q)
//
// Sensors -> Bridge -> Linux (Python main.py)
//   - VL53L0X distance (head-monitor), I2C
//   - FSR 406 x2 under the seat (left / right), analog
// Linux -> Bridge -> MCU
//   - set_led_level(0..4): traffic-light LEDs (see below)
//
// Wiring (everything 3.3 V, never 5 V):
//   VL53L0X : VIN -> 3.3V, GND -> GND, SDA -> SDA, SCL -> SCL
//   FSR left : 3.3V -- FSR -- A2 -- 10k -- GND
//   FSR right: 3.3V -- FSR -- A3 -- 10k -- GND
//   LEDs (each with its OWN 220 ohm resistor, long leg toward the pin):
//     red    : D8  -- 220 ohm -- LED -- GND
//     yellow : D9  -- 220 ohm -- LED -- GND
//     green  : D10 -- 220 ohm -- LED -- GND
//
// Library: "VL53L0X" by Pololu (add it in App Lab's library manager)
//
// Bridge functions provided to Python:
//   get_distance()  -> mm (int), -1 if no valid reading
//   get_fsr_left()  -> raw analog value (int, 0..1023), averaged
//   get_fsr_right() -> raw analog value (int, 0..1023), averaged
//   set_led_level(int) -> 0 all off, 1 green on (good), 2 yellow on (bad < hold),
//                         3 red blinking (alert), 4 green blinking (calibrating)
//   set_alert(bool)     -> kept for older main.py: true = level 3, false = level 0
// ============================================================

#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <VL53L0X.h>

// ---------- Pins ----------
const int FSR_LEFT_PIN = A2;
const int FSR_RIGHT_PIN = A3;
const int RED_LED_PIN = 8;
const int YELLOW_LED_PIN = 9;
const int GREEN_LED_PIN = 10;

// ---------- Timing ----------
const uint32_t DISTANCE_INTERVAL_MS = 50;   // 20 Hz
const uint32_t FSR_INTERVAL_MS = 20;        // 50 Hz, then smoothed
const uint32_t LED_BLINK_MS = 250;          // 2 blinks per second
const uint32_t ALERT_TIMEOUT_MS = 3000;     // LED off if Linux stops talking
const uint32_t LOG_INTERVAL_MS = 1000;

const uint16_t OUT_OF_RANGE_MM = 8000;      // VL53L0X gives ~8190 when nothing is in range
const float FSR_SMOOTHING = 0.2f;           // 0..1, higher = faster but noisier

VL53L0X sensor;
bool distance_ready = false;

// Latest values. Written in loop(), read by Bridge callbacks.
volatile int32_t latest_distance_mm = -1;
volatile int32_t latest_fsr_left = 0;
volatile int32_t latest_fsr_right = 0;
volatile int32_t led_level = 0;
volatile uint32_t last_alert_cmd_ms = 0;

float fsr_left_avg = 0.0f;
float fsr_right_avg = 0.0f;

uint32_t last_distance_ms = 0;
uint32_t last_fsr_ms = 0;
uint32_t last_blink_ms = 0;
uint32_t last_log_ms = 0;
bool led_state = false;

// ---------- Bridge callbacks ----------
// Keep these short. Do NOT call Monitor.print() or Bridge.call() inside
// them; that can deadlock the Bridge.
int32_t get_distance() { return latest_distance_mm; }
int32_t get_fsr_left() { return latest_fsr_left; }
int32_t get_fsr_right() { return latest_fsr_right; }

void set_led_level(int32_t level) {
  led_level = (level < 0 || level > 4) ? 0 : level;
  last_alert_cmd_ms = millis();
}

void set_alert(bool on) {
  set_led_level(on ? 3 : 0);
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
  Bridge.provide("get_fsr_left", get_fsr_left);
  Bridge.provide("get_fsr_right", get_fsr_right);
  Bridge.provide("set_alert", set_alert);
  Bridge.provide("set_led_level", set_led_level);
  Monitor.println("[MCU] sketch v4 (distance + FSR + 3 LEDs) started");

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
  sensor.setTimeout(500);
  if (sensor.init()) {
    sensor.startContinuous();
    distance_ready = true;
    Monitor.println("[VL53L0X] init OK");
  } else {
    Monitor.println("[VL53L0X] init FAILED - check wiring (0x29)");
  }

  fsr_left_avg = analogRead(FSR_LEFT_PIN);
  fsr_right_avg = analogRead(FSR_RIGHT_PIN);

}

void loop() {
  uint32_t now = millis();

  // ---- VL53L0X ----
  if (distance_ready && now - last_distance_ms >= DISTANCE_INTERVAL_MS) {
    last_distance_ms = now;
    uint16_t mm = sensor.readRangeContinuousMillimeters();
    if (sensor.timeoutOccurred() || mm >= OUT_OF_RANGE_MM) {
      latest_distance_mm = -1;
    } else {
      latest_distance_mm = mm;
    }
  }

  // ---- FSR x2 (smoothed) ----
  if (now - last_fsr_ms >= FSR_INTERVAL_MS) {
    last_fsr_ms = now;
    fsr_left_avg += FSR_SMOOTHING * (analogRead(FSR_LEFT_PIN) - fsr_left_avg);
    fsr_right_avg += FSR_SMOOTHING * (analogRead(FSR_RIGHT_PIN) - fsr_right_avg);
    latest_fsr_left = (int32_t)(fsr_left_avg + 0.5f);
    latest_fsr_right = (int32_t)(fsr_right_avg + 0.5f);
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
    Monitor.print(" fsr_L=");
    Monitor.print((int)latest_fsr_left);
    Monitor.print(" fsr_R=");
    Monitor.print((int)latest_fsr_right);
    Monitor.print(" led_level=");
    Monitor.println((int)level);
  }
}
