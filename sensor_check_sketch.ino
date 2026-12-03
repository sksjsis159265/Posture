// Sensor check: VL53L0X (I2C) + FSR left (A2) / right (A3)
// Prints to Monitor every 0.5 s and also provides values over Bridge.
#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <VL53L0X.h>

VL53L0X sensor;
bool distance_ready = false;
volatile int32_t latest_distance_mm = -1;
volatile int32_t latest_fsr_left = 0;
volatile int32_t latest_fsr_right = 0;

int32_t get_distance() { return latest_distance_mm; }
int32_t get_fsr_left() { return latest_fsr_left; }
int32_t get_fsr_right() { return latest_fsr_right; }

void setup() {
  Bridge.begin();
  Monitor.begin();
  Wire.begin();

  // 1) Is anything on the I2C bus? VL53L0X should answer at 0x29.
  Wire.beginTransmission(0x29);
  bool found = (Wire.endTransmission() == 0);
  Monitor.println(found ? "[CHECK] I2C 0x29 found" : "[CHECK] I2C 0x29 NOT found - check VCC/GND/SDA/SCL");

  // 2) Start the sensor.
  sensor.setTimeout(500);
  if (found && sensor.init()) {
    sensor.startContinuous();
    distance_ready = true;
    Monitor.println("[CHECK] VL53L0X init OK");
  } else {
    Monitor.println("[CHECK] VL53L0X init FAILED");
  }

  Bridge.provide("get_distance", get_distance);
  Bridge.provide("get_fsr_left", get_fsr_left);
  Bridge.provide("get_fsr_right", get_fsr_right);
}

void loop() {
  if (distance_ready) {
    uint16_t mm = sensor.readRangeContinuousMillimeters();
    latest_distance_mm = (sensor.timeoutOccurred() || mm >= 8000) ? -1 : mm;
  }
  latest_fsr_left = analogRead(A2);
  latest_fsr_right = analogRead(A3);

  Monitor.print("[MCU] distance_mm=");
  Monitor.print((int)latest_distance_mm);
  Monitor.print("  fsr_L(A2)=");
  Monitor.print((int)latest_fsr_left);
  Monitor.print("  fsr_R(A3)=");
  Monitor.println((int)latest_fsr_right);
  delay(500);
}
