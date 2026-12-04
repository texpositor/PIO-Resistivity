#include <Wire.h>
#include <SPI.h>
//#include <BluetoothSerial.h>
//#include <INA228.h>
#include <stdarg.h>
#include <Adafruit_ADS1X15.h>
#include "slope.h"
//#include "VoltageStabilizationDetector.h"

//#include "esp_pm.h"
//#include "esp_wifi.h"
//#include <esp_bt.h>

Adafruit_ADS1115 ads;
RollingLS rls;

float readVoltage() {
  //int16_t adcValue = ads.readADC_SingleEnded(0);
  //return ads.computeVolts(adcValue);

  int16_t diff = ads.readADC_Differential_0_1(); // Measure difference between A0 and A1
  float voltage = diff * 0.1875 / 1000.0; // Convert to voltage
  Serial.printf("Diff:%d \t Voltage: %.4f V\n", diff, voltage);
  return ads.computeVolts(diff);
}

bool detectVoltageStabilization(float tolerance) {
  //tolerance is the maximum allowed slope for stabilization detection
  rls_push(&rls, readVoltage());

  if (rls.count >= N) {
    double slope = 0.0;
    if (rls_slope(&rls, &slope)) {
      Serial.printf("voltage=%.4f slope=%.6f\n", readVoltage(), slope);
      return fabs(slope) < tolerance;
    }
  }

  return false;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("ESP32 ADS1115 stabilization test starting...");

  Wire.begin(21, 22);
  ads.setGain(GAIN_FOUR);

  if (!ads.begin(0x48)) {
    Serial.println("ADS1115 not found!");
    return;
  }

  Serial.println("ADS1115 connected");
  rls_init(&rls);
}

void loop() {
  float voltage = readVoltage();
  //Serial.printf("loop voltage=%.4f V\n", voltage);

  //tolerance is the maximum allowed slope for stabilization detection
  if (detectVoltageStabilization(0.001f)) {
    Serial.printf("Voltage  %.4f V\n", voltage);
  }

  delay(1000);
}
