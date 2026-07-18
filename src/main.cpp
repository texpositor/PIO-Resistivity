/*
 * ESP32 Multi-Relay + INA228 + Voltage Measurement
 * Resistivity measurement: cycle CH1-CH8 with forward/reverse readings
 */

#include <Wire.h>
#include <BluetoothSerial.h>
#include <INA228.h>
#include <stdarg.h>
#include <Adafruit_ADS1X15.h>

#include "slope.h"

// ===== BLUETOOTH SETUP =====
BluetoothSerial SerialBT;
const char* btDeviceName = "ESP32_Relay_Controller";

// ===== ADS1115 (External ADC) =====
Adafruit_ADS1115 ads;

// ===== PIN DEFINITIONS =====
#define INA228_SDA 21
#define INA228_SCL 22

#define RELAY_CH1  25
#define RELAY_CH2  26
#define RELAY_CH3  27
#define RELAY_CH4  14
#define RELAY_CH5  12
#define RELAY_CH6  13
#define RELAY_CH7  15
#define RELAY_CH8  2

#define RELAY_PWR    4
#define RELAY_CNG    5

int relayPins[] = {RELAY_CH1, RELAY_CH2, RELAY_CH3, RELAY_CH4,
                   RELAY_CH5, RELAY_CH6, RELAY_CH7, RELAY_CH8,
                   RELAY_PWR, RELAY_CNG};
const int NUM_RELAYS = 10;
const int NUM_CHANNEL_RELAYS = 8;
const int RELAY_IDX_PWR = 8;
const int RELAY_IDX_CNG = 9;

const char* relayNames[] = {"CH1", "CH2", "CH3", "CH4", "CH5", "CH6", "CH7", "CH8", "PWR", "CNG"};

const float MAX_CURRENT_A = 0.2;
const float SHUNT_RESISTOR_OHMS = 1.0;

INA228 ina228(0x40);
bool ina228Ready = false;

String bluetoothString = "";

RollingLS rls;
float voltageTolerance = 0.002;

float currentTolerance = 0.01;
float currentMaxRate = 0.05;
int currentRequiredSamples = 10;

static const int SAMPLE_OFFSETS_MS[] = {53, 59, 61, 67, 71, 73, 79, 83, 89, 97};
static const int NUM_SAMPLE_OFFSETS = 10;

float readVoltage();
bool detectVoltageStabilization(float tolerance, float voltage);
void showStabSettings();
void processCommand(String cmd);
void printHelp();
void showStatus();
void logOutput(const char* format, ...);
void pollCommands();
void relayOn(int index);
void relayOff(int index);
void allChannelsOff();
void allRelaysOff();
float readFn(int channelNum, bool reversed);
void measureChannel(int channelNum);

void logOutput(const char* format, ...) {
  char buffer[512];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  Serial.print(buffer);
  SerialBT.print(buffer);
}

void relayOn(int index) {
  digitalWrite(relayPins[index], LOW);
}

void relayOff(int index) {
  digitalWrite(relayPins[index], HIGH);
}

void allChannelsOff() {
  for (int i = 0; i < NUM_CHANNEL_RELAYS; i++) {
    relayOff(i);
  }
}

void allRelaysOff() {
  for (int i = 0; i < NUM_RELAYS; i++) {
    relayOff(i);
  }
}

bool detectVoltageStabilization(float tolerance, float voltage) {
  rls_push(&rls, voltage);

  if (rls.count >= N) {
    double slope = 0.0;
    if (rls_slope(&rls, &slope)) {
      logOutput("voltage=%.4f slope=%.6f\n", voltage, slope);
      return fabs(slope) < tolerance;
    }
  }

  return false;
}

float readVoltage() {
  int16_t adcValue = ads.readADC_SingleEnded(0);
  return ads.computeVolts(adcValue);
}

void pollCommands() {
  while (SerialBT.available()) {
    char incomingChar = SerialBT.read();
    if (incomingChar != '\n' && incomingChar != '\r') {
      bluetoothString += incomingChar;
    } else if (bluetoothString.length() > 0) {
      processCommand(bluetoothString);
      bluetoothString = "";
    }
  }

  while (Serial.available()) {
    char incomingChar = Serial.read();
    if (incomingChar != '\n' && incomingChar != '\r') {
      bluetoothString += incomingChar;
    } else if (bluetoothString.length() > 0) {
      processCommand(bluetoothString);
      bluetoothString = "";
    }
  }
}

float readFn(int channelNum, bool reversed) {
  const char* polarity = reversed ? "REVERSED" : "FORWARD";

  rls_init(&rls);

  logOutput("\n--- %s reading CH%d ---\n", polarity, channelNum);

  while (true) {
    float voltage = readVoltage();
    logOutput("%s CH%d: %.4f V (waiting for stabilization)\n", polarity, channelNum, voltage);

    if (detectVoltageStabilization(voltageTolerance, voltage)) {
      break;
    }

    for (int i = 0; i < 10; i++) {
      delay(100);
      pollCommands();
    }
  }

  float stabilizedVoltage = readVoltage();
  logOutput("%s CH%d stabilized at %.4f V\n", polarity, channelNum, stabilizedVoltage);

  float sum = 0.0f;
  unsigned long t0 = micros();

  for (int i = 0; i < NUM_SAMPLE_OFFSETS; i++) {
    unsigned long targetUs = t0 + (unsigned long)SAMPLE_OFFSETS_MS[i] * 1000UL;
    while (micros() < targetUs) {
      // busy-wait for precise sample timing
    }
    sum += readVoltage();
  }

  float average = sum / NUM_SAMPLE_OFFSETS;
  logOutput("%s CH%d average (53-97 ms): %.4f V\n", polarity, channelNum, average);

  return average;
}

void measureChannel(int channelNum) {
  int chIndex = channelNum - 1;

  logOutput("\n=== Measuring CH%d ===\n", channelNum);

  allChannelsOff();
  relayOn(chIndex);
  relayOn(RELAY_IDX_PWR);

  readFn(channelNum, false);

  relayOff(RELAY_IDX_PWR);
  relayOn(RELAY_IDX_CNG);
  relayOn(RELAY_IDX_PWR);

  readFn(channelNum, true);

  relayOff(RELAY_IDX_PWR);
  relayOff(RELAY_IDX_CNG);
  relayOff(chIndex);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  logOutput("\nESP32 Starting...\n");

  SerialBT.begin(btDeviceName);
  logOutput("Bluetooth device named '%s' is ready to pair!\n", btDeviceName);
  logOutput("ESP32 Relay Controller Connected!\n");
  logOutput("Type 'help' for available commands\n");

  for (int i = 0; i < NUM_RELAYS; i++) {
    pinMode(relayPins[i], OUTPUT);
    digitalWrite(relayPins[i], HIGH);
    logOutput("Relay %s on pin %d initialized\n", relayNames[i], relayPins[i]);
  }

  rls_init(&rls);

  Wire.begin(INA228_SDA, INA228_SCL);

  ads.setGain(GAIN_FOUR);
  if (!ads.begin(0x48)) {
    logOutput("[ERROR] ADS1115 not found - voltage readings disabled\n");
  } else {
    logOutput("[OK] ADS1115 connected\n");
  }

  if (!ina228.begin()) {
    logOutput("[ERROR] INA228 not found - current readings disabled\n");
  } else {
    ina228.setMaxCurrentShunt(MAX_CURRENT_A, SHUNT_RESISTOR_OHMS);
    ina228.setADCRange(false);
    ina228.setAverage(INA228_16_SAMPLES);
    ina228Ready = true;
    logOutput("[OK] INA228 connected\n");
    logOutput("Max current: %.0f mA, shunt: %.1f ohms\n", MAX_CURRENT_A * 1000, SHUNT_RESISTOR_OHMS);
  }

  logOutput("\n=== System Ready ===\n");
  printHelp();
  showStabSettings();
}

void loop() {
  logOutput("\n=== Starting measurement cycle (CH1-CH8) ===\n");

  for (int rn = 1; rn <= NUM_CHANNEL_RELAYS; rn++) {
    measureChannel(rn);
    pollCommands();
  }

  logOutput("\n=== Cycle complete, restarting ===\n");
  delay(1000);
}

String formatMeasurementJson(float voltage, float current_mA) {
  char buffer[128];
  snprintf(buffer, sizeof(buffer),
           "{\"voltage\":%.3f,\"current_ma\":%.3f}",
           voltage, current_mA);
  return String(buffer);
}

void showStabSettings() {
  logOutput("\n=== Stabilization Settings ===\n");
  logOutput("Voltage Tolerance: %.4f V (%.1f mV)\n", voltageTolerance, voltageTolerance * 1000);
  logOutput("Max Rate of Change: %.3f V/s (%.1f mV/s)\n", currentMaxRate, currentMaxRate * 1000);
  logOutput("Required Stable Samples: %d\n", currentRequiredSamples);
  logOutput("Window Size: 10 (fixed)\n");
  logOutput("Method: rolling least-squares slope\n");
  logOutput("Sample offsets (ms): 53,59,61,67,71,73,79,83,89,97\n");
  logOutput("==============================\n");
}

void processCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();

  logOutput("Command received: %s\n", cmd.c_str());

  if (cmd == "HELP") {
    printHelp();
  } else if (cmd == "STATUS") {
    showStatus();
  } else if (cmd == "ALLOFF") {
    allRelaysOff();
    logOutput("All relays turned OFF\n");
    showStatus();
  } else if (cmd == "SHOWSET") {
    showStabSettings();
  } else if (cmd == "JSON") {
    float voltage = readVoltage();
    float current_mA = 0.0;
    if (ina228Ready) {
      current_mA = (ina228.getCurrent() / 2.0) * 1000.0;
    }
    logOutput("%s\n", formatMeasurementJson(voltage, current_mA).c_str());
  } else if (cmd.startsWith("SETTOL")) {
    String value = cmd.substring(6);
    value.trim();
    if (value.length() > 0) {
      float newTol = value.toFloat();
      if (newTol > 0.0) {
        voltageTolerance = newTol;
        logOutput("Voltage tolerance set to %.4f V (%.1f mV)\n", voltageTolerance, voltageTolerance * 1000);
      } else {
        logOutput("Invalid tolerance. Use a positive value in volts.\n");
      }
    } else {
      logOutput("Current voltage tolerance: %.4f V\n", voltageTolerance);
    }
  } else if (cmd.startsWith("ON")) {
    int relayNum = cmd.substring(2).toInt();
    if (relayNum >= 1 && relayNum <= NUM_RELAYS) {
      relayOn(relayNum - 1);
      logOutput("Relay %s (pin %d) turned ON\n", relayNames[relayNum - 1], relayPins[relayNum - 1]);
      showStatus();
    } else {
      logOutput("Invalid relay number! Use 1-%d\n", NUM_RELAYS);
    }
  } else if (cmd.startsWith("OFF")) {
    int relayNum = cmd.substring(3).toInt();
    if (relayNum >= 1 && relayNum <= NUM_RELAYS) {
      relayOff(relayNum - 1);
      logOutput("Relay %s (pin %d) turned OFF\n", relayNames[relayNum - 1], relayPins[relayNum - 1]);
      showStatus();
    } else {
      logOutput("Invalid relay number! Use 1-%d\n", NUM_RELAYS);
    }
  } else {
    logOutput("Unknown command: %s\n", cmd.c_str());
    logOutput("Type 'help' for available commands\n");
  }
}

void printHelp() {
  String helpMsg = "\n=== Available Commands ===\n";
  helpMsg += "help       - Show this menu\n";
  helpMsg += "status     - Show all relay states\n";
  helpMsg += "alloff     - Turn ALL relays OFF\n";
  helpMsg += "onX        - Turn relay X ON (e.g., on1, on2, on10)\n";
  helpMsg += "offX       - Turn relay X OFF (e.g., off1, off2, off10)\n";
  helpMsg += "\n--- Stabilization Commands ---\n";
  helpMsg += "showset    - Show current stabilization settings\n";
  helpMsg += "settol X   - Set voltage tolerance (V, default 0.002) e.g., settol 0.01\n";
  helpMsg += "json       - Output voltage and current as JSON\n";
  helpMsg += "\nRelay numbers:\n";
  helpMsg += "1-8: CH1-CH8 | 9: PWR | 10: CNG\n";
  helpMsg += "===========================\n";

  logOutput("%s", helpMsg.c_str());
}

void showStatus() {
  String statusMsg = "\n=== Relay Status ===\n";
  for (int i = 0; i < NUM_RELAYS; i++) {
    int state = digitalRead(relayPins[i]);
    statusMsg += String(relayNames[i]) + ": ";
    statusMsg += (state == LOW) ? "ON " : "OFF";
    statusMsg += " (pin " + String(relayPins[i]) + ")\n";
  }
  statusMsg += "===================\n";

  logOutput("%s", statusMsg.c_str());
}
