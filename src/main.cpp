/*
 * ESP32 Multi-Relay + INA228 + Voltage Measurement
 * Arduino IDE Compatible
 * WITH BLUETOOTH SERIAL SUPPORT
 */

#include <Wire.h>
#include <BluetoothSerial.h>  // Built-in ESP32 Bluetooth library
#include <INA228.h>  // Rob Tillaart's INA228 library (install via Library Manager)
#include <stdarg.h>  // For va_list, va_start, va_end
#include <Adafruit_ADS1X15.h>

#include "slope.h"

// ===== BLUETOOTH SETUP =====
BluetoothSerial SerialBT;
const char* btDeviceName = "ESP32_Relay_Controller"; 

// ===== ADS1115 (External ADC) =====
Adafruit_ADS1115 ads; // Use ADS1115 for higher-resolution voltage readings

// ===== PIN DEFINITIONS =====
// I2C for INA228 (fixed)
#define INA228_SDA 21
#define INA228_SCL 22

// ADS1115 connected via I2C; external ADC used instead of internal ADC pin

// 8-Channel Relay Module
#define RELAY_CH1  25
#define RELAY_CH2  26
#define RELAY_CH3  27
#define RELAY_CH4  14
#define RELAY_CH5  12
#define RELAY_CH6  13
#define RELAY_CH7  15
#define RELAY_CH8  2

// Two Extra Relays
#define RELAY_PWR    4
#define RELAY_CNG    5

// Create array for easy looping (8 + 2 = 10 relays)
int relayPins[] = {RELAY_CH1, RELAY_CH2, RELAY_CH3, RELAY_CH4, 
                   RELAY_CH5, RELAY_CH6, RELAY_CH7, RELAY_CH8,
                   RELAY_PWR, RELAY_CNG};
const int NUM_RELAYS = 10;

// Relay names for display
const char* relayNames[] = {"CH1", "CH2", "CH3", "CH4", "CH5", "CH6", "CH7", "CH8", "PWR", "CNG"};

// INA228 configuration (200mA range)
const float MAX_CURRENT_A = 0.2;
const float SHUNT_RESISTOR_OHMS = 1.0;

INA228 ina228(0x40);
bool ina228Ready = false;

// Variables for Bluetooth command handling
String bluetoothString = "";

// Voltage stabilization detector
 // Init rolling least squares
RollingLS rls; 
float voltageTolerance = 0.01;

// Current configuration values (for display)
float currentTolerance = 0.01;
float currentMaxRate = 0.05;
int currentRequiredSamples = 10;

int loopCounter = 0;

// Forward declarations for functions defined later in the file
void btPrintf(const char* format, ...);
void btPrintf(const char* format, ...);
void btPrintfln(const char* format, ...);
float readVoltage();
void showStabSettings();
void processCommand(String cmd);
void printHelp();
void showStatus();

// Helper function for formatted Bluetooth output
void btPrintf(const char* format, ...) {
  char buffer[256];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  SerialBT.print(buffer);
}

void btPrintfln(const char* format, ...) {
  char buffer[256];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  SerialBT.println(buffer);
}

void setup() {
  // Initialize Serial for USB debugging
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nESP32 Starting...");
  
  // ===== Initialize Bluetooth =====
  SerialBT.begin(btDeviceName);
  Serial.printf("Bluetooth device named '%s' is ready to pair!\n", btDeviceName);
  SerialBT.println("ESP32 Relay Controller Connected!");
  SerialBT.println("Type 'help' for available commands");
  
  // ===== 1. Initialize Relay Pins =====
  for (int i = 0; i < NUM_RELAYS; i++) {
    pinMode(relayPins[i], OUTPUT);
    digitalWrite(relayPins[i], HIGH);  // Start with relays OFF (HIGH = OFF for active-low relays)
    
    String msg = "Relay " + String(relayNames[i]) + " on pin " + String(relayPins[i]) + " initialized";
    Serial.println(msg);
    SerialBT.println(msg);
  }
  
  // ===== 2. Initialize Analog Input (external ADS1115) =====

  // Configure voltage stabilization detector
  rls_init(&rls);

  // ===== 3. Initialize I2C devices =====
  Wire.begin(INA228_SDA, INA228_SCL);

  // Initialize ADS1115 (external 16-bit ADC)
  ads.setGain(GAIN_FOUR);
  if (!ads.begin(0x48)) {
    Serial.println("[ERROR] ADS1115 not found!");
    SerialBT.println("[ERROR] ADS1115 not found - voltage readings disabled");
  } else {
    Serial.println("[OK] ADS1115 connected");
    SerialBT.println("[OK] ADS1115 connected");
  }

  // ===== 4. Initialize INA228 =====
  if (!ina228.begin()) {
    Serial.println("[ERROR] INA228 not found!");
    SerialBT.println("[ERROR] INA228 not found - current readings disabled");
  } else {
    ina228.setMaxCurrentShunt(MAX_CURRENT_A, SHUNT_RESISTOR_OHMS);
    ina228.setADCRange(false);
    ina228.setAverage(INA228_16_SAMPLES);
    ina228Ready = true;
    Serial.println("[OK] INA228 connected");
    SerialBT.println("[OK] INA228 connected");
    btPrintfln("Max current: %.0f mA, shunt: %.1f ohms", MAX_CURRENT_A * 1000, SHUNT_RESISTOR_OHMS);
  }
  
  Serial.println("\n=== System Ready ===");
  SerialBT.println("\n=== System Ready ===");
  printHelp();  // Send help menu on startup
  showStabSettings();  // Show current stabilization settings
}

void loop() {
  // ===== Read INA228 Current =====
  float current_mA = 0.0;
  if (ina228Ready) {
    current_mA = (ina228.getCurrent() / 2.0) * 1000.0;  // library reads 2x high
  }
  
  // ===== Read Analog Voltage =====
  float voltage = readVoltage(); 
  
  // Check if voltage has stabilized (every ~1 second, but check every reading)
  rls_push(&rls, voltage);
  if (loopCounter % 10 == 0) {
    double slope;
    if (rls_slope(&rls, &slope) ) {
      btPrintfln("Slope %.5f; %.3fV; %.3f mA", voltage, slope, current_mA);
      if(voltageTolerance < abs(slope)) {
        btPrintfln("VOLTAGE STABILIZED at %.3f V, current = %.3f mA", voltage, current_mA);
      /////////////////////////////////////////////////////////////////////////////
        // Take your precise measurement here
        // Perform relay actions, log data, etc.
      }
    } 
  }
  // ===== Handle Bluetooth Commands =====
  if (SerialBT.available()) {
    char incomingChar = SerialBT.read();
    if (incomingChar != '\n' && incomingChar != '\r') {
      bluetoothString += incomingChar;
    } else {
      if (bluetoothString.length() > 0) {
        processCommand(bluetoothString);
        bluetoothString = "";
      }
    }
  }
  
  // Also handle serial monitor commands (for USB debugging)
  if (Serial.available()) {
    char incomingChar = Serial.read();
    if (incomingChar != '\n' && incomingChar != '\r') {
      bluetoothString += incomingChar;
    } else {
      if (bluetoothString.length() > 0) {
        processCommand(bluetoothString);
        bluetoothString = "";
      }
    }
  }
  
  // ===== Automatic Data Output (every 5 seconds) =====
  if (loopCounter >= 50) {
    if (ina228Ready) {
      btPrintfln("DATA: Voltage = %.3f V, Current = %.3f mA", voltage, current_mA);
    } else {
      btPrintfln("DATA: Voltage = %.3f V", voltage);
    }
    loopCounter = 0;
  }
  
  loopCounter++;
  delay(100);  // Small delay (10Hz sampling rate)
}

// Helper function to read voltage with divider compensation using ADS1115
float readVoltage() {
  // Read the voltage on channel A0 (single-ended, relative to GND)
  // The ads.computeVolts() method converts the raw ADC reading to voltage
  int16_t adcValue = ads.readADC_SingleEnded(0);
  float voltage = ads.computeVolts(adcValue);
  return voltage ;
}

String formatMeasurementJson(float voltage, float current_mA) {
  char buffer[128];
  snprintf(buffer, sizeof(buffer),
           "{\"voltage\":%.3f,\"current_ma\":%.3f}",
           voltage, current_mA);
  return String(buffer);
}

// Show current stabilization settings
void showStabSettings() {
  btPrintfln("\n=== Stabilization Settings ===");
  btPrintfln("Tolerance: %.4f V (%.1f mV)", currentTolerance, currentTolerance * 1000);
  btPrintfln("Max Rate of Change: %.3f V/s (%.1f mV/s)", currentMaxRate, currentMaxRate * 1000);
  btPrintfln("Required Stable Samples: %d", currentRequiredSamples);
  btPrintfln("Window Size: 10 (fixed)");
  btPrintfln("Method: COMBINED");
  btPrintfln("==============================");
}

// Process incoming commands
void processCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  
  Serial.println("Command received: " + cmd);
  btPrintfln("Command: %s", cmd.c_str());
  
  // HELP command
  if (cmd == "HELP") {
    printHelp();
  }
  
  // STATUS command - show all relay states
  else if (cmd == "STATUS") {
    showStatus();
  }
  
  // ALL OFF - turn off all relays
  else if (cmd == "ALLOFF") {
    for (int i = 0; i < NUM_RELAYS; i++) {
      digitalWrite(relayPins[i], HIGH);  // HIGH = OFF for active-low
    }
    SerialBT.println("All relays turned OFF");
    showStatus();
  }
  
  // SHOWSET - show current stabilization settings
  else if (cmd == "SHOWSET") {
    showStabSettings();
  }

  // JSON - output voltage and current as JSON
  else if (cmd == "JSON") {
    float voltage = readVoltage();
    float current_mA = 0.0;
    if (ina228Ready) {
      current_mA = (ina228.getCurrent() / 2.0) * 1000.0;
    }
    SerialBT.println(formatMeasurementJson(voltage, current_mA));
  }
  
  // SETTOL - set voltage tolerance (e.g., SETTOL 0.005)
  else if (cmd.startsWith("SETTOL")) {
    float newTol = cmd.substring(6).toFloat();
      voltageTolerance = newTol;
      btPrintfln("Tolerance set to %.4f V (%.1f mV)", voltageTolerance);
  }
  
  
  // Single relay control: ON1, OFF1, ON2, OFF2, etc.
  else if (cmd.startsWith("ON")) {
    int relayNum = cmd.substring(2).toInt();
    if (relayNum >= 1 && relayNum <= NUM_RELAYS) {
      digitalWrite(relayPins[relayNum - 1], LOW);
      btPrintfln("Relay %s (pin %d) turned ON", relayNames[relayNum - 1], relayPins[relayNum - 1]);
      showStatus();
    } else {
      btPrintfln("Invalid relay number! Use 1-%d", NUM_RELAYS);
    }
  }
  
  else if (cmd.startsWith("OFF")) {
    int relayNum = cmd.substring(3).toInt();
    if (relayNum >= 1 && relayNum <= NUM_RELAYS) {
      digitalWrite(relayPins[relayNum - 1], HIGH);
      btPrintfln("Relay %s (pin %d) turned OFF", relayNames[relayNum - 1], relayPins[relayNum - 1]);
      showStatus();
    } else {
      btPrintfln("Invalid relay number! Use 1-%d", NUM_RELAYS);
    }
  }
  
  // Unknown command
  else {
    btPrintfln("Unknown command: %s", cmd.c_str());
    btPrintfln("Type 'help' for available commands");
  }
}

// Print help menu to Bluetooth and Serial
void printHelp() {
  String helpMsg = "\n=== Available Commands ===\n";
  helpMsg += "help       - Show this menu\n";
  helpMsg += "status     - Show all relay states\n";
  helpMsg += "alloff     - Turn ALL relays OFF\n";
  helpMsg += "onX        - Turn relay X ON (e.g., on1, on2, on10)\n";
  helpMsg += "offX       - Turn relay X OFF (e.g., off1, off2, off10)\n";
  helpMsg += "\n--- Stabilization Commands ---\n";
  helpMsg += "showset    - Show current stabilization settings\n";
  helpMsg += "settol X   - Set voltage tolerance (V) e.g., settol 0.01\n";
  helpMsg += "json       - Output voltage and current as JSON\n";
  helpMsg += "\nRelay numbers:\n";
  helpMsg += "1-8: CH1-CH8 | 9: PWR | 10: CNG\n";
  helpMsg += "===========================\n";
  
  Serial.println(helpMsg);
  SerialBT.println(helpMsg);
}

// Show current status of all relays
void showStatus() {
  String statusMsg = "\n=== Relay Status ===\n";
  for (int i = 0; i < NUM_RELAYS; i++) {
    int state = digitalRead(relayPins[i]);
    statusMsg += String(relayNames[i]) + ": ";
    statusMsg += (state == LOW) ? "ON " : "OFF";
    statusMsg += " (pin " + String(relayPins[i]) + ")\n";
  }
  statusMsg += "===================\n";
  
  Serial.println(statusMsg);
  SerialBT.println(statusMsg);
}