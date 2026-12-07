/*
 * ESP32 Multi-Relay + INA228 + Voltage Measurement
 * Fixed: Non-blocking measurement to prevent deadlocks
 */

#include <Wire.h>
#include <BluetoothSerial.h>
#include <INA228.h>
#include <stdarg.h>
#include <Adafruit_ADS1X15.h>
#include "slope.h"
#include "VoltageStabilizationDetector.h"

#include "esp_pm.h"
#include "esp_wifi.h"
#include <esp_bt.h>

// ===== BLUETOOTH SETUP =====
BluetoothSerial SerialBT;
const char* btDeviceName = "GeoRes";

// ===== ADS1115 (External ADC) =====
Adafruit_ADS1115 ads;

// ===== PIN DEFINITIONS =====
#define INA228_SDA 21
#define INA228_SCL 22

// CH1-CH6 sit in header order D32..D14; GPIO12 (flash-voltage strap) and 13 are left free.
#define RELAY_CH1  32
#define RELAY_CH2  33
#define RELAY_CH3  25
#define RELAY_CH4  26
#define RELAY_CH5  27
#define RELAY_CH6  14
#define RELAY_CH7  15
#define RELAY_CH8  2   // strapping pin: must be low/floating for upload mode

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

// ===== MEASUREMENT STATE MACHINE =====
enum MeasurementPhase {
    IDLE,
    WAITING_STABILIZATION,
    AVERAGING,
    COMPLETE
};

struct MeasurementContext {
    int channel = 0;
    bool reversed = false;
    int phase = IDLE;
    unsigned long lastSampleTime = 0;
    unsigned long lastStabilizationCheckTime = 0;
    int sampleCount = 0;
    float sumVoltage = 0.0f;
    float sumCurrent = 0.0f;
    float instantVoltage = 0.0f;
    float instantCurrent_mA = 0.0f;
    bool stabilized = false;
    float averageVoltage = 0.0f;
    bool averageValid = false;
    bool forwardDone = false;
    bool reverseDone = false;
};

MeasurementContext measCtx;
RollingLS rls;

// ===== STABILIZATION SETTINGS =====
float voltageTolerance = 0.002;
const unsigned long STABILIZATION_CHECK_INTERVAL_MS = 1000;

static const int SAMPLE_OFFSETS_MS[] = {53, 59, 61, 67, 71, 73, 79, 83, 89, 97};
static const int NUM_SAMPLE_OFFSETS = 10;

// ===== COMMAND STATE =====
String commandBuffer = "";
bool runRequested = false;
bool cycleRunning = false;
int currentChannel = 0;

// ===== FUNCTION PROTOTYPES =====
float readVoltage();
float readCurrent_mA();
bool detectVoltageStabilization(float tolerance, float voltage);
void showStabSettings();
void processCommand(String cmd);
void printHelp();
void showStatus();
void logOutput(const char* type, const char* format, ...);
void pollCommands();
void relayOn(int index);
void relayOff(int index);
void allRelaysOff();
void startMeasurement(int channelNum, bool reversed);
bool updateMeasurement();
String formatJSON(const char* type, const char* msg);
void startCycle();
void sendDataMessage();

// ===== IMPLEMENTATION =====
void relayOn(int index) {
    // Always power off before any other relay operation
    if (index != RELAY_IDX_PWR) {
        digitalWrite(relayPins[RELAY_IDX_PWR], LOW);
        delay(200); // Allow power relay to settle
    }

    if (index == RELAY_IDX_PWR || index == RELAY_IDX_CNG) {
        digitalWrite(relayPins[index], HIGH);
    } else {
        digitalWrite(relayPins[index], LOW);//channels are off=HIGH
    }

    delay(200);
}

void relayOff(int index) {
    // Always power off before any other relay operation
    if (index != RELAY_IDX_PWR) {
        digitalWrite(relayPins[RELAY_IDX_PWR], LOW);//channels are off=HIGH
        delay(500); 
    }

    if (index == RELAY_IDX_PWR || index == RELAY_IDX_CNG) {
        digitalWrite(relayPins[index], LOW);
    } else {
        digitalWrite(relayPins[index], HIGH); //channels are off=HIGH
    }

    delay(200);
}

void allRelaysOff() {
    digitalWrite(relayPins[RELAY_IDX_PWR], LOW);
    digitalWrite(relayPins[RELAY_IDX_CNG], LOW);
    for (int i = 0; i < NUM_CHANNEL_RELAYS; i++) {
        digitalWrite(relayPins[i], HIGH);//channels are off=HIGH
    }
}

// Returns NAN if the ADS1115 stops responding on I2C.
// (The library's readADC_Differential_0_1() waits forever in that case.)
float readVoltage() {
    // Read differential voltage between AIN0 (M electrode) and AIN1 (N electrode)
    ads.startADCReading(ADS1X15_REG_CONFIG_MUX_DIFF_0_1, /*continuous=*/false);
    uint32_t t0 = millis();
    while (!ads.conversionComplete()) {
        if (millis() - t0 > 100) {
            return NAN;
        }
        delay(1);
    }
    // The raw value is signed: positive when AIN0 > AIN1
    // Convert to volts (using your gain setting)
    int16_t adcValue = ads.getLastConversionResults();
    float voltage = ads.computeVolts(adcValue);
    //Serial.printf("Diff:%d \t Voltage: %.4f V\n", adcValue, voltage);
    return voltage;
}

float readCurrent_mA() {
    if (!ina228Ready) {
        return 0.0f;
    }
    return (ina228.getCurrent() / 2.0f) * 1000.0f;
}

bool detectVoltageStabilization(float tolerance, float voltage) {
  rls_push(&rls, voltage);

  if (rls.count >= N) {
    double slope = 0.0;
    if (rls_slope(&rls, &slope)) {
      logOutput("DEBUG", "voltage=%.4f slope=%.6f\n", voltage, slope);
      return fabs(slope) < tolerance;
    }
  }

  return false;
}

// ===== NON-BLOCKING MEASUREMENT =====

void startMeasurement(int channelNum, bool reversed) {
    measCtx.channel = channelNum;
    measCtx.reversed = reversed;
    measCtx.phase = WAITING_STABILIZATION;
    measCtx.sampleCount = 0;
    measCtx.sumVoltage = 0.0f;
    measCtx.sumCurrent = 0.0f;
    measCtx.averageValid = false;
    measCtx.stabilized = false;
    measCtx.lastSampleTime = 0;
    measCtx.lastStabilizationCheckTime = millis();
    rls_init(&rls);
    
    // Set relays
    int chIndex = channelNum - 1;
    allRelaysOff();
    relayOn(chIndex);
    
    if (!reversed) {      
        relayOff(RELAY_IDX_CNG);
        relayOn(RELAY_IDX_PWR);
        logOutput("LOG", "Starting FORWARD measurement CH%d\n", channelNum);
    } else {;
        relayOn(RELAY_IDX_CNG);
        delay(50); // Let relay settle
        relayOn(RELAY_IDX_PWR);
        logOutput("LOG", "Starting REVERSE measurement CH%d\n", channelNum);
    }
}

// ADS1115 stopped responding: kill HV/relays and abort rather than hang.
static bool abortMeasurementI2C() {
    allRelaysOff();
    measCtx.phase = IDLE;
    cycleRunning = false;
    logOutput("ERR", "ADS1115 not responding on I2C - measurement CH%d aborted, relays off",
              measCtx.channel);
    return false;
}

bool updateMeasurement() {
    if (measCtx.phase == IDLE) return false;
    
    if (measCtx.phase == WAITING_STABILIZATION) {
        // Read current values
        float voltage = readVoltage();
        if (isnan(voltage)) return abortMeasurementI2C();
        float current = readCurrent_mA();
        measCtx.instantVoltage = voltage;
        measCtx.instantCurrent_mA = current;
        
        // Check stabilization only every 1 second
        if (millis() - measCtx.lastStabilizationCheckTime >= STABILIZATION_CHECK_INTERVAL_MS) {
            logOutput("LOG", "CH%d %s checking stabilization at %.4f V, %.3f mA\n", 
                     measCtx.channel, 
                     measCtx.reversed ? "REVERSE" : "FORWARD",
                     voltage, current);
            measCtx.stabilized = detectVoltageStabilization(voltageTolerance, voltage);
            measCtx.lastStabilizationCheckTime = millis();
        }
        
        if (measCtx.stabilized) {
            logOutput("LOG", "CH%d %s stabilized at %.4f V, %.3f mA\n", 
                     measCtx.channel, 
                     measCtx.reversed ? "REVERSE" : "FORWARD",
                     voltage, current);
            measCtx.phase = AVERAGING;
            measCtx.sampleCount = 0;
            measCtx.sumVoltage = 0.0f;
            measCtx.sumCurrent = 0.0f;
            measCtx.lastSampleTime = micros();
        }
        return true;
    }
    
    if (measCtx.phase == AVERAGING) {
        // Take samples at precise intervals
        if (measCtx.sampleCount < NUM_SAMPLE_OFFSETS) {
            unsigned long targetUs = measCtx.lastSampleTime + 
                (unsigned long)SAMPLE_OFFSETS_MS[measCtx.sampleCount] * 1000UL;
            
            if (micros() >= targetUs) {
                float v = readVoltage();
                if (isnan(v)) return abortMeasurementI2C();
                measCtx.sumVoltage += v;
                measCtx.sumCurrent += readCurrent_mA();
                measCtx.sampleCount++;
            }
        } else {
            // Done averaging
            measCtx.averageVoltage = measCtx.sumVoltage / NUM_SAMPLE_OFFSETS;
            measCtx.averageValid = true;
            measCtx.instantCurrent_mA = measCtx.sumCurrent / NUM_SAMPLE_OFFSETS;
            
            logOutput("LOG", "CH%d %s average: %.4f V, %.3f mA\n",
                     measCtx.channel,
                     measCtx.reversed ? "REVERSE" : "FORWARD",
                     measCtx.averageVoltage,
                     measCtx.instantCurrent_mA);
            
            // Send DATA message when averaging is complete
            sendDataMessage();
            
            measCtx.phase = COMPLETE;
        }
        return true;
    }
    
    return false;
}

bool isMeasurementComplete() {
    return measCtx.phase == COMPLETE;
}

void finishMeasurement() {
    // Turn off relays
    int chIndex = measCtx.channel - 1;
    relayOff(RELAY_IDX_PWR);
    delay(200); // Allow power relay to settle
    relayOff(RELAY_IDX_CNG);
    relayOff(chIndex);
    
    if (!measCtx.reversed) {
        measCtx.forwardDone = true;
    } else {
        measCtx.reverseDone = true;
    }
    
    // Send END message
    if (measCtx.forwardDone && measCtx.reverseDone) {
        logOutput("END", "CH%d complete\n", measCtx.channel);
        measCtx.forwardDone = false;
        measCtx.reverseDone = false;
        measCtx.phase = IDLE;
    } else {
        // Start reverse measurement
        startMeasurement(measCtx.channel, true);
    }
}

// ===== LOGGING =====
void logOutput(const char* type, const char* format, ...) {
    char buffer[512];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    
    // Remove trailing newline if present
    String msg = String(buffer);
    msg.trim();
    
    Serial.println(type + String(": ") + msg);
    // Format as JSON for bluetooth
    String json = formatJSON(type, msg.c_str());    
    SerialBT.println(json);
    //Serial.println(json);
}

// ===== JSON FORMATTING =====
String formatJSON(const char* type, const char* msg) {
    char buffer[512];
    const char* direction = measCtx.reversed ? "REVERSED" : "FORWARD";
    
    // Escape double quotes in msg
    String escapedMsg = String(msg);
    escapedMsg.replace("\"", "\\\"");
    
    if (measCtx.averageValid) {
        snprintf(buffer, sizeof(buffer),
                "{\"type\":\"%s\",\"msg\":\"%s\",\"channel\":%d,\"voltage\":%.4f,\"current_ma\":%.4f,\"direction\":\"%s\",\"stabilized\":%s,\"average_voltage\":%.4f}",
                type,
                escapedMsg.c_str(),
                measCtx.channel,
                measCtx.instantVoltage,
                measCtx.instantCurrent_mA,
                direction,
                measCtx.stabilized ? "true" : "false",
                measCtx.averageVoltage);
    } else {
        snprintf(buffer, sizeof(buffer),
                "{\"type\":\"%s\",\"msg\":\"%s\",\"channel\":%d,\"voltage\":%.4f,\"current_ma\":%.4f,\"direction\":\"%s\",\"stabilized\":%s,\"average_voltage\":0.0}",
                type,
                escapedMsg.c_str(),
                measCtx.channel,
                measCtx.instantVoltage,
                measCtx.instantCurrent_mA,
                direction,
                measCtx.stabilized ? "true" : "false");
    }
    return String(buffer);
}

void sendDataMessage() {
    char buffer[512];
    const char* direction = measCtx.reversed ? "REVERSED" : "FORWARD";
    
    snprintf(buffer, sizeof(buffer),
            "{\"type\":\"DATA\",\"msg\":\"Averaging complete\",\"channel\":%d,\"voltage\":%.4f,\"current_ma\":%.4f,\"direction\":\"%s\",\"stabilized\":%s,\"average_voltage\":%.4f}",
            measCtx.channel,
            measCtx.instantVoltage,
            measCtx.instantCurrent_mA,
            direction,
            measCtx.stabilized ? "true" : "false",
            measCtx.averageVoltage);
    
    SerialBT.println(buffer);
    Serial.println(buffer);
}


// ===== COMMAND HANDLING =====

void processCommand(String cmd) {
    cmd.trim();
    cmd.toUpperCase();
    
    // Log all commands except JSON to reduce noise
    if (cmd != "JSON") {
        logOutput("LOG", "Command received: %s", cmd.c_str());
    }
    
    if (cmd == "HELP") {
        printHelp();
    } 
    else if (cmd == "STATUS") {
        showStatus();
    } 
    else if (cmd == "ALLOFF") {
        allRelaysOff();
        logOutput("LOG", "All relays turned OFF");
        showStatus();
    } 
    else if (cmd == "SHOWSET") {
        showStabSettings();
    } 
    else if (cmd == "JSON") {
        // Send JSON
        String json = formatJSON("DATA", "Measured data");
        Serial.println(json);
        SerialBT.println(json);
    } 
    else if (cmd.startsWith("READ")) {
        int channelNum = cmd.substring(4).toInt();
        if (channelNum >= 1 && channelNum <= NUM_CHANNEL_RELAYS) {
            if (cycleRunning || measCtx.phase != IDLE) {
                logOutput("ERR", "Measurement in progress");
            } else {
                // Start the measurement, it will run in the main loop
                currentChannel = channelNum;
                startMeasurement(channelNum, false);
                // The END message will be sent when both forward and reverse are done
            }
        } else {
            logOutput("ERR", "Invalid channel number! Use 1-%d", NUM_CHANNEL_RELAYS);
        }
    }
    else if (cmd.startsWith("SETTOL"))
    {
        String value = cmd.substring(6);
        value.trim();
        if (value.length() > 0)        {
            float newTol = value.toFloat();
            if (newTol > 0.0) {
                voltageTolerance = newTol;
                logOutput("LOG", "Voltage tolerance set to %.4f V", voltageTolerance);
            }  else    {
                logOutput("ERR", "Invalid tolerance value");
            }
        }
    }
    else if (cmd.startsWith("ON")) {
        int relayNum = cmd.substring(2).toInt();
        if (relayNum >= 1 && relayNum <= NUM_RELAYS) {
            relayOn(relayNum - 1);
            logOutput("LOG", "Relay %s ON", relayNames[relayNum - 1]);
            showStatus();
        } else {
            logOutput("ERR", "Invalid relay number! Use 1-%d", NUM_RELAYS);
        }
    } 
    else if (cmd.startsWith("OFF")) {
        int relayNum = cmd.substring(3).toInt();
        if (relayNum >= 1 && relayNum <= NUM_RELAYS) {
            relayOff(relayNum - 1);
            logOutput("LOG", "Relay %s OFF", relayNames[relayNum - 1]);
            showStatus();
        } else {
            logOutput("ERR", "Invalid relay number! Use 1-%d", NUM_RELAYS);
        }
    } 
    else {
        logOutput("ERR", "Unknown command: %s", cmd.c_str());
        logOutput("LOG", "Type 'help' for available commands");
    }
}

void pollCommands() {
    // Bluetooth
    while (SerialBT.available()) {
        char c = SerialBT.read();
        if (c != '\n' && c != '\r') {
            commandBuffer += c;
        } else if (commandBuffer.length() > 0) {
            processCommand(commandBuffer);
            commandBuffer = "";
        }
    }
    
    // USB Serial
    while (Serial.available()) {
        char c = Serial.read();
        if (c != '\n' && c != '\r') {
            commandBuffer += c;
        } else if (commandBuffer.length() > 0) {
            processCommand(commandBuffer);
            commandBuffer = "";
        }
    }
}

void printHelp() {
    logOutput("LOG", "=== Available Commands ===");
    logOutput("LOG", "help       - Show this menu");
    logOutput("LOG", "status     - Show all relay states");
    logOutput("LOG", "alloff     - Turn ALL relays OFF");
    logOutput("LOG", "onX        - Turn relay X ON (e.g., on1)");
    logOutput("LOG", "offX       - Turn relay X OFF (e.g., off1)");
    logOutput("LOG", "readX      - Read channel X (1-8)");
    logOutput("LOG", "showset    - Show stabilization settings");
    logOutput("LOG", "settol X   - Set voltage tolerance (V, default 0.002)");
    logOutput("LOG", "json       - Output current reading as JSON");
    logOutput("LOG", "===========================");
}

void showStatus() {
    logOutput("LOG", "=== Relay Status ===");
    for (int i = 0; i < NUM_RELAYS; i++) {
        int state = digitalRead(relayPins[i]);
        logOutput("LOG", "%s: %s (pin %d)", 
                 relayNames[i], 
                 state == LOW ? "ON" : "OFF",
                 relayPins[i]);
    }
    logOutput("LOG", "Current reading: %s", formatJSON("DATA", "Status reading").c_str());
    logOutput("LOG", "===================");
}

void showStabSettings() {
    logOutput("LOG", "=== Stabilization Settings ===");
    logOutput("LOG", "Voltage Window Tolerance: %.4f V", voltageTolerance);
    logOutput("LOG", "Required Stable Samples: 10 (at 1s intervals = 10s minimum)");
    logOutput("LOG", "Max Rate of Change: 0.01 V/s");
    logOutput("LOG", "Averaging Samples: %d at offsets 53-97ms", NUM_SAMPLE_OFFSETS);
    logOutput("LOG", "==============================");
}

void startCycle() {
    if (cycleRunning) return;
    cycleRunning = true;
    currentChannel = 1;
    logOutput("LOG", "=== Starting measurement cycle ===");
    startMeasurement(currentChannel, false);
}

// ===== SETUP =====

void setup() {
    Serial.begin(115200);
    delay(1000);
    logOutput("LOG", "ESP32 Starting...");
    

    // WiFi is never started (no WiFi.begin/WiFi.mode), so it is already off.
    // Calling esp_wifi_stop()/esp_wifi_deinit() on an uninitialised stack can hang.

    logOutput("LOG", "Starting Bluetooth...");
    SerialBT.begin(btDeviceName);

    logOutput("LOG", "Bluetooth device '%s' ready", btDeviceName);
    
    for (int i = 0; i < NUM_RELAYS; i++) {
        pinMode(relayPins[i], OUTPUT);
        if (i == RELAY_IDX_PWR || i == RELAY_IDX_CNG) {
            digitalWrite(relayPins[i], LOW); // Power and CNG relays are active HIGH
        } else {
            digitalWrite(relayPins[i], HIGH);
        }
    }
    
    // Configure rolling least squares for stabilization detection
    rls_init(&rls);
    
    Wire.begin(INA228_SDA, INA228_SCL);
    Wire.setClock(100000);
    
        // Use maximum gain for microvolt resolution
    ads.setGain(GAIN_FOUR);  
    // GAIN_SIXTEEN for ±0.256V range, 7.8125 µV resolution
    // GAIN_EIGHT for ±0.512V range, 15.625 µV resolution    
    if (!ads.begin(0x48)) {
        logOutput("ERR", "ADS1115 not found");
    } else {
        logOutput("LOG", "ADS1115 connected, gain set to ±1.024V");
    }
    
    if (!ina228.begin()) {
        logOutput("ERR", "INA228 not found");
    } else {
        ina228.setMaxCurrentShunt(MAX_CURRENT_A, SHUNT_RESISTOR_OHMS);
        ina228.setADCRange(false);
        ina228.setAverage(INA228_16_SAMPLES);
        ina228Ready = true;
        logOutput("LOG", "INA228 connected");
    }
    
    logOutput("LOG", "=== System Ready ===");
    printHelp();
}

// ===== MAIN LOOP =====

void loop() {
    // Process commands immediately - this is the key fix!
    pollCommands();
    
    // Handle measurement state machine
    if (measCtx.phase != IDLE) {
        if (updateMeasurement()) {
            if (isMeasurementComplete()) {
                finishMeasurement();
            }
        }
    }
        
    delay(50); // Small delay, but commands are still processed
}