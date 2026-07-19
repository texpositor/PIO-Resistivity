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
VoltageStabilizationDetector stabilizationDetector;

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
void startMeasurement(int channelNum, bool reversed);
bool updateMeasurement();
String formatMeasurementJson();
void startCycle();

// ===== IMPLEMENTATION =====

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

float readVoltage() {
    int16_t adcValue = ads.readADC_SingleEnded(0);
    return ads.computeVolts(adcValue);
}

float readCurrent_mA() {
    if (!ina228Ready) {
        return 0.0f;
    }
    return (ina228.getCurrent() / 2.0f) * 1000.0f;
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
    stabilizationDetector.reset();
    
    // Set relays
    int chIndex = channelNum - 1;
    allChannelsOff();
    relayOn(chIndex);
    
    if (!reversed) {      
        relayOff(RELAY_IDX_CNG);
        relayOn(RELAY_IDX_PWR);
        logOutput("Starting FORWARD measurement CH%d\n", channelNum);
    } else {
        relayOff(RELAY_IDX_PWR);
        relayOn(RELAY_IDX_CNG);
        delay(50); // Let relay settle
        relayOn(RELAY_IDX_PWR);
        logOutput("Starting REVERSE measurement CH%d\n", channelNum);
    }
}

bool updateMeasurement() {
    if (measCtx.phase == IDLE) return false;
    
    if (measCtx.phase == WAITING_STABILIZATION) {
        // Read current values
        float voltage = readVoltage();
        float current = readCurrent_mA();
        measCtx.instantVoltage = voltage;
        measCtx.instantCurrent_mA = current;
        
        // Check stabilization only every 1 second
        if (millis() - measCtx.lastStabilizationCheckTime >= STABILIZATION_CHECK_INTERVAL_MS) {
            measCtx.stabilized = stabilizationDetector.addReading(voltage);
            measCtx.lastStabilizationCheckTime = millis();
        }
        
        // Send JSON update (only when not in a READ command sequence)
        // The Android app polls for JSON, we just store the values
        // and send JSON on request via the JSON command
        
        if (measCtx.stabilized) {
            logOutput("CH%d %s stabilized at %.4f V, %.3f mA\n", 
                     measCtx.channel, 
                     measCtx.reversed ? "REVERSED" : "FORWARD",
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
                measCtx.sumVoltage += readVoltage();
                measCtx.sumCurrent += readCurrent_mA();
                measCtx.sampleCount++;
            }
        } else {
            // Done averaging
            measCtx.averageVoltage = measCtx.sumVoltage / NUM_SAMPLE_OFFSETS;
            measCtx.averageValid = true;
            measCtx.instantCurrent_mA = measCtx.sumCurrent / NUM_SAMPLE_OFFSETS;
            
            logOutput("CH%d %s average: %.4f V, %.3f mA\n",
                     measCtx.channel,
                     measCtx.reversed ? "REVERSED" : "FORWARD",
                     measCtx.averageVoltage,
                     measCtx.instantCurrent_mA);
            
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
    relayOff(RELAY_IDX_CNG);
    relayOff(chIndex);
    
    if (!measCtx.reversed) {
        measCtx.forwardDone = true;
    } else {
        measCtx.reverseDone = true;
    }
    
    // Send END message
    if (measCtx.forwardDone && measCtx.reverseDone) {
        logOutput("END: CH%d complete\n", measCtx.channel);
        measCtx.forwardDone = false;
        measCtx.reverseDone = false;
        measCtx.phase = IDLE;
    } else {
        // Start reverse measurement
        startMeasurement(measCtx.channel, true);
    }
}

// ===== JSON FORMATTING =====

String formatMeasurementJson() {
    char buffer[192];
    const char* direction = measCtx.reversed ? "REVERSED" : "FORWARD";
    
    if (measCtx.averageValid) {
        snprintf(buffer, sizeof(buffer),
                "{\"channel\":%d,\"voltage\":%.4f,\"current_ma\":%.4f,\"direction\":\"%s\",\"stabilized\":%s,\"average_voltage\":%.4f}",
                measCtx.channel,
                measCtx.instantVoltage,
                measCtx.instantCurrent_mA,
                direction,
                measCtx.stabilized ? "true" : "false",
                measCtx.averageVoltage);
    } else {
        snprintf(buffer, sizeof(buffer),
                "{\"channel\":%d,\"voltage\":%.4f,\"current_ma\":%.4f,\"direction\":\"%s\",\"stabilized\":%s,\"average_voltage\":0.0}",
                measCtx.channel,
                measCtx.instantVoltage,
                measCtx.instantCurrent_mA,
                direction,
                measCtx.stabilized ? "true" : "false");
    }
    return String(buffer);
}

// ===== COMMAND HANDLING =====

void processCommand(String cmd) {
    cmd.trim();
    cmd.toUpperCase();
    
    // Log all commands except JSON to reduce noise
    if (cmd != "JSON") {
        logOutput("Command received: %s\n", cmd.c_str());
    }
    
    if (cmd == "HELP") {
        printHelp();
    } 
    else if (cmd == "STATUS") {
        showStatus();
    } 
    else if (cmd == "ALLOFF") {
        allRelaysOff();
        logOutput("All relays turned OFF\n");
        showStatus();
    } 
    else if (cmd == "SHOWSET") {
        showStabSettings();
    } 
    else if (cmd == "JSON") {
        // Send JSON immediately - this is the key fix!
        String json = formatMeasurementJson();
        logOutput("%s\n", json.c_str());
    } 
    else if (cmd == "RUN") {
        if (cycleRunning) {
            logOutput("A cycle is already running. Wait for completion.\n");
        } else {
            runRequested = true;
            logOutput("Run command accepted. Starting cycle shortly...\n");
        }
    } 
    else if (cmd.startsWith("READ")) {
        int channelNum = cmd.substring(4).toInt();
        if (channelNum >= 1 && channelNum <= NUM_CHANNEL_RELAYS) {
            if (cycleRunning || measCtx.phase != IDLE) {
                logOutput("ERR: Measurement in progress\n");
            } else {
                // Start the measurement, it will run in the main loop
                currentChannel = channelNum;
                startMeasurement(channelNum, false);
                // The END message will be sent when both forward and reverse are done
            }
        } else {
            logOutput("Invalid channel number! Use 1-%d\n", NUM_CHANNEL_RELAYS);
        }
    } 
    else if (cmd.startsWith("SETTOL")) {
        float value = cmd.substring(6).toFloat();
        if (value > 0.0) {
            voltageTolerance = value;
            stabilizationDetector.configure(voltageTolerance, 0.01f, 10);
            logOutput("Voltage tolerance set to %.4f V\n", voltageTolerance);
        } else {
            logOutput("Invalid tolerance value\n");
        }
    } 
    else if (cmd.startsWith("ON")) {
        int relayNum = cmd.substring(2).toInt();
        if (relayNum >= 1 && relayNum <= NUM_RELAYS) {
            relayOn(relayNum - 1);
            logOutput("Relay %s ON\n", relayNames[relayNum - 1]);
            showStatus();
        } else {
            logOutput("Invalid relay number! Use 1-%d\n", NUM_RELAYS);
        }
    } 
    else if (cmd.startsWith("OFF")) {
        int relayNum = cmd.substring(3).toInt();
        if (relayNum >= 1 && relayNum <= NUM_RELAYS) {
            relayOff(relayNum - 1);
            logOutput("Relay %s OFF\n", relayNames[relayNum - 1]);
            showStatus();
        } else {
            logOutput("Invalid relay number! Use 1-%d\n", NUM_RELAYS);
        }
    } 
    else {
        logOutput("Unknown command: %s\n", cmd.c_str());
        logOutput("Type 'help' for available commands\n");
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
    String helpMsg = "\n=== Available Commands ===\n";
    helpMsg += "help       - Show this menu\n";
    helpMsg += "status     - Show all relay states\n";
    helpMsg += "alloff     - Turn ALL relays OFF\n";
    helpMsg += "onX        - Turn relay X ON (e.g., on1)\n";
    helpMsg += "offX       - Turn relay X OFF (e.g., off1)\n";
    helpMsg += "readX      - Read channel X (1-8)\n";
    helpMsg += "run        - Start one measurement cycle (CH1-CH8)\n";
    helpMsg += "showset    - Show stabilization settings\n";
    helpMsg += "settol X   - Set voltage tolerance (V, default 0.002)\n";
    helpMsg += "json       - Output current reading as JSON\n";
    helpMsg += "===========================\n";
    logOutput("%s", helpMsg.c_str());
}

void showStatus() {
    logOutput("\n=== Relay Status ===\n");
    for (int i = 0; i < NUM_RELAYS; i++) {
        int state = digitalRead(relayPins[i]);
        logOutput("%s: %s (pin %d)\n", 
                 relayNames[i], 
                 state == LOW ? "ON" : "OFF",
                 relayPins[i]);
    }
    logOutput("Current reading: %s\n", formatMeasurementJson().c_str());
    logOutput("===================\n");
}

void showStabSettings() {
    logOutput("\n=== Stabilization Settings ===\n");
    logOutput("Voltage Window Tolerance: %.4f V\n", voltageTolerance);
    logOutput("Required Stable Samples: 10 (at 1s intervals = 10s minimum)\n");
    logOutput("Max Rate of Change: 0.01 V/s\n");
    logOutput("Averaging Samples: %d at offsets 53-97ms\n", NUM_SAMPLE_OFFSETS);
    logOutput("==============================\n");
}

void startCycle() {
    if (cycleRunning) return;
    cycleRunning = true;
    currentChannel = 1;
    logOutput("=== Starting measurement cycle ===\n");
    startMeasurement(currentChannel, false);
}

// ===== SETUP =====

void setup() {
    Serial.begin(115200);
    delay(1000);
    logOutput("\nESP32 Starting...\n");
    
    SerialBT.begin(btDeviceName);
    logOutput("Bluetooth device '%s' ready\n", btDeviceName);
    
    for (int i = 0; i < NUM_RELAYS; i++) {
        pinMode(relayPins[i], OUTPUT);
        digitalWrite(relayPins[i], HIGH);
    }
    
    // Configure stabilization detector: tolerance, max rate of change, required stable samples
    stabilizationDetector.configure(voltageTolerance, 0.01f, 10);
    
    Wire.begin(INA228_SDA, INA228_SCL);
    
    ads.setGain(GAIN_FOUR);
    if (!ads.begin(0x48)) {
        logOutput("[ERROR] ADS1115 not found\n");
    } else {
        logOutput("[OK] ADS1115 connected\n");
    }
    
    if (!ina228.begin()) {
        logOutput("[ERROR] INA228 not found\n");
    } else {
        ina228.setMaxCurrentShunt(MAX_CURRENT_A, SHUNT_RESISTOR_OHMS);
        ina228.setADCRange(false);
        ina228.setAverage(INA228_16_SAMPLES);
        ina228Ready = true;
        logOutput("[OK] INA228 connected\n");
    }
    
    logOutput("\n=== System Ready ===\n");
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
    
    // Handle RUN command
    if (runRequested && measCtx.phase == IDLE && !cycleRunning) {
        startCycle();
        runRequested = false;
    }
    
    // Check if cycle is complete
    if (cycleRunning && measCtx.phase == IDLE) {
        if (currentChannel < NUM_CHANNEL_RELAYS) {
            currentChannel++;
            startMeasurement(currentChannel, false);
        } else {
            cycleRunning = false;
            currentChannel = 0;
            logOutput("=== Cycle complete ===\n");
        }
    }
    
    delay(50); // Small delay, but commands are still processed
}