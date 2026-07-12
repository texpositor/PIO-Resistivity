#ifndef VOLTAGE_STABILIZATION_DETECTOR_H
#define VOLTAGE_STABILIZATION_DETECTOR_H

#include <Arduino.h> // Required for millis() and abs()

enum StabilizationMethod {
    WINDOW_ONLY,
    ROC_ONLY,
    COMBINED
};

class VoltageStabilizationDetector {
public:
    VoltageStabilizationDetector();
    ~VoltageStabilizationDetector() = default; // No manual cleanup needed anymore

    void configure(float winTol, float maxRate, int required);
    bool addReading(float voltage, unsigned long timestamp = 0);
    void reset();

private:
    bool checkWindowStability();
    bool checkRateOfChange();

    // Constant maximum size to avoid dynamic memory allocation
    static const int MAX_WINDOW_SIZE = 32;

    int windowSize;
    float windowTolerance;
    float maxRateOfChange;
    int requiredStableSamples;
    StabilizationMethod method;

    // Fixed-size buffers
    float windowBuffer[MAX_WINDOW_SIZE];
    float rocBuffer[MAX_WINDOW_SIZE];

    int windowIndex;
    int windowCount;
    int rocIndex;
    int rocCount;
    int stableCount;

    unsigned long lastSampleTime;
    float lastVoltage;
    bool firstSample;
    
    // Running sum for O(1) ROC calculation optimization
    float rocSum; 
};

#endif // VOLTAGE_STABILIZATION_DETECTOR_H