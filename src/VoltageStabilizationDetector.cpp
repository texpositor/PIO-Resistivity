#include "VoltageStabilizationDetector.h"

// Constructor
VoltageStabilizationDetector::VoltageStabilizationDetector() {
    // Default configuration
    windowSize = 10;            // Must be <= MAX_WINDOW_SIZE
    windowTolerance = 0.01f;    // 10mV tolerance
    maxRateOfChange = 0.05f;    // 50mV per second max change
    requiredStableSamples = 10;
    method = COMBINED;
    
    reset();
}

// Configure the detector on the fly
void VoltageStabilizationDetector::configure(float winTol, float maxRate, int required) {
    windowTolerance = winTol;
    maxRateOfChange = maxRate;
    requiredStableSamples = required;
}

// Add a new voltage reading and check if stabilized
bool VoltageStabilizationDetector::addReading(float voltage, unsigned long timestamp) {
    if (timestamp == 0) {
        timestamp = millis();
    }
    
    // Update moving window buffer
    windowBuffer[windowIndex] = voltage;
    windowIndex = (windowIndex + 1) % windowSize;
    if (windowCount < windowSize) {
        windowCount++;
    }
    
    // Update rate of change buffer
    if (!firstSample) {
        //Cast to float BEFORE dividing to ensure fractional accuracy
        float dt = static_cast<float>(timestamp - lastSampleTime) / 1000.0f;
        
        // Ensure time actually moved forward to prevent divide-by-zero or stale math
        if (dt > 0.0001f) { 
            float roc = abs(voltage - lastVoltage) / dt;
            
            // Optimization: Subtract oldest value from running sum before overwriting it
            if (rocCount == windowSize) {
                rocSum -= rocBuffer[rocIndex];
            }
            
            // Store new ROC and add it to running sum
            rocBuffer[rocIndex] = roc;
            rocSum += roc;
            
            rocIndex = (rocIndex + 1) % windowSize;
            if (rocCount < windowSize) {
                rocCount++;
            }
        }
    }
    
    lastVoltage = voltage;
    lastSampleTime = timestamp;
    firstSample = false;
    
    // Guard clause: Ensure we have collected enough data to make a decision
    if (windowCount < windowSize || rocCount < (windowSize / 2)) {
        stableCount = 0;
        return false;
    }
    
    // Check stabilization criteria
    bool isStable = false;
    switch (method) {
        case WINDOW_ONLY:
            isStable = checkWindowStability();
            break;
        case ROC_ONLY:
            isStable = checkRateOfChange();
            break;
        case COMBINED:
            isStable = checkWindowStability() && checkRateOfChange();
            break;
    }
    
    // Track successive stable samples
    if (isStable) {
        if (stableCount < requiredStableSamples) {
            stableCount++;
        }
    } else {
        stableCount = 0; // Immediately break the chain if a reading spikes
    }
    
    // FIX: Returns true continuously as long as the voltage remains stabilized
    return (stableCount >= requiredStableSamples);
}

// Peak-to-peak variance check (O(N) - acceptable for small window sizes)
bool VoltageStabilizationDetector::checkWindowStability() {
    float minV = windowBuffer[0];
    float maxV = windowBuffer[0];
    
    for (int i = 1; i < windowCount; i++) {
        if (windowBuffer[i] < minV) minV = windowBuffer[i];
        if (windowBuffer[i] > maxV) maxV = windowBuffer[i];
    }
    
    return (maxV - minV) <= windowTolerance;
}

// Optimized Rate of Change check using running sum (O(1) Constant Time)
bool VoltageStabilizationDetector::checkRateOfChange() {
    if (rocCount == 0) return false;
    
    float avgROC = rocSum / static_cast<float>(rocCount);
    return avgROC <= maxRateOfChange;
}

// Reset detector state completely
void VoltageStabilizationDetector::reset() {
    windowCount = 0;
    rocCount = 0;
    stableCount = 0;
    windowIndex = 0;
    rocIndex = 0;
    rocSum = 0.0f;
    lastVoltage = 0.0f;
    lastSampleTime = 0;
    firstSample = true;
    
    // Clear buffers to remove garbage values
    for (int i = 0; i < MAX_WINDOW_SIZE; i++) {
        windowBuffer[i] = 0.0f;
        rocBuffer[i] = 0.0f;
    }
}