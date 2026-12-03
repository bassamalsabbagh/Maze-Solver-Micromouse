#pragma once

#include <Arduino.h>

// Interrupt-driven 4x quadrature decoding for both wheels.

class EncoderManager {
public:
    bool begin();
    bool isInitialized() const;

    long getLeftCount() const;
    long getRightCount() const;

    // Both counts read together with interrupts off.
    void getCounts(long& left, long& right) const;

    // Counts -> mm, including the per-wheel scale.
    double leftCountsToMM(long counts) const;
    double rightCountsToMM(long counts) const;

    // Travel of each wheel since boot, in mm.
    void getTravelMM(double& left, double& right) const;

    // mm/s
    float getLeftSpeed() const;
    float getRightSpeed() const;

    float getLeftRPM() const;
    float getRightRPM() const;

    void resetEncoders();

    // Since the last reset, in mm.
    float getLeftDistanceMM() const;
    float getRightDistanceMM() const;
    float getDistanceMM() const;  // average of both wheels

    // Call once per control loop to update the speeds.
    void update();
};

extern EncoderManager Encoders;
