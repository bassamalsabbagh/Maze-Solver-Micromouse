#pragma once

#include <Arduino.h>

// DRV8833 dual H-bridge via ESP32 LEDC PWM.

class MotorController {
public:
    bool begin();
    bool isInitialized() const { return m_initialized; }

    // -MOTOR_PWM_MAX..+MOTOR_PWM_MAX, positive = forward.
    void setMotorPWM(int left, int right);

    // Coast.
    void stopMotors();

    // Active brake.
    void brakeMotors();

    void sleep();
    void wake();

private:
    void driveOneMotor(int chPos, int chNeg, int value);
    bool m_initialized = false;
};

extern MotorController Motors;
