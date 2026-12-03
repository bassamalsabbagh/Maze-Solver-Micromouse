#include "MotorController.h"
#include "Config.h"
#include <esp_arduino_version.h>

MotorController Motors;

namespace {
bool attachPWM(int pin, int channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    return ledcAttachChannel(pin, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS, channel);
#else
    return ledcSetup(channel, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS) > 0 &&
           (ledcAttachPin(pin, channel), true);
#endif
}

void writePWM(int channel, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWriteChannel(channel, duty);
#else
    ledcWrite(channel, duty);
#endif
}
}

bool MotorController::begin() {
    m_initialized = false;
    // All inputs LOW (and nSLEEP LOW if wired) before attaching PWM.
    if (PIN_MOTOR_SLEEP >= 0) {
        pinMode(PIN_MOTOR_SLEEP, OUTPUT);
        digitalWrite(PIN_MOTOR_SLEEP, LOW);
    }
    pinMode(PIN_AIN1, OUTPUT); digitalWrite(PIN_AIN1, LOW);
    pinMode(PIN_AIN2, OUTPUT); digitalWrite(PIN_AIN2, LOW);
    pinMode(PIN_BIN1, OUTPUT); digitalWrite(PIN_BIN1, LOW);
    pinMode(PIN_BIN2, OUTPUT); digitalWrite(PIN_BIN2, LOW);

    bool pwmOk = true;
    pwmOk &= attachPWM(PIN_AIN1, LEDC_CH_AIN1);
    pwmOk &= attachPWM(PIN_AIN2, LEDC_CH_AIN2);
    pwmOk &= attachPWM(PIN_BIN1, LEDC_CH_BIN1);
    pwmOk &= attachPWM(PIN_BIN2, LEDC_CH_BIN2);
    if (!pwmOk) {
        Serial.println(F(
            "[MotorController] FAILED to configure LEDC PWM channels at "
            "the requested frequency/resolution. Motors will not respond. "
            "Check PWM_FREQUENCY_HZ/PWM_RESOLUTION_BITS in Config.h are "
            "achievable on this board's LEDC clock source."));
    }

    stopMotors();
    if (!pwmOk) return false;
    m_initialized = true;
    wake();
    return true;
}

void MotorController::driveOneMotor(int chPos, int chNeg, int value) {
    // Fast decay: PWM on one input, the other LOW.
    value = constrain(value, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
    if (value >= 0) {
        writePWM(chPos, value);
        writePWM(chNeg, 0);
    } else {
        writePWM(chPos, 0);
        writePWM(chNeg, -value);
    }
}

void MotorController::setMotorPWM(int left, int right) {
    if (!m_initialized) return;
    if (MOTOR_LEFT_INVERT)  left = -left;
    if (MOTOR_RIGHT_INVERT) right = -right;

    driveOneMotor(LEDC_CH_AIN1, LEDC_CH_AIN2, left);
    driveOneMotor(LEDC_CH_BIN1, LEDC_CH_BIN2, right);
}

void MotorController::stopMotors() {
    writePWM(LEDC_CH_AIN1, 0);
    writePWM(LEDC_CH_AIN2, 0);
    writePWM(LEDC_CH_BIN1, 0);
    writePWM(LEDC_CH_BIN2, 0);
}

void MotorController::brakeMotors() {
    // Both inputs HIGH (unused).
    if (!m_initialized) return;
    writePWM(LEDC_CH_AIN1, MOTOR_PWM_MAX);
    writePWM(LEDC_CH_AIN2, MOTOR_PWM_MAX);
    writePWM(LEDC_CH_BIN1, MOTOR_PWM_MAX);
    writePWM(LEDC_CH_BIN2, MOTOR_PWM_MAX);
}

void MotorController::sleep() {
    stopMotors();
    if (PIN_MOTOR_SLEEP >= 0) digitalWrite(PIN_MOTOR_SLEEP, LOW);
}

void MotorController::wake() {
    if (!m_initialized) return;
    if (PIN_MOTOR_SLEEP >= 0) digitalWrite(PIN_MOTOR_SLEEP, HIGH);
    delayMicroseconds(1000);
}
