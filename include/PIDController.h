#pragma once

#include <Arduino.h>
#include "Config.h"

// PID with integral and output limits and a low-pass filtered D term.

class PIDController {
public:
    PIDController()
        : PIDController(
            0.0f,
            0.0f,
            0.0f,
            1.0e6f,
            -1.0e6f,
            1.0e6f
        ) {}

    PIDController(
        float kp,
        float ki,
        float kd,
        float integralLimit,
        float outputMin,
        float outputMax
    )
        : m_kp(kp),
          m_ki(ki),
          m_kd(kd),
          m_integralLimit(integralLimit),
          m_outMin(outputMin),
          m_outMax(outputMax) {}

    void reset() {
        m_integral = 0.0f;
        m_lastError = 0.0f;
        m_derivativeFiltered = 0.0f;
        m_hasLast = false;
    }

    void setGains(float kp, float ki, float kd) {
        m_kp = kp;
        m_ki = ki;
        m_kd = kd;
    }

    float update(float setpoint, float measurement, float dtS) {
        if (dtS <= 0.0f) {
            dtS = 0.001f;
        }

        float error = setpoint - measurement;

        m_integral += error * dtS;
        m_integral = constrain(
            m_integral,
            -m_integralLimit,
            m_integralLimit
        );

        // No derivative on the first update (avoids a spike).
        float rawDerivative = 0.0f;

        if (m_hasLast) {
            rawDerivative = (error - m_lastError) / dtS;
        }

        m_lastError = error;
        m_hasLast = true;

        const float alpha = dtS / (PID_DERIVATIVE_FILTER_TAU_S + dtS);

        m_derivativeFiltered =
            (1.0f - alpha) * m_derivativeFiltered + alpha * rawDerivative;

        float output =
            m_kp * error +
            m_ki * m_integral +
            m_kd * m_derivativeFiltered;

        output = constrain(output, m_outMin, m_outMax);

        return output;
    }

private:
    float m_kp;
    float m_ki;
    float m_kd;

    float m_integralLimit;
    float m_outMin;
    float m_outMax;

    float m_integral = 0.0f;
    float m_lastError = 0.0f;
    float m_derivativeFiltered = 0.0f;
    bool m_hasLast = false;
};
