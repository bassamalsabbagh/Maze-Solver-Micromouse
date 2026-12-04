#pragma once

#include <Arduino.h>

// No IMU is fitted: heading comes from the wheel encoders.
//   heading = offset + (left mm - right mm) / TRACK_WIDTH_MM, in degrees,
//   clockwise positive (N=0, E=90), wrapped to [0, 360).

class HeadingEstimator {
public:
    void begin();

    float getAngularVelocityDegS() const;

    // [0, 360)
    float getHeadingDeg() const;

    void zeroHeading();
    void setHeadingDeg(float deg);

    // Shortest signed error to the target, in (-180, 180].
    float headingErrorDeg(float targetDeg) const;

    bool isHealthy() const;

private:
    double countHeadingDeg() const;

    bool m_initialized = false;

    double m_offsetDeg = 0.0;
};

extern HeadingEstimator HeadingEst;
