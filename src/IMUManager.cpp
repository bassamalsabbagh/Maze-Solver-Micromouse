#include "IMUManager.h"
#include "Config.h"
#include "EncoderManager.h"
#include <math.h>

IMUManager IMU;

namespace {
constexpr double DEG_PER_RAD = 180.0 / PI;

double wrap360(double deg) {
    double w = fmod(deg, 360.0);

    if (w < 0.0) {
        w += 360.0;
    }

    if (w >= 360.0) {
        w -= 360.0;
    }

    return w;
}
}

double IMUManager::countHeadingDeg() const {
    double leftMM = 0.0;
    double rightMM = 0.0;

    Encoders.getTravelMM(leftMM, rightMM);

    return (leftMM - rightMM) / (double)TRACK_WIDTH_MM * DEG_PER_RAD;
}

void IMUManager::begin() {
    m_initialized = true;
    zeroHeading();
}

bool IMUManager::isHealthy() const {
    return m_initialized && Encoders.isInitialized();
}

float IMUManager::getAngularVelocityDegS() const {
    double rateRadS =
        ((double)Encoders.getLeftSpeed() - (double)Encoders.getRightSpeed()) /
        (double)TRACK_WIDTH_MM;

    return (float)(rateRadS * DEG_PER_RAD);
}

float IMUManager::getHeadingDeg() const {
    float heading = (float)wrap360(m_offsetDeg + countHeadingDeg());

    // Just below 360 can round up to 360.0f.
    if (heading >= 360.0f) {
        heading = 0.0f;
    }

    return heading;
}

void IMUManager::zeroHeading() {
    setHeadingDeg(0.0f);
}

void IMUManager::setHeadingDeg(float deg) {
    m_offsetDeg = wrap360((double)deg - countHeadingDeg());
}

float IMUManager::headingErrorDeg(float targetDeg) const {
    float err =
        fmodf(targetDeg - getHeadingDeg(), 360.0f);

    if (err > 180.0f) {
        err -= 360.0f;
    }

    if (err <= -180.0f) {
        err += 360.0f;
    }

    return err;
}
