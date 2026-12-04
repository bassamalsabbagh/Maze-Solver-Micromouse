#include "MotionController.h"
#include "Config.h"
#include "MotorController.h"
#include "EncoderManager.h"
#include "HeadingEstimator.h"
#include "ToFSensors.h"

MotionController Motion;

MotionController::MotionController()
    : m_wheelPidL(PID_WHEEL_L_KP, PID_WHEEL_L_KI, PID_WHEEL_L_KD,
                  PID_WHEEL_INTEGRAL_LIMIT, -MOTOR_PWM_MAX, MOTOR_PWM_MAX),
      m_wheelPidR(PID_WHEEL_R_KP, PID_WHEEL_R_KI, PID_WHEEL_R_KD,
                  PID_WHEEL_INTEGRAL_LIMIT, -MOTOR_PWM_MAX, MOTOR_PWM_MAX),
      m_headingPid(PID_HEADING_KP, PID_HEADING_KI, PID_HEADING_KD,
                   PID_HEADING_INTEGRAL_LIMIT, -CRUISE_SPEED_MM_S, CRUISE_SPEED_MM_S),
      m_turnPid(PID_TURN_KP, PID_TURN_KI, PID_TURN_KD,
                PID_TURN_INTEGRAL_LIMIT, -MOTOR_PWM_MAX, MOTOR_PWM_MAX) {}

namespace {
constexpr uint32_t MOVE_TIMEOUT_MS = 4000;

// Stopping more than half a cell past the target means the tracked cell is wrong.
constexpr float MOVE_OVERSHOOT_FAULT_MM = MAZE_CELL_SIZE_MM / 2.0f;
constexpr uint32_t TURN_TIMEOUT_MS = 2500;
bool s_estopLatched = false;

constexpr float MC_RAD_PER_DEG = (float)(PI / 180.0);
}

void MotionController::begin() {
}

bool MotionController::checkEstopRequested() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == ESTOP_TRIGGER_CHAR || c == 'X') {
            s_estopLatched = true;
        }
    }
    return s_estopLatched;
}

bool MotionController::isEstopLatched() const { return s_estopLatched; }
void MotionController::clearEstop() { s_estopLatched = false; }

// Trapezoidal profile: time-based acceleration, distance-based braking.
static float trapezoidSpeed(float distanceRemainingMM, float elapsedTimeS) {
    float vAccelLimited = MOTION_MAX_ACCEL_MM_S2 * max(elapsedTimeS, 0.0f);
    float vDecelLimited = sqrtf(2.0f * MOTION_MAX_DECEL_MM_S2 * max(distanceRemainingMM, 0.0f));

    float target = min(CRUISE_SPEED_MM_S, min(vAccelLimited, vDecelLimited));
    return max(target, 0.0f);
}

MotionResult MotionController::moveForwardOneCell() {
    return moveForwardOneCell(HeadingEst.getHeadingDeg());
}

MotionResult MotionController::moveForwardOneCell(float headingTargetDeg) {
    return moveForwardOneCell(headingTargetDeg, MAZE_CELL_SIZE_MM);
}

MotionResult MotionController::moveForwardOneCell(float headingTargetDeg, float distanceMM) {
    m_moveEastMM = 0.0f;
    m_moveNorthMM = 0.0f;

    if (s_estopLatched) return MotionResult::ESTOP;
    if (!Encoders.isInitialized() || !Motors.isInitialized() || !HeadingEst.isHealthy()) {
        Motors.stopMotors();
        return MotionResult::FAULT;
    }

    Encoders.resetEncoders();
    m_wheelPidL.setGains(PID_WHEEL_L_KP, PID_WHEEL_L_KI, PID_WHEEL_L_KD);
    m_wheelPidR.setGains(PID_WHEEL_R_KP, PID_WHEEL_R_KI, PID_WHEEL_R_KD);
    m_headingPid.setGains(PID_HEADING_KP, PID_HEADING_KI, PID_HEADING_KD);
    m_wheelPidL.reset();
    m_wheelPidR.reset();
    m_headingPid.reset();

    float targetDistanceMM = distanceMM;

    const bool frontStopActive = MOVE_FRONT_WALL_STOP_ENABLED && ToF.isHealthy(TofId::FRONT);
    bool haveWallCandidate = false;
    float wallCandidateMM = 0.0f;
    bool wallTargetSet = false;

    uint32_t startMs = millis();
    uint32_t lastTickMs = startMs;
    uint32_t settledSinceMs = 0;
    bool settling = false;
    float leftProgressMM = 0.0f, rightProgressMM = 0.0f;
    uint32_t leftProgressMs = startMs, rightProgressMs = startMs;

    bool leftRunawaySuspected = false, rightRunawaySuspected = false;
    uint32_t leftRunawaySinceMs = 0, rightRunawaySinceMs = 0;

    float prevDistMM = 0.0f;
    float prevHeadingDeg = HeadingEst.getHeadingDeg();

    while (true) {
        if (checkEstopRequested()) {
            Motors.stopMotors();
            return MotionResult::ESTOP;
        }

        uint32_t now = millis();
        if (now - lastTickMs < CONTROL_LOOP_PERIOD_MS) {
            yield();
            continue;
        }

        float dtS = (now - lastTickMs) / 1000.0f;
        lastTickMs = now;

        Encoders.update();

        if (!HeadingEst.isHealthy()) {
            Motors.stopMotors();
            return MotionResult::FAULT;
        }

        // Dead reckoning of this move (east/north).
        {
            const float distMM = Encoders.getDistanceMM();
            const float headingDeg = HeadingEst.getHeadingDeg();
            float turnDeg = headingDeg - prevHeadingDeg;
            if (turnDeg > 180.0f) turnDeg -= 360.0f;
            else if (turnDeg < -180.0f) turnDeg += 360.0f;
            const float midRad = (prevHeadingDeg + 0.5f * turnDeg) * MC_RAD_PER_DEG;
            const float stepMM = distMM - prevDistMM;
            m_moveEastMM += stepMM * sinf(midRad);
            m_moveNorthMM += stepMM * cosf(midRad);
            prevDistMM = distMM;
            prevHeadingDeg = headingDeg;
        }

        if (now - startMs > MOVE_TIMEOUT_MS) {
            Motors.stopMotors();
            return MotionResult::TIMEOUT;
        }

        // Front-wall stop: end where FRONT reads MOVE_FRONT_WALL_STOP_MM.
        // Needs two agreeing readings (uses their mean); locked near the end.
        if (frontStopActive) {
            uint16_t frontMM = 0;
            if (ToF.pollFrontMM(frontMM)) {
                const float wallTargetMM =
                    Encoders.getDistanceMM() + ((float)frontMM - MOVE_FRONT_WALL_STOP_MM);
                const bool locked = wallTargetSet &&
                    targetDistanceMM - Encoders.getDistanceMM() <= MOVE_FRONT_WALL_FREEZE_MM;

                if (locked) {
                } else if (wallTargetMM < distanceMM - MOVE_FRONT_WALL_MAX_SHORTEN_MM ||
                           wallTargetMM > distanceMM + MOVE_FRONT_WALL_MAX_EXTEND_MM) {
                    haveWallCandidate = false;
                } else {
                    if (haveWallCandidate &&
                        fabsf(wallTargetMM - wallCandidateMM) <= MOVE_FRONT_WALL_AGREE_MM) {
                        targetDistanceMM = 0.5f * (wallTargetMM + wallCandidateMM);
                        wallTargetSet = true;
                    }
                    haveWallCandidate = true;
                    wallCandidateMM = wallTargetMM;
                }
            }
        }

        float traveled = Encoders.getDistanceMM();
        float remaining = targetDistanceMM - traveled;

        // Done once at the target and both wheels stay slow for the settle time.
        if (remaining <= MOVE_SETTLE_TOLERANCE_MM &&
            fabsf(Encoders.getLeftSpeed()) <= MOVE_SETTLE_MAX_SPEED_MM_S &&
            fabsf(Encoders.getRightSpeed()) <= MOVE_SETTLE_MAX_SPEED_MM_S) {
            if (!settling) { settling = true; settledSinceMs = now; }
            if (now - settledSinceMs >= MOVE_SETTLE_TIME_MS) {
                Motors.stopMotors();
                if (remaining < -MOVE_OVERSHOOT_FAULT_MM) {
                    return MotionResult::FAULT;
                }
                return MotionResult::SUCCESS;
            }
        } else {
            settling = false;
        }

        float elapsedS = (now - startMs) / 1000.0f;
        float cruiseSpeed = trapezoidSpeed(max(remaining, 0.0f), elapsedS);

        float headingErr = HeadingEst.headingErrorDeg(headingTargetDeg);
        float diff = m_headingPid.update(0.0f, headingErr, dtS);

        float targetLeftSpeed = cruiseSpeed - diff / 2.0f;
        float targetRightSpeed = cruiseSpeed + diff / 2.0f;

        float leftMeasured = Encoders.getLeftSpeed();
        float rightMeasured = Encoders.getRightSpeed();

        float leftPWM = m_wheelPidL.update(targetLeftSpeed, leftMeasured, dtS);
        float rightPWM = m_wheelPidR.update(targetRightSpeed, rightMeasured, dtS);

        int leftCmd = (int)constrain(leftPWM, (float)-MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX);
        int rightCmd = (int)constrain(rightPWM, (float)-MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX);

        // Minimum PWM while driving; released near the target so it can settle.
        if (remaining > 2.0f * MOVE_SETTLE_TOLERANCE_MM) {
            if (targetLeftSpeed > 0.0f && leftCmd > 0 && leftCmd < MOTOR_PWM_MIN_MOVING)
                leftCmd = MOTOR_PWM_MIN_MOVING;
            if (targetRightSpeed > 0.0f && rightCmd > 0 && rightCmd < MOTOR_PWM_MIN_MOVING)
                rightCmd = MOTOR_PWM_MIN_MOVING;
        }

        // Stall: a driven wheel that makes no progress.
        float leftDistance = Encoders.getLeftDistanceMM();
        float rightDistance = Encoders.getRightDistanceMM();
        if (fabsf(leftDistance - leftProgressMM) >= ENCODER_STALL_MIN_PROGRESS_MM) {
            leftProgressMM = leftDistance;
            leftProgressMs = now;
        }
        if (fabsf(rightDistance - rightProgressMM) >= ENCODER_STALL_MIN_PROGRESS_MM) {
            rightProgressMM = rightDistance;
            rightProgressMs = now;
        }

        bool leftDriven = targetLeftSpeed >= ENCODER_STALL_MIN_TARGET_MM_S &&
                          abs(leftCmd) >= MOTOR_PWM_MIN_MOVING;
        bool rightDriven = targetRightSpeed >= ENCODER_STALL_MIN_TARGET_MM_S &&
                           abs(rightCmd) >= MOTOR_PWM_MIN_MOVING;
        if (!leftDriven) leftProgressMs = now;
        if (!rightDriven) rightProgressMs = now;

        if ((leftDriven && now - leftProgressMs >= ENCODER_STALL_TIMEOUT_MS) ||
            (rightDriven && now - rightProgressMs >= ENCODER_STALL_TIMEOUT_MS)) {
            Motors.stopMotors();
            return MotionResult::FAULT;
        }

        // Runaway: PWM pinned at the limit while the wheel turns the other
        // way for a sustained time (wrong encoder sign or wiring).
        bool leftMismatch =
            (leftCmd >= MOTOR_PWM_MAX && leftMeasured < -MOVE_SETTLE_MAX_SPEED_MM_S) ||
            (leftCmd <= -MOTOR_PWM_MAX && leftMeasured > MOVE_SETTLE_MAX_SPEED_MM_S);
        bool rightMismatch =
            (rightCmd >= MOTOR_PWM_MAX && rightMeasured < -MOVE_SETTLE_MAX_SPEED_MM_S) ||
            (rightCmd <= -MOTOR_PWM_MAX && rightMeasured > MOVE_SETTLE_MAX_SPEED_MM_S);

        if (leftMismatch) {
            if (!leftRunawaySuspected) { leftRunawaySuspected = true; leftRunawaySinceMs = now; }
        } else {
            leftRunawaySuspected = false;
        }
        if (rightMismatch) {
            if (!rightRunawaySuspected) { rightRunawaySuspected = true; rightRunawaySinceMs = now; }
        } else {
            rightRunawaySuspected = false;
        }

        if ((leftRunawaySuspected && now - leftRunawaySinceMs >= ENCODER_STALL_TIMEOUT_MS) ||
            (rightRunawaySuspected && now - rightRunawaySinceMs >= ENCODER_STALL_TIMEOUT_MS)) {
            Motors.stopMotors();
            Serial.println(F(
                "[MotionController] Wheel PID output pinned at the PWM limit "
                "while measured speed moved the opposite way. Check encoder "
                "polarity/wiring/ENCODER_*_INVERT before retrying."));
            return MotionResult::FAULT;
        }

        Motors.setMotorPWM(leftCmd, rightCmd);
    }
}

MotionResult MotionController::turnToHeading(float targetHeadingDeg) {
    if (s_estopLatched) return MotionResult::ESTOP;
    if (!Encoders.isInitialized() || !Motors.isInitialized() || !HeadingEst.isHealthy()) {
        Motors.stopMotors();
        return MotionResult::FAULT;
    }

    m_turnPid.setGains(PID_TURN_KP, PID_TURN_KI, PID_TURN_KD);
    m_turnPid.reset();

    uint32_t startMs = millis();
    uint32_t lastTickMs = startMs;
    uint32_t settledSinceMs = 0;
    bool settling = false;

    while (true) {
        if (checkEstopRequested()) {
            Motors.stopMotors();
            return MotionResult::ESTOP;
        }

        uint32_t now = millis();
        if (now - lastTickMs < CONTROL_LOOP_PERIOD_MS) {
            yield();
            continue;
        }

        float dtS = (now - lastTickMs) / 1000.0f;
        lastTickMs = now;

        Encoders.update();

        if (!HeadingEst.isHealthy()) {
            Motors.stopMotors();
            return MotionResult::FAULT;
        }

        if (now - startMs > TURN_TIMEOUT_MS) {
            Motors.stopMotors();
            return MotionResult::TIMEOUT;
        }

        float err = HeadingEst.headingErrorDeg(targetHeadingDeg);

        if (fabsf(err) <= TURN_SETTLE_TOLERANCE_DEG) {
            if (!settling) { settling = true; settledSinceMs = now; }
            if (now - settledSinceMs >= TURN_SETTLE_TIME_MS) {
                Motors.stopMotors();
                return MotionResult::SUCCESS;
            }
        } else {
            settling = false;
        }

        float cmd = m_turnPid.update(0.0f, -err, dtS);
        int pwm = (int)constrain(cmd, (float)-MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX);

        // Minimum PWM outside the tolerance, or a small error would never move it.
        if (fabsf(err) > TURN_SETTLE_TOLERANCE_DEG) {
            if (pwm > 0 && pwm < MOTOR_PWM_MIN_MOVING) pwm = MOTOR_PWM_MIN_MOVING;
            else if (pwm < 0 && pwm > -MOTOR_PWM_MIN_MOVING) pwm = -MOTOR_PWM_MIN_MOVING;
        }

        Motors.setMotorPWM(pwm, -pwm);
    }
}

MotionResult MotionController::turnLeft90() {
    return turnToHeading(HeadingEst.getHeadingDeg() - 90.0f);
}

MotionResult MotionController::turnRight90() {
    return turnToHeading(HeadingEst.getHeadingDeg() + 90.0f);
}

MotionResult MotionController::turn180() {
    MotionResult r = turnRight90();
    if (r != MotionResult::SUCCESS) return r;
    return turnRight90();
}

// ---- Wall alignment (short correction pulses, 300 ms limit) ----

MotionResult MotionController::alignFront() {
    if (s_estopLatched) return MotionResult::ESTOP;
    if (!ToF.isHealthy(TofId::FRONT)) return MotionResult::FAULT;
    if (ToF.wallFront() != WallStatus::WALL_PRESENT) return MotionResult::SUCCESS;

    bool converged = false;
    uint32_t start = millis();
    while (millis() - start < 300) {
        if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
        Motors.stopMotors();
        ToF.update();

        if (millis() - start >= 300) { Motors.stopMotors(); return MotionResult::TIMEOUT; }

        if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
        if (!ToF.isHealthy(TofId::FRONT)) { Motors.stopMotors(); return MotionResult::FAULT; }

        if (ToF.lastReadInvalid(TofId::FRONT) ||
            ToF.frontDistanceMM() >= TOF_MAX_VALID_MM) {
            continue;
        }

        int16_t err = (int16_t)ToF.frontDistanceMM() - (int16_t)TOF_WALL_PRESENT_MM;
        if (abs(err) < 3) { converged = true; break; }
        int pwm = constrain(err * 3, -150, 150);

        if (millis() - start >= 300) { Motors.stopMotors(); return MotionResult::TIMEOUT; }
        Motors.setMotorPWM(pwm, pwm);

        uint32_t pulseStart = millis();
        while (millis() - pulseStart < ALIGN_DIAG_PULSE_MS) {
            if (checkEstopRequested()) {
                Motors.stopMotors();
                return MotionResult::ESTOP;
            }
            yield();
        }
    }
    Motors.stopMotors();
    return converged ? MotionResult::SUCCESS : MotionResult::TIMEOUT;
}

MotionResult MotionController::alignLeft() {
    if (s_estopLatched) return MotionResult::ESTOP;
    if (!ToF.isHealthy(TofId::LEFT)) return MotionResult::FAULT;
    if (ToF.wallLeft() != WallStatus::WALL_PRESENT) return MotionResult::SUCCESS;
    bool converged = false;
    uint32_t start = millis();
    while (millis() - start < 300) {
        if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
        Motors.stopMotors();
        ToF.update();

        if (millis() - start >= 300) { Motors.stopMotors(); return MotionResult::TIMEOUT; }

        if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
        if (!ToF.isHealthy(TofId::LEFT)) { Motors.stopMotors(); return MotionResult::FAULT; }

        if (ToF.lastReadInvalid(TofId::LEFT) ||
            ToF.leftDistanceMM() >= TOF_MAX_VALID_MM) {
            continue;
        }

        int16_t err = (int16_t)ToF.leftDistanceMM() - (int16_t)TOF_WALL_PRESENT_MM;
        if (abs(err) < 3) { converged = true; break; }
        int pwm = constrain(-err * 2, -120, 120);

        if (millis() - start >= 300) { Motors.stopMotors(); return MotionResult::TIMEOUT; }
        Motors.setMotorPWM(-pwm, pwm);

        uint32_t pulseStart = millis();
        while (millis() - pulseStart < ALIGN_DIAG_PULSE_MS) {
            if (checkEstopRequested()) {
                Motors.stopMotors();
                return MotionResult::ESTOP;
            }
            yield();
        }
    }
    Motors.stopMotors();
    return converged ? MotionResult::SUCCESS : MotionResult::TIMEOUT;
}

MotionResult MotionController::alignRight() {
    if (s_estopLatched) return MotionResult::ESTOP;
    if (!ToF.isHealthy(TofId::RIGHT)) return MotionResult::FAULT;
    if (ToF.wallRight() != WallStatus::WALL_PRESENT) return MotionResult::SUCCESS;
    bool converged = false;
    uint32_t start = millis();
    while (millis() - start < 300) {
        if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
        Motors.stopMotors();
        ToF.update();

        if (millis() - start >= 300) { Motors.stopMotors(); return MotionResult::TIMEOUT; }

        if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
        if (!ToF.isHealthy(TofId::RIGHT)) { Motors.stopMotors(); return MotionResult::FAULT; }

        if (ToF.lastReadInvalid(TofId::RIGHT) ||
            ToF.rightDistanceMM() >= TOF_MAX_VALID_MM) {
            continue;
        }

        int16_t err = (int16_t)ToF.rightDistanceMM() - (int16_t)TOF_WALL_PRESENT_MM;
        if (abs(err) < 3) { converged = true; break; }
        int pwm = constrain(err * 2, -120, 120);

        if (millis() - start >= 300) { Motors.stopMotors(); return MotionResult::TIMEOUT; }
        Motors.setMotorPWM(pwm, -pwm);

        uint32_t pulseStart = millis();
        while (millis() - pulseStart < ALIGN_DIAG_PULSE_MS) {
            if (checkEstopRequested()) {
                Motors.stopMotors();
                return MotionResult::ESTOP;
            }
            yield();
        }
    }
    Motors.stopMotors();
    return converged ? MotionResult::SUCCESS : MotionResult::TIMEOUT;
}

// ---- Front-wall squaring: rotate in pulses until both diagonals read the same ----

MotionResult MotionController::squareToFrontWall(bool* squared) {
    if (squared) *squared = false;
    if (s_estopLatched) return MotionResult::ESTOP;
    if (!ToF.isHealthy(TofId::FRONT) || !ToF.isHealthy(TofId::DIAG_LEFT) ||
        !ToF.isHealthy(TofId::DIAG_RIGHT)) return MotionResult::FAULT;

    if (ToF.wallFront() != WallStatus::WALL_PRESENT) return MotionResult::SUCCESS;

    // Enough reads to refill the whole median history after each pulse.
    constexpr uint8_t SETTLE_READS = TOF_MEDIAN_FILTER_SAMPLES;

    uint32_t start = millis();
    int prevAbsErr = -1;
    bool converged = false;

    while (millis() - start < ALIGN_DIAG_MAX_TIME_MS) {
        if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
        Motors.stopMotors();

        bool diagRoundInvalid = false;
        for (uint8_t i = 0; i < SETTLE_READS; i++) {
            ToF.update();

            if (millis() - start >= ALIGN_DIAG_MAX_TIME_MS) {
                Motors.stopMotors();
                return MotionResult::TIMEOUT;
            }

            if (ToF.lastReadInvalid(TofId::DIAG_LEFT) || ToF.lastReadInvalid(TofId::DIAG_RIGHT) ||
                ToF.lastRawSampleMM(TofId::DIAG_LEFT) > ALIGN_DIAG_VALID_MAX_MM ||
                ToF.lastRawSampleMM(TofId::DIAG_RIGHT) > ALIGN_DIAG_VALID_MAX_MM) {
                diagRoundInvalid = true;
            }
        }

        if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }

        if (!ToF.isHealthy(TofId::FRONT) || !ToF.isHealthy(TofId::DIAG_LEFT) ||
            !ToF.isHealthy(TofId::DIAG_RIGHT)) {
            Motors.stopMotors();
            return MotionResult::FAULT;
        }

        if (ToF.wallFront() != WallStatus::WALL_PRESENT) { converged = true; break; }

        // A bad round: don't move, wait for clean readings.
        if (diagRoundInvalid) {
            uint32_t pulseStart = millis();
            while (millis() - pulseStart < ALIGN_DIAG_PULSE_MS) {
                if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
                yield();
            }
            continue;
        }

        int dl = ToF.diagLeftDistanceMM();
        int dr = ToF.diagRightDistanceMM();

        // Positive: right beam farther, turn counter-clockwise.
        int yawErr = dr - dl;
        int absErr = abs(yawErr);

        if (dl > ALIGN_DIAG_VALID_MAX_MM || dr > ALIGN_DIAG_VALID_MAX_MM ||
            absErr > ALIGN_DIAG_MAX_DIFF_MM) {
            Serial.println(F("[Align] Diagonal readings not consistent with a front wall; skipping squaring."));
            converged = true;
            break;
        }

        if (absErr <= ALIGN_DIAG_TOLERANCE_MM) {
            converged = true;
            if (squared) *squared = true;
            break;
        }

        if (prevAbsErr >= 0 && absErr > prevAbsErr + ALIGN_DIAG_TOLERANCE_MM) {
            Motors.stopMotors();
            Serial.println(F("[Align] Squaring error is growing; check diagonal ToF sign/geometry."));
            return MotionResult::FAULT;
        }

        prevAbsErr = absErr;

        if (millis() - start >= ALIGN_DIAG_MAX_TIME_MS) {
            Motors.stopMotors();
            return MotionResult::TIMEOUT;
        }

        int pwm = (yawErr > 0) ? ALIGN_DIAG_PWM : -ALIGN_DIAG_PWM;
        Motors.setMotorPWM(-pwm, pwm);

        uint32_t pulseStart = millis();
        while (millis() - pulseStart < ALIGN_DIAG_PULSE_MS) {
            if (checkEstopRequested()) { Motors.stopMotors(); return MotionResult::ESTOP; }
            yield();
        }
    }

    Motors.stopMotors();
    return converged ? MotionResult::SUCCESS : MotionResult::TIMEOUT;
}

void MotionController::emergencyStop() {
    Motors.stopMotors();
    s_estopLatched = true;
}
