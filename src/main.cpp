#include <Arduino.h>
#include <Wire.h>
#include "Config.h"
#include "MotorController.h"
#include "EncoderManager.h"
#include "HeadingEstimator.h"
#include "ToFSensors.h"
#include "MotionController.h"
#include "MazeMap.h"
#include "FloodFill.h"
#include "Navigator.h"
#include "Calibration.h"

extern bool g_calibrationRequestsMazeRun;

enum class RobotState {
    STARTUP,
    WAIT_FOR_START,
    START_DELAY,
    NAV_TO_GOAL,
    NAV_TO_START,
    ERROR
};

namespace {
RobotState g_state = RobotState::STARTUP;
uint32_t g_lastTelemetryMs = 0;

// Button start waits this long (time to take the hand away); serial 'run' doesn't.
constexpr uint32_t START_BUTTON_DELAY_MS = 1500;

bool g_startRequestFromButton = false;
uint32_t g_startDelaySinceMs = 0;

// The map is kept between runs.
uint16_t g_runNumber = 0;

// After run 1 returns, run 2 starts by itself; later runs wait for the button.
bool g_learningRunReturned = false;

// The next start press must verify the start cell and re-home.
bool g_awaitingReturnToStart = false;

bool g_startupComplete = false;
bool g_recoverFromErrorRequested = false;

// The e-stop was already latched (operator) when ERROR began; recovery keeps it.
bool g_errorWasEstop = false;

// Refused start: blink the LED until this time.
constexpr uint32_t START_REFUSED_FLASH_MS = 900;
uint32_t g_startRefusedFlashUntilMs = 0;

// Re-sense attempts on inconclusive readings; a clear mismatch fails at once.
constexpr uint8_t START_CELL_SENSE_ATTEMPTS = 3;

// Live front/left/right walls match the mapped start cell (facing START_HEADING).
bool startCellMatchesMap() {
    const uint8_t dirs[3] = {
        (uint8_t)START_HEADING, turnedLeft(START_HEADING), turnedRight(START_HEADING)
    };

    for (uint8_t attempt = 0; attempt < START_CELL_SENSE_ATTEMPTS; attempt++) {
        ToF.resetWallClassifications();
        for (uint8_t i = 0; i < TOF_MEDIAN_FILTER_SAMPLES / 2 + 1 + TOF_CONFIRM_SAMPLES; i++) {
            ToF.update();
        }

        const WallStatus live[3] = {ToF.wallFront(), ToF.wallLeft(), ToF.wallRight()};
        bool inconclusive = false;

        for (uint8_t i = 0; i < 3; i++) {
            WallState mapped = Maze.getWall(START_X, START_Y, dirs[i]);
            if (mapped == WALL_UNKNOWN) return false;
            if (live[i] == WallStatus::WALL_UNKNOWN_INVALID) {
                inconclusive = true;
                continue;
            }
            WallStatus expected =
                (mapped == WALL_CLOSED) ? WallStatus::WALL_PRESENT : WallStatus::WALL_ABSENT;
            if (live[i] != expected) return false;
        }

        if (!inconclusive) return true;
    }
    return false;
}

// Start-cell check + re-home if needed, then the safety checks. On failure a
// re-home made here is undone.
bool startChecksPass() {
    ToF.update();

    bool reHomedHere = false;
    if (g_awaitingReturnToStart && Nav.isPoseDirty()) {
        if (startCellMatchesMap()) {
            Nav.reHome();
            reHomedHere = true;
        } else {
            Serial.println(F(
                "[ERROR] Start cell not recognized. Place the robot at "
                "its original start position, facing the same "
                "direction as at the start of run 1, and press again."
            ));
        }
    }

    bool ok = false;
    if (Motion.isEstopLatched()) {
        Serial.println(F("[ERROR] E-stop latched; type 'resume' while idle."));
    } else if (Nav.isPoseDirty()) {
        Serial.println(F(
            "[ERROR] Cannot start maze run: navigation pose not "
            "confirmed after a manual move. Return the robot to "
            "the start cell/heading and type 'rehome' first."
        ));
    } else if (!Encoders.isInitialized()) {
        Serial.println(F("[ERROR] Cannot run: encoders not initialized; verify 3.3V logic first."));
    } else if (!Motors.isInitialized() || !HeadingEst.isHealthy()) {
        Serial.println(F("[ERROR] Cannot run: motor or encoder heading unavailable."));
    } else if (!ToF.isHealthy(TofId::FRONT) ||
               !ToF.isHealthy(TofId::LEFT) ||
               !ToF.isHealthy(TofId::RIGHT) ||
               (NAV_SQUARE_TO_FRONT_WALL_ENABLED &&
                (!ToF.isHealthy(TofId::DIAG_LEFT) ||
                 !ToF.isHealthy(TofId::DIAG_RIGHT)))) {
        Serial.println(
            F("[ERROR] Cannot start maze run: ToF sensors not healthy.")
        );
    } else {
        ok = true;
    }

    if (!ok && reHomedHere) {
        Nav.markPoseDirty();
    }
    return ok;
}

void startRun() {
    g_runNumber++;

    if (g_runNumber == 1) {
        Serial.println(F("Starting maze exploration run (run 1)..."));
    } else {
        Serial.print(F("Starting run "));
        Serial.print(g_runNumber);
        Serial.println(F(" (uses learned map)..."));
    }

    g_awaitingReturnToStart = false;
    g_state = RobotState::NAV_TO_GOAL;
}

void enterError(const __FlashStringHelper* reason) {
    g_errorWasEstop = Motion.isEstopLatched();
    Motion.emergencyStop();
    Motors.sleep();
    g_state = RobotState::ERROR;

    Serial.print(F("[FATAL] Entering ERROR state: "));
    Serial.println(reason);
}

// Long press in ERROR: back to waiting with the map kept. The pose is dirty,
// so the next start press must find the robot in the start cell.
void recoverFromError() {
    if (!g_startupComplete) {
        Serial.println(F("[ERROR] Startup did not complete; press reset."));
        return;
    }

    Motors.stopMotors();
    Motors.wake();

    if (!g_errorWasEstop) {
        Motion.clearEstop();
    }

    Nav.markPoseDirty();
    g_awaitingReturnToStart = true;

    Serial.println(F(
        "Recovered from ERROR (long press); learned map kept. Carry the robot "
        "to its start position, facing the same direction as at the start of "
        "run 1, then press start."
    ));

    Calib.markSerialInputBoundary();

    g_state = RobotState::WAIT_FOR_START;
}

void doStartup() {
    Serial.println(F("=== Micromouse firmware starting ==="));

    if (!Motors.begin()) {
        enterError(F("Motor PWM initialization failed"));
        return;
    }
    bool encodersReady = Encoders.begin();
    if (!encodersReady) {
        Serial.println(F("[WARN] Encoder inputs disabled; autonomous movement is locked."));
    }

    Serial.println(F("Initializing I2C bus..."));
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(I2C_CLOCK_HZ);

    Serial.println(F("Initializing ToF sensors..."));
    bool tofOk = ToF.begin();

    if (!tofOk) {
        Serial.println(F(
            "[WARN] One or more VL53L0X sensors failed to init. "
            "Check wiring/addresses. FRONT, LEFT, and RIGHT are always "
            "required: 'run' will be refused until each is initialized "
            "and healthy. DIAG_LEFT and DIAG_RIGHT are additionally "
            "required only when NAV_SQUARE_TO_FRONT_WALL_ENABLED is true."
        ));
    }

    HeadingEst.begin();
    Serial.println(F("Heading source: wheel encoders (no IMU)."));

    if (!ODOMETRY_GEOMETRY_VERIFIED) {
        Serial.println(F(
            "[WARN] WHEEL_DIAMETER_MM and TRACK_WIDTH_MM are unmeasured "
            "placeholders: distances, turns and heading are unverified. "
            "Measure them, check with 'wheelcal'/'trackcal', then set "
            "ODOMETRY_GEOMETRY_VERIFIED in Config.h."
        ));
    }

    Motion.begin();
    Maze.begin();
    Nav.begin();
    Calib.begin();

    Serial.println(
        F("Startup complete. Type 'help' for calibration commands, "
          "or 'run' to start the maze solve.")
    );

    // Commands typed during startup are not treated as new commands.
    Calib.markSerialInputBoundary();

    g_startupComplete = true;
    g_state = RobotState::WAIT_FOR_START;
}

// Start button, debounced and non-blocking. In WAIT_FOR_START a fresh press
// (after a release) starts a run; in ERROR a long press recovers.
void pollStartButton() {
    static bool initialized = false;
    static bool lastRawState = HIGH;
    static bool debouncedState = HIGH;
    static bool armed = false;
    static uint32_t lastEdgeMs = 0;
    static RobotState pressEdgeState = RobotState::STARTUP;
    static RobotState prevPollState = RobotState::STARTUP;
    static bool longPressTiming = false;
    static uint32_t longPressSinceMs = 0;

    bool raw = digitalRead(PIN_BUTTON_START);

    // On entering WAIT_FOR_START, a button still held must be released first.
    if (g_state == RobotState::WAIT_FOR_START && prevPollState != RobotState::WAIT_FOR_START) {
        armed = (raw == HIGH);
    }
    prevPollState = g_state;

    if (!initialized) {
        initialized = true;
        lastRawState = raw;
        debouncedState = raw;
        lastEdgeMs = millis();
        armed = (raw == HIGH);
        return;
    }

    if (raw != lastRawState) {
        lastRawState = raw;
        lastEdgeMs = millis();
        // Remember the state when the press began.
        if (raw == LOW) {
            pressEdgeState = g_state;
        }
    }

    if (longPressTiming) {
        if (g_state != RobotState::ERROR) {
            longPressTiming = false;
        } else if (debouncedState == LOW &&
                   millis() - longPressSinceMs >= BUTTON_LONG_PRESS_MS) {
            longPressTiming = false;
            g_recoverFromErrorRequested = true;
        }
    }

    if (raw == debouncedState) {
        return;
    }

    if (millis() - lastEdgeMs < BUTTON_DEBOUNCE_MS) {
        return;
    }

    debouncedState = raw;

    if (debouncedState == HIGH) {
        armed = true;
        longPressTiming = false;
        return;
    }

    if (pressEdgeState == RobotState::ERROR && g_state == RobotState::ERROR) {
        longPressTiming = true;
        longPressSinceMs = lastEdgeMs;
    }

    if (armed &&
        pressEdgeState == RobotState::WAIT_FOR_START &&
        g_state == RobotState::WAIT_FOR_START) {
        g_calibrationRequestsMazeRun = true;
        g_startRequestFromButton = true;
    }
    armed = false;
}

void updateStatusLed() {
    switch (g_state) {
        case RobotState::STARTUP:
            digitalWrite(PIN_STATUS_LED, LOW);
            break;

        case RobotState::WAIT_FOR_START:
            // Solid; fast blink briefly after a refused start.
            if ((int32_t)(g_startRefusedFlashUntilMs - millis()) > 0) {
                bool ledOn = (millis() / LED_ERROR_BLINK_PERIOD_MS) % 2 == 0;
                digitalWrite(PIN_STATUS_LED, ledOn ? HIGH : LOW);
            } else {
                digitalWrite(PIN_STATUS_LED, HIGH);
            }
            break;

        case RobotState::START_DELAY:
        case RobotState::NAV_TO_GOAL:
        case RobotState::NAV_TO_START:
            digitalWrite(PIN_STATUS_LED, LOW);
            break;

        case RobotState::ERROR: {
            bool ledOn = (millis() / LED_ERROR_BLINK_PERIOD_MS) % 2 == 0;
            digitalWrite(PIN_STATUS_LED, ledOn ? HIGH : LOW);
            break;
        }
    }
}

void printPeriodicTelemetry() {
    uint32_t now = millis();

    if (now - g_lastTelemetryMs < TELEMETRY_PERIOD_MS) {
        return;
    }

    g_lastTelemetryMs = now;

    if (g_state == RobotState::NAV_TO_GOAL ||
        g_state == RobotState::NAV_TO_START) {

        Serial.print(F("pos=("));
        Serial.print(Nav.x());
        Serial.print(',');
        Serial.print(Nav.y());
        Serial.print(F(") heading="));
        Serial.println(Nav.heading());
    }
}

} // namespace

void setup() {
    pinMode(PIN_BUTTON_START, INPUT_PULLUP);

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    Serial.begin(SERIAL_BAUD);

    uint32_t waitStart = millis();

    while (!Serial && millis() - waitStart < 2000) {
    }

    doStartup();
}

void loop() {
    Calib.pollSerial(g_state == RobotState::WAIT_FOR_START);
    pollStartButton();

    if (Motion.isEstopLatched() &&
        (g_state == RobotState::NAV_TO_GOAL ||
         g_state == RobotState::NAV_TO_START)) {

        enterError(F("E-stop latched during maze run"));
    }

    switch (g_state) {

        case RobotState::STARTUP:
            doStartup();
            break;

        case RobotState::WAIT_FOR_START:
            if (g_calibrationRequestsMazeRun) {
                g_calibrationRequestsMazeRun = false;
                const bool fromButton = g_startRequestFromButton;
                g_startRequestFromButton = false;

                Motors.stopMotors();

                if (fromButton) {
                    // Checks run after the delay: the hand can block a sensor now.
                    Serial.println(F("Start pressed; checks and run begin in 1.5 seconds."));

                    Calib.invalidatePendingLine();

                    g_startDelaySinceMs = millis();
                    g_state = RobotState::START_DELAY;

                } else if (startChecksPass()) {
                    Calib.invalidatePendingLine();

                    startRun();

                } else {
                    g_startRefusedFlashUntilMs = millis() + START_REFUSED_FLASH_MS;
                }
            }
            break;

        case RobotState::START_DELAY:
            // Motors stopped; only the e-stop is honoured.
            Motors.stopMotors();

            if (Motion.isEstopLatched()) {
                Serial.println(F("[ERROR] E-stop latched; start cancelled. Type 'resume' while idle."));

                Calib.markSerialInputBoundary();

                g_startRefusedFlashUntilMs = millis() + START_REFUSED_FLASH_MS;
                g_state = RobotState::WAIT_FOR_START;

            } else if (millis() - g_startDelaySinceMs >= START_BUTTON_DELAY_MS) {
                if (startChecksPass()) {
                    startRun();
                } else {
                    Calib.markSerialInputBoundary();
                    g_startRefusedFlashUntilMs = millis() + START_REFUSED_FLASH_MS;
                    g_state = RobotState::WAIT_FOR_START;
                }
            }
            break;

        case RobotState::NAV_TO_GOAL: {
            NavOutcome outcome = Nav.stepTowardGoal();

            if (outcome == NavOutcome::REACHED_GOAL) {
                Serial.print(F("Run "));
                Serial.print(g_runNumber);
                Serial.println(F(" reached the goal cell. Returning to start..."));

                g_state = RobotState::NAV_TO_START;

            } else if (outcome == NavOutcome::FAULTED) {
                enterError(F("Motion fault while navigating to goal"));
            }

            break;
        }

        case RobotState::NAV_TO_START: {
            NavOutcome outcome = Nav.stepTowardStart();

            if (outcome == NavOutcome::REACHED_START) {
                Serial.println(
                    F("Back at start. Turning to the run-1 start heading...")
                );

                if (!Nav.faceStartHeading()) {
                    enterError(F("Turn to the run-1 start heading failed"));

                } else if (g_learningRunReturned) {
                    // Run 2+: wait for the button; the press verifies the start cell.
                    Motors.stopMotors();
                    Nav.markPoseDirty();
                    g_awaitingReturnToStart = true;

                    Serial.print(F("Run "));
                    Serial.print(g_runNumber);
                    Serial.println(F(" done; back at start. Press start for the next run."));

                    Calib.markSerialInputBoundary();

                    g_state = RobotState::WAIT_FOR_START;

                } else if (startCellMatchesMap()) {
                    // Run 1 back at a recognised start: run 2 starts by itself.
                    g_learningRunReturned = true;
                    startRun();

                } else {
                    // Start not recognised: wait for the robot to be placed and the button.
                    Motors.stopMotors();
                    g_learningRunReturned = true;
                    Nav.markPoseDirty();
                    g_awaitingReturnToStart = true;

                    Serial.println(F(
                        "[ERROR] Start cell not recognized after the return; "
                        "next run not started. Place the robot at its original "
                        "start position, facing the same direction as at the "
                        "start of run 1, and press start."
                    ));

                    Calib.markSerialInputBoundary();

                    g_startRefusedFlashUntilMs = millis() + START_REFUSED_FLASH_MS;
                    g_state = RobotState::WAIT_FOR_START;
                }

            } else if (outcome == NavOutcome::FAULTED) {
                enterError(F("Motion fault while returning to start"));
            }

            break;
        }

        case RobotState::ERROR:
            // Stays here until reset or a long button press.
            if (g_recoverFromErrorRequested) {
                g_recoverFromErrorRequested = false;
                recoverFromError();
            }
            break;
    }

    printPeriodicTelemetry();
    updateStatusLed();
}
