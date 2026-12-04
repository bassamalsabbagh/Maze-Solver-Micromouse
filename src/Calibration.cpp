#include "Calibration.h"
#include "Config.h"
#include "MotorController.h"
#include "EncoderManager.h"
#include "HeadingEstimator.h"
#include "ToFSensors.h"
#include "MotionController.h"
#include "MazeMap.h"
#include "Navigator.h"
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

Calibration Calib;

// Set by 'run' or the button; main.cpp starts the run.
bool g_calibrationRequestsMazeRun = false;
static constexpr uint32_t RAW_MOTOR_MAX_MS = 1000;

void Calibration::begin() {
    Serial.println(F("Micromouse calibration console ready. Type 'help'."));
}

void Calibration::printHelp() {
    Serial.println(F(
        "Commands:\n"
        "  tof            - read all 5 ToF sensors once\n"
        "  motor <l> <r>  - raw PWM both motors, 1 second maximum\n"
        "  motor left     - spin left motor only (dir test)\n"
        "  motor right    - spin right motor only (dir test)\n"
        "  stop           - stop motors\n"
        "  encoder        - print encoder counts/RPM\n"
        "  odom           - print encoder heading, rate and geometry\n"
        "  odomzero       - record encoder counts before a hand move\n"
        "                   (pose becomes dirty: 'rehome' before 'run')\n"
        "  trackcal <deg> - after rotating <deg> in place since odomzero:\n"
        "                   implied TRACK_WIDTH_MM\n"
        "  wheelcal <mm>  - after pushing <mm> straight since odomzero:\n"
        "                   suggested WHEEL_DIAMETER_MM and L/R scales\n"
        "  turntest <deg> [n] - n (1-8) closed-loop turns of 90, -90 or 180;\n"
        "                   then measure the real rotation and 'trackcal'\n"
        "  forward        - one closed-loop cell move\n"
        "  turnleft       - turn left 90\n"
        "  turnright      - turn right 90\n"
        "  turn180        - turn 180\n"
        "  align          - align front/left/right vs walls\n"
        "  maze           - dump discovered wall map as ASCII\n"
        "  run            - start/continue full maze solve\n"
        "  x              - immediate e-stop key (works during motion)\n"
        "  estop / stop   - stop and latch when command parser is idle\n"
        "  resume         - clear e-stop only in WAIT_FOR_START\n"
        "  rehome         - re-sync pose to (START_X,START_Y,START_HEADING)\n"
        "                   after a manual move; keeps the learned map.\n"
        "                   Required before 'run' will be accepted again.\n"
        "  help           - this message\n"
        "Commands are case-insensitive."
    ));
}

static const char* motionResultName(MotionResult r) {
    switch (r) {
        case MotionResult::SUCCESS: return "SUCCESS";
        case MotionResult::TIMEOUT: return "TIMEOUT";
        case MotionResult::ESTOP:   return "ESTOP";
        case MotionResult::FAULT:   return "FAULT";
    }

    return "UNKNOWN";
}

// # = wall, * = visited, y increases upward.
void Calibration::printMaze() {
    for (int y = MAZE_HEIGHT - 1; y >= 0; y--) {

        for (int x = 0; x < MAZE_WIDTH; x++) {
            Serial.print('+');
            Serial.print(
                Maze.getWall(x, y, NORTH) == WALL_CLOSED ? "---" : "   "
            );
        }
        Serial.println('+');

        for (int x = 0; x < MAZE_WIDTH; x++) {
            Serial.print(
                Maze.getWall(x, y, WEST) == WALL_CLOSED ? '|' : ' '
            );

            Serial.print(
                Maze.isVisited(x, y) ? " * " : "   "
            );
        }

        Serial.print(
            Maze.getWall(MAZE_WIDTH - 1, y, EAST) == WALL_CLOSED
                ? '|'
                : ' '
        );

        Serial.println();
    }

    for (int x = 0; x < MAZE_WIDTH; x++) {
        Serial.print('+');
        Serial.print(
            Maze.getWall(x, 0, SOUTH) == WALL_CLOSED ? "---" : "   "
        );
    }

    Serial.println('+');
}

void Calibration::printTof() {
    // Enough rounds that only fresh readings are shown.
    for (int i = 0; i < TOF_MEDIAN_FILTER_SAMPLES + TOF_CONFIRM_SAMPLES; i++) {
        ToF.update();
    }

    Serial.print(F("FRONT="));
    Serial.print(ToF.frontDistanceMM());

    Serial.print(F("mm DIAG_L="));
    Serial.print(ToF.diagLeftDistanceMM());

    Serial.print(F("mm DIAG_R="));
    Serial.print(ToF.diagRightDistanceMM());

    Serial.print(F("mm LEFT="));
    Serial.print(ToF.leftDistanceMM());

    Serial.print(F("mm RIGHT="));
    Serial.print(ToF.rightDistanceMM());

    Serial.println(F("mm"));

    Serial.print(F("  wallFront="));
    Serial.print((int)ToF.wallFront());

    Serial.print(F(" wallLeft="));
    Serial.print((int)ToF.wallLeft());

    Serial.print(F(" wallRight="));
    Serial.println((int)ToF.wallRight());

    static const char* const kNames[(int)TofId::COUNT] = {
        "FRONT", "DIAG_L", "DIAG_R", "LEFT", "RIGHT"
    };
    for (int i = 0; i < (int)TofId::COUNT; i++) {
        TofId id = (TofId)i;
        Serial.print(F("  "));
        Serial.print(kNames[i]);
        Serial.print(F(": "));
        if (!NAV_SQUARE_TO_FRONT_WALL_ENABLED &&
            (id == TofId::DIAG_LEFT || id == TofId::DIAG_RIGHT)) {
            Serial.println(F("OFF (unused while NAV_SQUARE_TO_FRONT_WALL_ENABLED is false)"));
        } else if (!ToF.sensorOk(id)) {
            Serial.println(F("FAILED (not initialized)"));
        } else if (!ToF.isHealthy(id)) {
            Serial.println(F("FAILED (timeout/I2C error; distance above is stale)"));
        } else if (ToF.lastReadInvalid(id)) {
            Serial.println(F("OK (out of range)"));
        } else {
            Serial.println(F("OK"));
        }
    }
}

void Calibration::printEncoders() {
    // Speed over the next 100 ms.
    Encoders.update();
    delay(100);
    Encoders.update();

    Serial.print(F("L count="));
    Serial.print(Encoders.getLeftCount());

    Serial.print(F(" speed="));
    Serial.print(Encoders.getLeftSpeed());

    Serial.print(F("mm/s RPM="));
    Serial.println(Encoders.getLeftRPM());

    Serial.print(F("R count="));
    Serial.print(Encoders.getRightCount());

    Serial.print(F(" speed="));
    Serial.print(Encoders.getRightSpeed());

    Serial.print(F("mm/s RPM="));
    Serial.println(Encoders.getRightRPM());
}

// (left - right) mm -> degrees, same formula as HeadingEstimator.
static double travelDiffToDeg(double leftMinusRightMM) {
    return leftMinusRightMM / (double)TRACK_WIDTH_MM * (180.0 / PI);
}

// Exactly one finite number > 0.
static bool parsePositiveArg(const char* text, float& value) {
    char* end = nullptr;
    float v = strtof(text, &end);

    if (end == text) return false;
    while (isspace(static_cast<unsigned char>(*end))) ++end;
    if (*end != '\0') return false;

    if (!(v > 0.0f) || v > 100000.0f) return false;

    value = v;
    return true;
}

void Calibration::printOdom() {
    Encoders.update();
    delay(100);
    Encoders.update();

    long left = 0;
    long right = 0;
    Encoders.getCounts(left, right);

    Serial.print(F("L count="));
    Serial.print(left);

    Serial.print(F(" R count="));
    Serial.print(right);

    Serial.print(F(" L-R="));
    Serial.println(left - right);

    Serial.print(F("L travel="));
    Serial.print(Encoders.leftCountsToMM(left), 2);

    Serial.print(F("mm R travel="));
    Serial.print(Encoders.rightCountsToMM(right), 2);
    Serial.println(F("mm (since boot)"));

    Serial.print(F("heading="));
    Serial.print(HeadingEst.getHeadingDeg(), 2);

    Serial.print(F("deg angVel="));
    Serial.print(HeadingEst.getAngularVelocityDegS(), 1);
    Serial.println(F("deg/s (clockwise +)"));

    Serial.print(F("WHEEL_DIAMETER_MM="));
    Serial.print(WHEEL_DIAMETER_MM, 2);

    Serial.print(F(" TRACK_WIDTH_MM="));
    Serial.print(TRACK_WIDTH_MM, 2);

    Serial.print(F(" counts/wheel rev="));
    Serial.println(ENCODER_COUNTS_PER_WHEEL_REV, 1);

    Serial.print(F("scale L="));
    Serial.print(WHEEL_LEFT_DISTANCE_SCALE, 5);

    Serial.print(F(" R="));
    Serial.print(WHEEL_RIGHT_DISTANCE_SCALE, 5);

    Serial.print(F(" mm/count L="));
    Serial.print(Encoders.leftCountsToMM(1), 5);

    Serial.print(F(" R="));
    Serial.println(Encoders.rightCountsToMM(1), 5);

    static const char kHeadingNames[4] = {'N', 'E', 'S', 'W'};
    Serial.print(F("pose: cell ("));
    Serial.print(Nav.x());
    Serial.print(',');
    Serial.print(Nav.y());
    Serial.print(F(") facing "));
    Serial.print(kHeadingNames[Nav.heading() & 3]);
    Serial.print(Nav.isPoseDirty() ? F(" DIRTY") : F(" ok"));
    Serial.print(F(" sub-cell offset E="));
    Serial.print(Nav.offsetEastMM(), 1);
    Serial.print(F("mm N="));
    Serial.print(Nav.offsetNorthMM(), 1);
    Serial.println(F("mm"));

    const Navigator::CorrectionStats& cs = Nav.correctionStats();
    Serial.print(F("wall corrections applied/rejected: heading "));
    Serial.print(cs.headingApplied);
    Serial.print('/');
    Serial.print(cs.headingRejected);
    Serial.print(F(" lateral "));
    Serial.print(cs.lateralApplied);
    Serial.print('/');
    Serial.print(cs.lateralRejected);
    Serial.print(F(" along "));
    Serial.print(cs.alongApplied);
    Serial.print('/');
    Serial.print(cs.alongRejected);
    Serial.print(F(" off-grid skips "));
    Serial.print(cs.offGridSkipped);
    Serial.print(F(" front snaps "));
    Serial.print(cs.frontSquareSnaps);
    Serial.print(F(" last heading step "));
    Serial.print(cs.lastHeadingStepDeg, 2);
    Serial.println(F("deg"));

    if (m_odomBaselineSet) {
        long dl = left - m_odomBaseLeft;
        long dr = right - m_odomBaseRight;
        double dlMM = Encoders.leftCountsToMM(dl);
        double drMM = Encoders.rightCountsToMM(dr);

        Serial.print(F("since odomzero: dL="));
        Serial.print(dl);

        Serial.print(F(" dR="));
        Serial.print(dr);

        Serial.print(F(" forward="));
        Serial.print((dlMM + drMM) / 2.0, 1);

        Serial.print(F("mm rotation="));
        Serial.print(travelDiffToDeg(dlMM - drMM), 2);
        Serial.println(F("deg"));
    }

    if (!ODOMETRY_GEOMETRY_VERIFIED) {
        Serial.println(F(
            "[WARN] ODOMETRY_GEOMETRY_VERIFIED=false: values above use "
            "unmeasured WHEEL_DIAMETER_MM/TRACK_WIDTH_MM placeholders."
        ));
    }
}

void Calibration::printTrackCal(float physicalDeg) {
    if (!m_odomBaselineSet) {
        Serial.println(F("Type 'odomzero' first, then rotate the robot in place."));
        return;
    }

    long left = 0;
    long right = 0;
    Encoders.getCounts(left, right);

    long dl = left - m_odomBaseLeft;
    long dr = right - m_odomBaseRight;
    double dlMM = Encoders.leftCountsToMM(dl);
    double drMM = Encoders.rightCountsToMM(dr);
    double diffMM = dlMM - drMM;

    Serial.print(F("dL="));
    Serial.print(dl);

    Serial.print(F(" dR="));
    Serial.print(dr);

    Serial.print(F(" forward="));
    Serial.print((dlMM + drMM) / 2.0, 1);

    Serial.print(F("mm encoder rotation="));
    Serial.print(travelDiffToDeg(diffMM), 2);

    Serial.print(F("deg (clockwise +) physical="));
    Serial.print(physicalDeg, 2);
    Serial.println(F("deg"));

    if (fabs(diffMM) < 1.0) {
        Serial.println(F("Too little rotation measured; cannot compute a track width."));
        return;
    }

    // track width = |left - right| / real rotation (rad)
    double physicalRad = (double)physicalDeg * PI / 180.0;
    double impliedTrackMM = fabs(diffMM) / physicalRad;

    Serial.print(F("implied TRACK_WIDTH_MM="));
    Serial.print(impliedTrackMM, 2);

    Serial.print(F(" (current "));
    Serial.print(TRACK_WIDTH_MM, 2);
    Serial.println(F("; valid only for the current wheel diameter and scales)"));
}

void Calibration::printWheelCal(float physicalMM) {
    if (!m_odomBaselineSet) {
        Serial.println(F("Type 'odomzero' first, then push the robot straight forward."));
        return;
    }

    long left = 0;
    long right = 0;
    Encoders.getCounts(left, right);

    long dl = left - m_odomBaseLeft;
    long dr = right - m_odomBaseRight;

    Serial.print(F("dL="));
    Serial.print(dl);

    Serial.print(F(" dR="));
    Serial.print(dr);

    Serial.print(F(" encoder forward="));
    Serial.print((Encoders.leftCountsToMM(dl) + Encoders.rightCountsToMM(dr)) / 2.0, 1);

    Serial.print(F("mm physical="));
    Serial.print(physicalMM, 1);
    Serial.println(F("mm"));

    if (dl <= 0 || dr <= 0) {
        Serial.println(F("Both wheels must have moved forward; push the robot straight forward."));
        return;
    }

    // physicalMM = counts / countsPerRev * PI * diameter, solved per wheel.
    double impliedLeft =
        physicalMM * (double)ENCODER_COUNTS_PER_WHEEL_REV / ((double)dl * PI);
    double impliedRight =
        physicalMM * (double)ENCODER_COUNTS_PER_WHEEL_REV / ((double)dr * PI);
    double suggestedDiameter = (impliedLeft + impliedRight) / 2.0;

    Serial.print(F("implied wheel diameter left="));
    Serial.print(impliedLeft, 3);

    Serial.print(F("mm right="));
    Serial.print(impliedRight, 3);

    Serial.print(F("mm L/R count ratio="));
    Serial.println((double)dl / (double)dr, 4);

    Serial.print(F("suggest WHEEL_DIAMETER_MM="));
    Serial.print(suggestedDiameter, 3);

    Serial.print(F(" WHEEL_LEFT_DISTANCE_SCALE="));
    Serial.print(impliedLeft / suggestedDiameter, 5);

    Serial.print(F(" WHEEL_RIGHT_DISTANCE_SCALE="));
    Serial.println(impliedRight / suggestedDiameter, 5);

    Serial.print(F("(current "));
    Serial.print(WHEEL_DIAMETER_MM, 2);
    Serial.print(F(" / "));
    Serial.print(WHEEL_LEFT_DISTANCE_SCALE, 5);
    Serial.print(F(" / "));
    Serial.print(WHEEL_RIGHT_DISTANCE_SCALE, 5);
    Serial.println(F("; repeat over a long, straight, measured push)"));
}

void Calibration::runTurnTest(int stepDeg, int reps) {
    Nav.markPoseDirty();

    // Baseline for 'trackcal'.
    Encoders.getCounts(m_odomBaseLeft, m_odomBaseRight);
    m_odomBaselineSet = true;

    const float startDeg = HeadingEst.getHeadingDeg();
    int completed = 0;

    for (int i = 1; i <= reps; i++) {
        // Absolute targets, as in Navigator; a 180 is two right turns.
        const float target = startDeg + (float)(i * stepDeg);
        MotionResult r;

        if (stepDeg == 180) {
            r = Motion.turnToHeading(target - 90.0f);
            if (r == MotionResult::SUCCESS) r = Motion.turnToHeading(target);
        } else {
            r = Motion.turnToHeading(target);
        }

        Serial.print(F("turn "));
        Serial.print(i);
        Serial.print('/');
        Serial.print(reps);
        Serial.print(F(" result="));
        Serial.print(motionResultName(r));
        Serial.print(F(" residual="));
        Serial.print(HeadingEst.headingErrorDeg(target), 2);
        Serial.println(F("deg"));

        if (r != MotionResult::SUCCESS) break;
        completed++;
    }

    long left = 0;
    long right = 0;
    Encoders.getCounts(left, right);

    double diffMM = Encoders.leftCountsToMM(left - m_odomBaseLeft) -
                    Encoders.rightCountsToMM(right - m_odomBaseRight);

    Serial.print(F("encoder rotation="));
    Serial.print(travelDiffToDeg(diffMM), 2);
    Serial.print(F("deg commanded="));
    Serial.print(completed * stepDeg);
    Serial.println(F("deg (clockwise +)"));

    Serial.println(F(
        "Measure the robot's real total rotation, then 'trackcal <deg>' "
        "for the implied TRACK_WIDTH_MM. Pose is dirty: 'rehome' before 'run'."
    ));
}

void Calibration::handleLine(char* line, bool manualAllowed) {
    // Any command ends a raw motor test.
    if (m_rawMotorActive) Motors.stopMotors();
    m_rawMotorActive = false;

    while (isspace(static_cast<unsigned char>(*line))) ++line;
    char* end = line + strlen(line);
    while (end > line && isspace(static_cast<unsigned char>(end[-1]))) --end;
    *end = '\0';
    for (char* p = line; *p; ++p) {
        *p = static_cast<char>(tolower(static_cast<unsigned char>(*p)));
    }

    if (*line == '\0') {
        return;
    }

    if (strcmp(line, "help") == 0) {
        printHelp();
        return;
    }

    if (strcmp(line, "estop") == 0 || strcmp(line, "stop") == 0 || strcmp(line, "x") == 0) {
        Motion.emergencyStop();
        Serial.println(F("E-stop latched; motors stopped."));
        return;
    }

    if (!manualAllowed) {
        Serial.println(F("Command unavailable during navigation or ERROR; reset after ERROR."));
        return;
    }

    if (strncmp(line, "motor", 5) != 0) Motors.stopMotors();

    if (strcmp(line, "resume") == 0) {
        Motion.clearEstop();
        Serial.println(F("E-stop cleared; issue 'run' to start."));
        return;
    }

    if (strcmp(line, "rehome") == 0) {
        Nav.reHome();
        Serial.println(
            F("Pose re-homed to (START_X, START_Y, START_HEADING); "
              "learned map preserved. 'run' is allowed again.")
        );
        return;
    }

    if (strcmp(line, "tof") == 0) {
        printTof();
        return;
    }

    if (strcmp(line, "encoder") == 0) {
        printEncoders();
        return;
    }

    if (strcmp(line, "odom") == 0) {
        printOdom();
        return;
    }

    if (strcmp(line, "odomzero") == 0) {
        Nav.markPoseDirty();
        Encoders.getCounts(m_odomBaseLeft, m_odomBaseRight);
        m_odomBaselineSet = true;

        Serial.println(F(
            "Odometry baseline recorded. Rotate or push the robot by hand, "
            "then use 'odom', 'trackcal <deg>' or 'wheelcal <mm>'. "
            "Pose is now dirty: 'rehome' at the start before 'run'."
        ));
        return;
    }

    if (strncmp(line, "trackcal", 8) == 0 &&
        (line[8] == '\0' || isspace(static_cast<unsigned char>(line[8])))) {
        float physicalDeg = 0.0f;

        if (!parsePositiveArg(line + 8, physicalDeg)) {
            Serial.println(F("usage: trackcal <physical_deg>  (degrees actually rotated since odomzero, > 0)"));
            return;
        }

        printTrackCal(physicalDeg);
        return;
    }

    if (strncmp(line, "wheelcal", 8) == 0 &&
        (line[8] == '\0' || isspace(static_cast<unsigned char>(line[8])))) {
        float physicalMM = 0.0f;

        if (!parsePositiveArg(line + 8, physicalMM)) {
            Serial.println(F("usage: wheelcal <physical_mm>  (mm actually pushed straight since odomzero, > 0)"));
            return;
        }

        printWheelCal(physicalMM);
        return;
    }

    if (strcmp(line, "maze") == 0) {
        printMaze();
        return;
    }

    if (Motion.isEstopLatched() &&
        (strcmp(line, "forward") == 0 || strcmp(line, "turnleft") == 0 || strcmp(line, "turnright") == 0 ||
         strcmp(line, "turn180") == 0 || strcmp(line, "align") == 0 || strcmp(line, "run") == 0 ||
         strncmp(line, "motor", 5) == 0 || strncmp(line, "turntest", 8) == 0)) {
        Serial.println(F("E-stop latched; motion commands rejected."));
        return;
    }

    if (strncmp(line, "turntest", 8) == 0 &&
        (line[8] == '\0' || isspace(static_cast<unsigned char>(line[8])))) {
        char* rest = line + 8;
        char* end = nullptr;
        long stepDeg = strtol(rest, &end, 10);
        long reps = 1;
        bool ok = end != rest && (stepDeg == 90 || stepDeg == -90 || stepDeg == 180);

        if (ok) {
            while (isspace(static_cast<unsigned char>(*end))) ++end;
            if (*end != '\0') {
                char* repsEnd = nullptr;
                reps = strtol(end, &repsEnd, 10);
                while (isspace(static_cast<unsigned char>(*repsEnd))) ++repsEnd;
                ok = repsEnd != end && *repsEnd == '\0' && reps >= 1 && reps <= 8;
            }
        }

        if (!ok) {
            Serial.println(F("usage: turntest <90|-90|180> [1-8]  (clockwise positive)"));
            return;
        }

        runTurnTest(static_cast<int>(stepDeg), static_cast<int>(reps));
        return;
    }

    if (strcmp(line, "forward") == 0) {
        // Dirty even if the move fails: it may have moved partway.
        Nav.markPoseDirty();
        MotionResult r = Motion.moveForwardOneCell();

        Serial.print(F("moveForwardOneCell result="));
        Serial.println(motionResultName(r));

        return;
    }

    if (strcmp(line, "turnleft") == 0) {
        Nav.markPoseDirty();
        MotionResult r = Motion.turnLeft90();

        Serial.print(F("turnLeft90 result="));
        Serial.println(motionResultName(r));

        return;
    }

    if (strcmp(line, "turnright") == 0) {
        Nav.markPoseDirty();
        MotionResult r = Motion.turnRight90();

        Serial.print(F("turnRight90 result="));
        Serial.println(motionResultName(r));

        return;
    }

    if (strcmp(line, "turn180") == 0) {
        Nav.markPoseDirty();
        MotionResult r = Motion.turn180();

        Serial.print(F("turn180 result="));
        Serial.println(motionResultName(r));

        return;
    }

    if (strcmp(line, "align") == 0) {
        // Fresh readings first.
        for (int i = 0; i < TOF_MEDIAN_FILTER_SAMPLES + TOF_CONFIRM_SAMPLES; i++) {
            ToF.update();
        }

        Nav.markPoseDirty();
        MotionResult rf = Motion.alignFront();
        MotionResult rl = Motion.alignLeft();
        MotionResult rr = Motion.alignRight();

        Serial.print(F("align done front="));
        Serial.print(motionResultName(rf));

        Serial.print(F(" left="));
        Serial.print(motionResultName(rl));

        Serial.print(F(" right="));
        Serial.println(motionResultName(rr));

        return;
    }

    if (strcmp(line, "run") == 0) {
        g_calibrationRequestsMazeRun = true;
        Serial.println(F("maze run requested"));
        return;
    }

    if (strncmp(line, "motor", 5) == 0) {
        char* rest = line + 5;
        while (isspace(static_cast<unsigned char>(*rest))) ++rest;

        if (strcmp(rest, "left") == 0) {
            Nav.markPoseDirty();
            Motors.setMotorPWM(MOTOR_PWM_MIN_MOVING + 100, 0);
            m_rawMotorActive = true;
            Serial.println(F("left motor spinning"));
        }
        else if (strcmp(rest, "right") == 0) {
            Nav.markPoseDirty();
            Motors.setMotorPWM(0, MOTOR_PWM_MIN_MOVING + 100);
            m_rawMotorActive = true;
            Serial.println(F("right motor spinning"));
        }
        else {
            char* next;
            long l = strtol(rest, &next, 10);
            if (next != rest && isspace(static_cast<unsigned char>(*next))) {
                while (isspace(static_cast<unsigned char>(*next))) ++next;
                char* tail;
                long r = strtol(next, &tail, 10);
                while (isspace(static_cast<unsigned char>(*tail))) ++tail;
                if (tail == next || *tail || l < -MOTOR_PWM_MAX || l > MOTOR_PWM_MAX ||
                    r < -MOTOR_PWM_MAX || r > MOTOR_PWM_MAX) {
                    Serial.println(F("Invalid motor PWM; use values within the configured limit."));
                    return;
                }

                Nav.markPoseDirty();
                Motors.setMotorPWM(static_cast<int>(l), static_cast<int>(r));
                m_rawMotorActive = true;

                Serial.print(F("motor l="));
                Serial.print(l);

                Serial.print(F(" r="));
                Serial.println(r);
            }
            else {
                Serial.println(
                    F("usage: motor <l> <r>  |  motor left  |  motor right")
                );
            }
        }

        if (m_rawMotorActive) m_rawMotorStartMs = millis();

        return;
    }

    Serial.print(F("Unknown command: "));
    Serial.println(line);
}

void Calibration::markSerialInputBoundary() {
    // Bytes already waiting arrived before this boundary.
    m_preBoundaryBytesPending = Serial.available();
}

void Calibration::invalidatePendingLine() {
    // A half-typed command must not run after the run ends.
    if (m_commandLength > 0) {
        m_discardingCommand = true;
    }
}

void Calibration::pollSerial(bool manualAllowed) {
    if (m_rawMotorActive &&
        (!manualAllowed || (uint32_t)(millis() - m_rawMotorStartMs) >= RAW_MOTOR_MAX_MS)) {
        Motors.stopMotors();
        m_rawMotorActive = false;
        Serial.println(F("Raw motor test ended; motors stopped."));
    }

    while (Serial.available()) {
        char c = (char)Serial.read();

        // Byte was queued before the last boundary.
        bool preBoundary = m_preBoundaryBytesPending > 0;
        if (preBoundary) --m_preBoundaryBytesPending;

        if (c == ESTOP_TRIGGER_CHAR || c == 'X') {
            m_commandLength = 0;
            m_discardingCommand = false;
            m_rawMotorActive = false;
            Motion.emergencyStop();
            Serial.println(F("E-stop latched; motors stopped."));
            continue;
        }

        if (c == '\n') {
            if (!m_discardingCommand) {
                m_command[m_commandLength] = '\0';
                // Allowed only if allowed both when started and now.
                handleLine(m_command, m_lineManualAllowed && manualAllowed);
            }
            m_commandLength = 0;
            m_discardingCommand = false;
            if (g_calibrationRequestsMazeRun) manualAllowed = false;
        }
        else if (c != '\r') {
            if (m_discardingCommand) continue;
            if (m_commandLength == 0) {
                // New line: remember whether commands were allowed when it started.
                m_lineManualAllowed = preBoundary ? false : manualAllowed;
            }
            if (m_commandLength < sizeof(m_command) - 1) {
                m_command[m_commandLength++] = c;
            } else {
                m_commandLength = 0;
                m_discardingCommand = true;
                Serial.println(F("Command too long; discarded."));
            }
        }
    }
}
