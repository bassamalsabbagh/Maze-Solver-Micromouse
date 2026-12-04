#include "Navigator.h"
#include "Config.h"
#include "ToFSensors.h"
#include "FloodFill.h"
#include "HeadingEstimator.h"
#include "EncoderManager.h"
#include <math.h>

Navigator Nav;

namespace {
// N=0, E=1, S=2, W=3 -> degrees, clockwise positive.
float headingToDeg(uint8_t h) { return h * 90.0f; }

constexpr float NAV_DEG_PER_RAD = (float)(180.0 / PI);
constexpr float NAV_RAD_PER_DEG = (float)(PI / 180.0);

// Re-sense attempts when the only way downhill is through an UNKNOWN wall.
constexpr uint8_t NAV_UNKNOWN_EDGE_RESENSE_ATTEMPTS = 2;

// A sensable wall (front/left/right) is UNKNOWN and leads downhill.
bool unknownDownhillWall(int x, int y, uint8_t h) {
    const uint8_t dirs[3] = {h, turnedLeft(h), turnedRight(h)};
    const int here = Flood.valueAt(x, y);

    for (uint8_t d : dirs) {
        if (Maze.getWall(x, y, d) != WALL_UNKNOWN) continue;
        const int nx = x + HEADING_DX[d];
        const int ny = y + HEADING_DY[d];
        if (Maze.inBounds(nx, ny) && Flood.valueAt(nx, ny) < here) return true;
    }
    return false;
}

// (east, north) <-> (along heading h, to its right).
float alongOf(float east, float north, uint8_t h) {
    return east * HEADING_DX[h] + north * HEADING_DY[h];
}

float crossOf(float east, float north, uint8_t h) {
    uint8_t r = turnedRight(h);
    return east * HEADING_DX[r] + north * HEADING_DY[r];
}

void fromAlongCross(float along, float cross, uint8_t h, float& east, float& north) {
    uint8_t r = turnedRight(h);
    east = along * HEADING_DX[h] + cross * HEADING_DX[r];
    north = along * HEADING_DY[h] + cross * HEADING_DY[r];
}

// Robot centre to side wall, from reading d at angle psi off the grid:
//   left:  (d - xL) cos(psi) - yL sin(psi)
//   right: (d + xR) cos(psi) + yR sin(psi)
float leftWallFromCentreMM(float readingMM, float psiRad) {
    return (readingMM - TOF_LEFT_OFFSET_X_MM) * cosf(psiRad) -
           TOF_LEFT_OFFSET_Y_MM * sinf(psiRad);
}

float rightWallFromCentreMM(float readingMM, float psiRad) {
    return (readingMM + TOF_RIGHT_OFFSET_X_MM) * cosf(psiRad) +
           TOF_RIGHT_OFFSET_Y_MM * sinf(psiRad);
}

// The same divided by cos(psi), for the lateral offset.
float leftWallLateralMM(float readingMM, float psiRad) {
    return readingMM - TOF_LEFT_OFFSET_X_MM - TOF_LEFT_OFFSET_Y_MM * tanf(psiRad);
}

float rightWallLateralMM(float readingMM, float psiRad) {
    return readingMM + TOF_RIGHT_OFFSET_X_MM + TOF_RIGHT_OFFSET_Y_MM * tanf(psiRad);
}

// Heading error (real - encoder, deg) from one side wall seen at both ends of
// a move. The real path is the encoder path rotated by the error e, so the
// wall's lateral shift = |enc| sin(e + atan2(encCross, encAlong)). Solved by
// a short iteration, since the shift itself depends on e.
float sideWallHeadingErrorDeg(bool leftSide, float startMM, float endMM,
                              float startRelDeg, float endRelDeg,
                              float encAlongMM, float encCrossMM) {
    const float encLengthMM = sqrtf(encAlongMM * encAlongMM + encCrossMM * encCrossMM);
    const float encAngleRad = atan2f(encCrossMM, encAlongMM);
    float errorRad = 0.0f;

    for (uint8_t i = 0; i < 3; i++) {
        const float psiStart = startRelDeg * NAV_RAD_PER_DEG + errorRad;
        const float psiEnd = endRelDeg * NAV_RAD_PER_DEG + errorRad;

        const float realCrossMM = leftSide
            ? leftWallFromCentreMM(endMM, psiEnd) - leftWallFromCentreMM(startMM, psiStart)
            : rightWallFromCentreMM(startMM, psiStart) - rightWallFromCentreMM(endMM, psiEnd);

        errorRad = asinf(constrain(realCrossMM / encLengthMM, -1.0f, 1.0f)) - encAngleRad;
    }

    return errorRad * NAV_DEG_PER_RAD;
}
}

void Navigator::begin() {
    Maze.begin();
    m_x = START_X;
    m_y = START_Y;
    m_heading = START_HEADING;
    m_poseDirty = false;
    HeadingEst.setHeadingDeg(headingToDeg(m_heading));
    resetSubCellEstimate();
    computeGoalCells();
}

void Navigator::reHome() {
    // Like begin(), but keeps the learned map.
    m_x = START_X;
    m_y = START_Y;
    m_heading = START_HEADING;
    HeadingEst.setHeadingDeg(headingToDeg(m_heading));
    resetSubCellEstimate();
    m_poseDirty = false;
}

void Navigator::resetSubCellEstimate() {
    m_offsetEastMM = 0.0f;
    m_offsetNorthMM = 0.0f;
    m_pendingCheck.valid = false;
    m_cellLeft.ok = false;
    m_cellRight.ok = false;
}

bool Navigator::faceStartHeading() {
    // Same turns as step(); a 180 is two right turns.
    const uint8_t target = (uint8_t)START_HEADING;
    int diff = ((int)target - (int)m_heading + 4) % 4;

    m_pendingCheck.valid = false;

    if (diff == 0) return true;

    if (NAV_SQUARE_TO_FRONT_WALL_ENABLED &&
        ToF.wallFront() == WallStatus::WALL_PRESENT) {
        bool squared = false;
        if (Motion.squareToFrontWall(&squared) != MotionResult::SUCCESS) return false;
        if (squared) snapHeadingToFrontWall();
    }

    MotionResult tr;
    if (diff == 2) {
        tr = Motion.turnToHeading(headingToDeg(turnedRight(m_heading)));
        if (tr == MotionResult::SUCCESS) tr = Motion.turnToHeading(headingToDeg(target));
    } else {
        tr = Motion.turnToHeading(headingToDeg(target));
    }

    if (tr != MotionResult::SUCCESS) return false;
    m_heading = target;
    return true;
}

void Navigator::computeGoalCells() {
    uint8_t xs[2], ys[2];
    uint8_t xCount = 0, yCount = 0;

    if (MAZE_WIDTH % 2 == 0) {
        xs[0] = MAZE_WIDTH / 2 - 1; xs[1] = MAZE_WIDTH / 2; xCount = 2;
    } else {
        xs[0] = MAZE_WIDTH / 2; xCount = 1;
    }
    if (MAZE_HEIGHT % 2 == 0) {
        ys[0] = MAZE_HEIGHT / 2 - 1; ys[1] = MAZE_HEIGHT / 2; yCount = 2;
    } else {
        ys[0] = MAZE_HEIGHT / 2; yCount = 1;
    }

    m_goalCellCount = 0;
    for (uint8_t yi = 0; yi < yCount; yi++)
        for (uint8_t xi = 0; xi < xCount; xi++)
            m_goalCells[m_goalCellCount++] = {xs[xi], ys[yi]};
}

bool Navigator::senseAndUpdateWalls() {
    // Each cell's walls are confirmed from fresh readings only.
    ToF.resetWallClassifications();

    constexpr uint8_t SENSE_SAMPLES =
        TOF_MEDIAN_FILTER_SAMPLES / 2 + 1 + TOF_CONFIRM_SAMPLES;
    for (uint8_t i = 0; i < SENSE_SAMPLES; i++) {
        ToF.update();
    }

    // Only unknown walls are recorded; an unhealthy sensor leaves them unknown.
    uint8_t front = m_heading;
    uint8_t left = turnedLeft(m_heading);
    uint8_t right = turnedRight(m_heading);

    if (Maze.getWall(m_x, m_y, front) == WALL_UNKNOWN && ToF.isHealthy(TofId::FRONT)) {
        WallStatus s = ToF.wallFront();
        if (s != WallStatus::WALL_UNKNOWN_INVALID) {
            WallState ws = (s == WallStatus::WALL_PRESENT) ? WALL_CLOSED : WALL_OPEN;
            Maze.recordSharedWall(m_x, m_y, front, ws);
        }
    }
    if (Maze.getWall(m_x, m_y, left) == WALL_UNKNOWN && ToF.isHealthy(TofId::LEFT)) {
        WallStatus s = ToF.wallLeft();
        if (s != WallStatus::WALL_UNKNOWN_INVALID) {
            WallState ws = (s == WallStatus::WALL_PRESENT) ? WALL_CLOSED : WALL_OPEN;
            Maze.recordSharedWall(m_x, m_y, left, ws);
        }
    }
    if (Maze.getWall(m_x, m_y, right) == WALL_UNKNOWN && ToF.isHealthy(TofId::RIGHT)) {
        WallStatus s = ToF.wallRight();
        if (s != WallStatus::WALL_UNKNOWN_INVALID) {
            WallState ws = (s == WallStatus::WALL_PRESENT) ? WALL_CLOSED : WALL_OPEN;
            Maze.recordSharedWall(m_x, m_y, right, ws);
        }
    }
    return true;
}

Navigator::SideReading Navigator::readSideWall(bool leftSide) const {
    const TofId id = leftSide ? TofId::LEFT : TofId::RIGHT;
    const uint8_t dir = leftSide ? turnedLeft(m_heading) : turnedRight(m_heading);
    const WallStatus status = leftSide ? ToF.wallLeft() : ToF.wallRight();
    const uint16_t mm = leftSide ? ToF.leftDistanceMM() : ToF.rightDistanceMM();

    const bool ok = ToF.isHealthy(id) &&
                    status == WallStatus::WALL_PRESENT &&
                    !ToF.lastReadInvalid(id) &&
                    mm <= TOF_WALL_PRESENT_MM &&
                    Maze.getWall(m_x, m_y, dir) == WALL_CLOSED;

    return {ok, (float)mm};
}

void Navigator::applyWallCorrections() {
    // The pending check is used by this pass only.
    const PendingCheck check = m_pendingCheck;
    m_pendingCheck.valid = false;

    m_cellLeft = readSideWall(true);
    m_cellRight = readSideWall(false);

    // Encoder heading minus grid heading.
    const float relDeg = -HeadingEst.headingErrorDeg(headingToDeg(m_heading));

    // Everything below assumes the robot is nearly square to the grid.
    if (fabsf(relDeg) > WALL_CORRECTION_MAX_GRID_ERROR_DEG) {
        m_cellLeft.ok = false;
        m_cellRight.ok = false;
        m_corrStats.offGridSkipped++;
        return;
    }

    bool headingApplied = false;
    float headingStepDeg = 0.0f;

    // ---- Heading: the same side wall at both ends of a move ----
    if (TOF_SIDE_WALL_HEADING_CORRECTION_ENABLED &&
        check.valid && check.heading == m_heading && check.encAlongMM > 0.0f) {
        const bool haveLeft = check.left.ok && m_cellLeft.ok;
        const bool haveRight = check.right.ok && m_cellRight.ok;

        if (haveLeft || haveRight) {
            const float leftDeg = haveLeft
                ? sideWallHeadingErrorDeg(true, check.left.mm, m_cellLeft.mm,
                                          check.startRelDeg, relDeg,
                                          check.encAlongMM, check.encCrossMM)
                : 0.0f;
            const float rightDeg = haveRight
                ? sideWallHeadingErrorDeg(false, check.right.mm, m_cellRight.mm,
                                          check.startRelDeg, relDeg,
                                          check.encAlongMM, check.encCrossMM)
                : 0.0f;

            const bool sidesAgree = !(haveLeft && haveRight) ||
                fabsf(leftDeg - rightDeg) <= WALL_HEADING_SIDES_AGREE_DEG;

            const float errorDeg = (haveLeft && haveRight)
                ? (leftDeg + rightDeg) / 2.0f
                : (haveLeft ? leftDeg : rightDeg);

            if (sidesAgree && fabsf(errorDeg) <= WALL_HEADING_MAX_PLAUSIBLE_DEG) {
                headingStepDeg = constrain(
                    errorDeg * WALL_HEADING_CORRECTION_GAIN,
                    -WALL_HEADING_CORRECTION_MAX_STEP_DEG,
                    WALL_HEADING_CORRECTION_MAX_STEP_DEG
                );
                HeadingEst.setHeadingDeg(HeadingEst.getHeadingDeg() + headingStepDeg);
                headingApplied = true;
                m_corrStats.headingApplied++;
                m_corrStats.lastHeadingStepDeg = headingStepDeg;
            } else {
                m_corrStats.headingRejected++;
            }
        }
    }

    bool lateralApplied = false;
    bool alongApplied = false;
    float along = alongOf(m_offsetEastMM, m_offsetNorthMM, m_heading);
    float cross = crossOf(m_offsetEastMM, m_offsetNorthMM, m_heading);

    if (TOF_WALL_POSITION_CORRECTION_ENABLED) {
        // ---- Lateral offset (+ = right of the centre line) ----
        bool haveCross = false;
        float measuredCross = 0.0f;

        const float psiRad = -HeadingEst.headingErrorDeg(headingToDeg(m_heading)) * NAV_RAD_PER_DEG;

        if (m_cellLeft.ok && m_cellRight.ok) {
            const float leftWallMM = leftWallLateralMM(m_cellLeft.mm, psiRad);
            const float rightWallMM = rightWallLateralMM(m_cellRight.mm, psiRad);
            measuredCross = (leftWallMM - rightWallMM) / 2.0f;
            // Centred = each side reads its own reference (the sensors differ).
            if (TOF_LEFT_CENTER_READING_MM > 0.0f && TOF_RIGHT_CENTER_READING_MM > 0.0f) {
                measuredCross -= (leftWallLateralMM(TOF_LEFT_CENTER_READING_MM, 0.0f) -
                                  rightWallLateralMM(TOF_RIGHT_CENTER_READING_MM, 0.0f)) / 2.0f;
            }
            haveCross = true;
        } else if (m_cellLeft.ok && TOF_LEFT_CENTER_READING_MM > 0.0f) {
            measuredCross = leftWallLateralMM(m_cellLeft.mm, psiRad) -
                            leftWallLateralMM(TOF_LEFT_CENTER_READING_MM, 0.0f);
            haveCross = true;
        } else if (m_cellRight.ok && TOF_RIGHT_CENTER_READING_MM > 0.0f) {
            measuredCross = rightWallLateralMM(TOF_RIGHT_CENTER_READING_MM, 0.0f) -
                            rightWallLateralMM(m_cellRight.mm, psiRad);
            haveCross = true;
        }

        if (haveCross) {
            if (fabsf(measuredCross) <= WALL_POSITION_MAX_OFFSET_MM) {
                cross = measuredCross;
                lateralApplied = true;
                m_corrStats.lateralApplied++;
            } else {
                m_corrStats.lateralRejected++;
            }
        }

        // ---- Along-track offset from the front wall ----
        if (TOF_FRONT_CENTER_READING_MM > 0.0f) {
            const uint16_t frontMM = ToF.frontDistanceMM();
            const bool frontOk = ToF.isHealthy(TofId::FRONT) &&
                                 ToF.wallFront() == WallStatus::WALL_PRESENT &&
                                 !ToF.lastReadInvalid(TofId::FRONT) &&
                                 frontMM <= TOF_WALL_PRESENT_MM &&
                                 Maze.getWall(m_x, m_y, m_heading) == WALL_CLOSED;

            if (frontOk) {
                // Closer than the centred reading = ahead of the cell centre.
                const float measuredAlong = TOF_FRONT_CENTER_READING_MM - (float)frontMM;

                if (fabsf(measuredAlong) <= WALL_POSITION_MAX_OFFSET_MM) {
                    along = measuredAlong;
                    alongApplied = true;
                    m_corrStats.alongApplied++;
                } else {
                    m_corrStats.alongRejected++;
                }
            }
        }

        fromAlongCross(along, cross, m_heading, m_offsetEastMM, m_offsetNorthMM);
    }

    if (headingApplied || lateralApplied || alongApplied) {
        Serial.print(F("[CORR] ("));
        Serial.print(m_x);
        Serial.print(',');
        Serial.print(m_y);
        Serial.print(F(")"));

        if (headingApplied) {
            Serial.print(F(" heading "));
            Serial.print(headingStepDeg, 2);
            Serial.print(F("deg"));
        }

        if (lateralApplied) {
            Serial.print(F(" lateral "));
            Serial.print(cross, 1);
            Serial.print(F("mm"));
        }

        if (alongApplied) {
            Serial.print(F(" along "));
            Serial.print(along, 1);
            Serial.print(F("mm"));
        }

        Serial.println();
    }
}

void Navigator::snapHeadingToFrontWall() {
    if (Maze.getWall(m_x, m_y, m_heading) != WALL_CLOSED) return;

    HeadingEst.setHeadingDeg(headingToDeg(m_heading));
    m_corrStats.frontSquareSnaps++;

    Serial.print(F("[CORR] ("));
    Serial.print(m_x);
    Serial.print(',');
    Serial.print(m_y);
    Serial.println(F(") heading reset to grid after front-wall squaring"));
}

uint8_t Navigator::chooseNextDirection() {
    uint8_t preference[4] = {
        m_heading, turnedLeft(m_heading), turnedRight(m_heading), opposite(m_heading)
    };

    int bestDir = -1;
    int bestValue = Flood.valueAt(m_x, m_y);
    for (int i = 0; i < 4; i++) {
        uint8_t d = preference[i];
        if (Maze.getWall(m_x, m_y, d) != WALL_OPEN) continue;
        int nx = m_x + HEADING_DX[d];
        int ny = m_y + HEADING_DY[d];
        if (!Maze.inBounds(nx, ny)) continue;
        int v = Flood.valueAt(nx, ny);
        if (v < bestValue) {
            bestValue = v;
            bestDir = d;
        }
    }

    if (bestDir == -1) return 0xFF;
    return (uint8_t)bestDir;
}

NavOutcome Navigator::step(const Cell* targets, uint8_t targetCount) {
    Maze.setVisited(m_x, m_y);

    if (!senseAndUpdateWalls()) return NavOutcome::FAULTED;

    applyWallCorrections();

    Flood.compute(targets, targetCount);

    for (uint8_t i = 0; i < targetCount; i++) {
        if (targets[i].x == m_x && targets[i].y == m_y) {
            return NavOutcome::REACHED_GOAL;
        }
    }

    if (Flood.valueAt(m_x, m_y) == FloodFill::INF_DIST)
        return NavOutcome::FAULTED;

    uint8_t nextDir = chooseNextDirection();

    // No open way downhill but an unknown wall might be one: sense again.
    for (uint8_t attempt = 0;
         nextDir == 0xFF && attempt < NAV_UNKNOWN_EDGE_RESENSE_ATTEMPTS &&
         unknownDownhillWall(m_x, m_y, m_heading);
         attempt++) {
        if (!senseAndUpdateWalls()) return NavOutcome::FAULTED;
        Flood.compute(targets, targetCount);
        nextDir = chooseNextDirection();
    }

    if (nextDir == 0xFF) return NavOutcome::FAULTED;

    // Safety: the way must be open in the map and clear on the live sensor
    // (behind has no sensor; the map is enough there).
    if (Maze.getWall(m_x, m_y, nextDir) != WALL_OPEN) {
        return NavOutcome::FAULTED;
    }

    if (nextDir == m_heading && ToF.wallFront() != WallStatus::WALL_ABSENT)
        return NavOutcome::FAULTED;
    if (nextDir == turnedLeft(m_heading) && ToF.wallLeft() != WallStatus::WALL_ABSENT)
        return NavOutcome::FAULTED;
    if (nextDir == turnedRight(m_heading) && ToF.wallRight() != WallStatus::WALL_ABSENT)
        return NavOutcome::FAULTED;

    if (NAV_SQUARE_TO_FRONT_WALL_ENABLED &&
        ToF.wallFront() == WallStatus::WALL_PRESENT) {
        bool squared = false;
        MotionResult sr = Motion.squareToFrontWall(&squared);
        if (sr != MotionResult::SUCCESS) return NavOutcome::FAULTED;
        if (squared) snapHeadingToFrontWall();
    }

    // Absolute grid headings, so turn errors don't add up.
    int diff = ((int)nextDir - (int)m_heading + 4) % 4;
    MotionResult tr = MotionResult::SUCCESS;
    if (diff == 1) tr = Motion.turnToHeading(headingToDeg(nextDir));
    else if (diff == 3) tr = Motion.turnToHeading(headingToDeg(nextDir));
    else if (diff == 2) {
        tr = Motion.turnToHeading(headingToDeg(turnedRight(m_heading)));
        if (tr == MotionResult::SUCCESS) tr = Motion.turnToHeading(headingToDeg(nextDir));
    }

    if (tr != MotionResult::SUCCESS) return NavOutcome::FAULTED;
    m_heading = nextDir;

    // After a turn, sense again in the new direction.
    bool readingsMatchHeading = (diff == 0);
    if (diff != 0 &&
        (TOF_SIDE_WALL_HEADING_CORRECTION_ENABLED || TOF_WALL_POSITION_CORRECTION_ENABLED)) {
        if (!senseAndUpdateWalls()) return NavOutcome::FAULTED;
        applyWallCorrections();
        if (ToF.wallFront() != WallStatus::WALL_ABSENT) return NavOutcome::FAULTED;
        readingsMatchHeading = true;
    }

    // Fix the offset on this move: shorter/longer for along, a small steer for cross.
    float along = alongOf(m_offsetEastMM, m_offsetNorthMM, m_heading);
    float cross = crossOf(m_offsetEastMM, m_offsetNorthMM, m_heading);
    float alongMoveMM = MAZE_CELL_SIZE_MM;
    float steerDeg = 0.0f;

    if (TOF_WALL_POSITION_CORRECTION_ENABLED) {
        alongMoveMM -= constrain(
            along, -MOVE_DISTANCE_CORRECTION_MAX_MM, MOVE_DISTANCE_CORRECTION_MAX_MM
        );
        // Right of the centre line -> steer left.
        steerDeg = constrain(
            -atan2f(cross, alongMoveMM) * NAV_DEG_PER_RAD,
            -MOVE_STEER_CORRECTION_MAX_DEG, MOVE_STEER_CORRECTION_MAX_DEG
        );
    }

    const float steerRad = steerDeg * NAV_RAD_PER_DEG;
    const float moveMM = alongMoveMM / cosf(steerRad);

    const float startRelDeg = -HeadingEst.headingErrorDeg(headingToDeg(m_heading));

    MotionResult mr = Motion.moveForwardOneCell(headingToDeg(m_heading) + steerDeg, moveMM);
    if (mr != MotionResult::SUCCESS) return NavOutcome::FAULTED;

    // Predicted offset at the next cell; the next sensing pass refines it.
    const float travelMM = Encoders.getDistanceMM();
    along += travelMM * cosf(steerRad) - MAZE_CELL_SIZE_MM;
    cross += travelMM * sinf(steerRad);
    fromAlongCross(along, cross, m_heading, m_offsetEastMM, m_offsetNorthMM);

    // Saved for the side-wall heading check at the next cell.
    if (readingsMatchHeading) {
        float encEastMM = 0.0f;
        float encNorthMM = 0.0f;
        Motion.lastMoveDisplacementMM(encEastMM, encNorthMM);

        m_pendingCheck = {
            true, m_heading, m_cellLeft, m_cellRight, startRelDeg,
            alongOf(encEastMM, encNorthMM, m_heading),
            crossOf(encEastMM, encNorthMM, m_heading)
        };
    }

    m_x += HEADING_DX[m_heading];
    m_y += HEADING_DY[m_heading];

    return NavOutcome::RUNNING;
}

NavOutcome Navigator::stepTowardGoal() {
    return step(m_goalCells, m_goalCellCount);
}

NavOutcome Navigator::stepTowardStart() {
    Cell startCell = {(uint8_t)START_X, (uint8_t)START_Y};
    NavOutcome r = step(&startCell, 1);
    if (r == NavOutcome::REACHED_GOAL) return NavOutcome::REACHED_START;
    return r;
}