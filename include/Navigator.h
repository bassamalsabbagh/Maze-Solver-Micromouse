#pragma once

#include <Arduino.h>
#include "MazeMap.h"
#include "MotionController.h"
#include "FloodFill.h"

// Sense -> update map -> flood fill -> choose direction -> move.

enum class NavOutcome {
    RUNNING,
    REACHED_GOAL,
    REACHED_START,
    FAULTED
};

class Navigator {
public:
    // Resets the position and clears the map.
    void begin();

    NavOutcome stepTowardGoal();
    NavOutcome stepTowardStart();

    int x() const {
        return m_x;
    }

    int y() const {
        return m_y;
    }

    uint8_t heading() const {
        return m_heading;
    }

    // Call before any manual command that can move the robot.
    void markPoseDirty() {
        m_poseDirty = true;
        m_pendingCheck.valid = false;
    }

    // While true, no run may start until reHome().
    bool isPoseDirty() const {
        return m_poseDirty;
    }

    // Back to the start pose; keeps the learned map.
    void reHome();

    // Robot offset from its cell centre, mm (+east, +north).
    float offsetEastMM() const {
        return m_offsetEastMM;
    }

    float offsetNorthMM() const {
        return m_offsetNorthMM;
    }

    struct CorrectionStats {
        uint16_t headingApplied;
        uint16_t headingRejected;
        uint16_t lateralApplied;
        uint16_t lateralRejected;
        uint16_t alongApplied;
        uint16_t alongRejected;
        uint16_t offGridSkipped;
        uint16_t frontSquareSnaps;
        float lastHeadingStepDeg;
    };

    const CorrectionStats& correctionStats() const {
        return m_corrStats;
    }

    // Turns to START_HEADING. False on any motion failure.
    bool faceStartHeading();

private:
    int m_x = START_X;
    int m_y = START_Y;
    uint8_t m_heading = START_HEADING;
    bool m_poseDirty = false;

    Cell m_goalCells[4];
    uint8_t m_goalCellCount = 0;

    float m_offsetEastMM = 0.0f;
    float m_offsetNorthMM = 0.0f;

    struct SideReading {
        bool ok;     // healthy, wall present, and CLOSED in the map
        float mm;
    };

    SideReading m_cellLeft = {false, 0.0f};
    SideReading m_cellRight = {false, 0.0f};

    // Last move's data, checked against the side walls at the next cell.
    struct PendingCheck {
        bool valid;
        uint8_t heading;
        SideReading left;     // start-cell readings
        SideReading right;
        float startRelDeg;    // heading error at move start
        float encAlongMM;     // encoder displacement along the heading
        float encCrossMM;     // and to its right
    };
    PendingCheck m_pendingCheck = {false, 0, {false, 0.0f}, {false, 0.0f}, 0.0f, 0.0f, 0.0f};

    CorrectionStats m_corrStats = {0, 0, 0, 0, 0, 0, 0, 0, 0.0f};

    void computeGoalCells();
    bool senseAndUpdateWalls();

    // Corrects heading and cell offset from the stationary readings.
    void applyWallCorrections();

    SideReading readSideWall(bool leftSide) const;

    void snapHeadingToFrontWall();

    void resetSubCellEstimate();

    // 0xFF if no open neighbour is reachable.
    uint8_t chooseNextDirection();

    NavOutcome step(
        const Cell* targets,
        uint8_t targetCount
    );
};

extern Navigator Nav;
