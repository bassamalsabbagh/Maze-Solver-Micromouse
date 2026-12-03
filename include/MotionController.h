#pragma once

#include <Arduino.h>
#include "PIDController.h"

// Straight moves: speed profile -> heading PID -> wheel speed PIDs -> PWM.
// Turns: heading PID -> equal and opposite wheel PWM.

enum class MotionResult {
    SUCCESS,
    TIMEOUT,
    ESTOP,
    FAULT
};

class MotionController {
public:
    MotionController();

    void begin();

    MotionResult moveForwardOneCell();
    MotionResult moveForwardOneCell(float headingTargetDeg);

    // distanceMM may differ slightly from one cell (offset correction); a
    // front wall can move the stop point (front-wall stop).
    MotionResult moveForwardOneCell(float headingTargetDeg, float distanceMM);

    // Absolute heading, shortest direction.
    MotionResult turnToHeading(float targetHeadingDeg);

    MotionResult turnLeft90();
    MotionResult turnRight90();
    MotionResult turn180();

    MotionResult alignFront();
    MotionResult alignLeft();
    MotionResult alignRight();

    // Squares the robot to a front wall with the diagonal sensors. *squared is
    // set only if the readings actually converged.
    MotionResult squareToFrontWall(bool* squared = nullptr);

    void emergencyStop();

    // The e-stop stays latched until clearEstop().
    bool isEstopLatched() const;
    void clearEstop();

    // Encoder displacement of the last move, in mm (east, north).
    void lastMoveDisplacementMM(float& eastMM, float& northMM) const {
        eastMM = m_moveEastMM;
        northMM = m_moveNorthMM;
    }

private:
    PIDController m_wheelPidL;
    PIDController m_wheelPidR;
    PIDController m_headingPid;
    PIDController m_turnPid;

    float m_moveEastMM = 0.0f;
    float m_moveNorthMM = 0.0f;

    bool checkEstopRequested();
};

extern MotionController Motion;
