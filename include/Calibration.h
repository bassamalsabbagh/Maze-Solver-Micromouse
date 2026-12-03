#pragma once

#include <Arduino.h>

// Serial command console ('help' lists the commands).

class Calibration {

public:

    void begin();

    // Manual commands and resume are accepted only while waiting to start.
    void pollSerial(bool manualAllowed);

    // Bytes already queued when this is called are judged by the mode they
    // arrived under, not the mode after the state change.
    void markSerialInputBoundary();

    // Drops a half-typed command when a run begins.
    void invalidatePendingLine();

private:

    void handleLine(char* line, bool manualAllowed);

    char m_command[65] = {};
    uint8_t m_commandLength = 0;
    bool m_discardingCommand = false;

    // manualAllowed when the current line started.
    bool m_lineManualAllowed = false;

    // Bytes queued before the last markSerialInputBoundary().
    int m_preBoundaryBytesPending = 0;

    bool m_rawMotorActive = false;
    uint32_t m_rawMotorStartMs = 0;

    // Encoder counts saved by 'odomzero' (diagnostics only).
    bool m_odomBaselineSet = false;
    long m_odomBaseLeft = 0;
    long m_odomBaseRight = 0;

    void printHelp();
    void printTof();
    void printEncoders();
    void printOdom();
    void printTrackCal(float physicalDeg);
    void printWheelCal(float physicalMM);

    void runTurnTest(int stepDeg, int reps);
    void printMaze();
};

extern Calibration Calib;
