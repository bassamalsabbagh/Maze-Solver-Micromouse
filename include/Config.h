#pragma once

#include <Arduino.h>

// ===== GPIO MAP =====

// ---- DRV8833 motor driver (pins crossed: A = left wheel, B = right wheel) ----
constexpr int PIN_AIN1 = 25;          // Left motor IN1
constexpr int PIN_AIN2 = 26;          // Left motor IN2
constexpr int PIN_BIN1 = 32;          // Right motor IN1
constexpr int PIN_BIN2 = 33;          // Right motor IN2

// -1 = nSLEEP not driven (the module holds it HIGH).
constexpr int PIN_MOTOR_SLEEP = -1;

// ---- Encoders ----
constexpr int PIN_ENC_L_A = 18;       // Left encoder A
constexpr int PIN_ENC_L_B = 19;       // Left encoder B
constexpr int PIN_ENC_R_A = 27;       // Right encoder A
constexpr int PIN_ENC_R_B = 14;       // Right encoder B

// ---- I2C bus ----
constexpr int PIN_I2C_SDA = 21;
constexpr int PIN_I2C_SCL = 22;
constexpr uint32_t I2C_CLOCK_HZ = 400000;

// ---- VL53L0X XSHUT pins ----
constexpr int PIN_XSHUT_FRONT      = 4;
constexpr int PIN_XSHUT_DIAG_LEFT  = 13;
constexpr int PIN_XSHUT_DIAG_RIGHT = 16;
constexpr int PIN_XSHUT_LEFT       = 17;
constexpr int PIN_XSHUT_RIGHT      = 23;

// ---- VL53L0X I2C addresses ----
constexpr uint8_t TOF_ADDR_FRONT      = 0x30;
constexpr uint8_t TOF_ADDR_DIAG_LEFT  = 0x31;
constexpr uint8_t TOF_ADDR_DIAG_RIGHT = 0x32;
constexpr uint8_t TOF_ADDR_LEFT       = 0x33;
constexpr uint8_t TOF_ADDR_RIGHT      = 0x34;


// ===== ENCODERS =====

constexpr bool ENCODER_OUTPUT_IS_OPEN_DRAIN = true;
constexpr bool ENCODER_LOGIC_LEVEL_VERIFIED_3V3_SAFE = true;

constexpr float ENCODER_CPR_MOTOR_SHAFT = 7.0f;  // pulses per motor-shaft turn
constexpr float GEARBOX_RATIO = 30.0f;

// Counts per wheel turn (4x quadrature decoding).
constexpr float ENCODER_COUNTS_PER_WHEEL_REV =
    ENCODER_CPR_MOTOR_SHAFT * GEARBOX_RATIO * 4.0f;

constexpr bool ENCODER_LEFT_INVERT  = true;
constexpr bool ENCODER_RIGHT_INVERT = false;


// ===== MECHANICS =====

// wheelcal hand push gave 35.112; x0.923 for wheel slip under power.
// TRACK_WIDTH_MM uses the same factor so turns are unchanged.
constexpr float WHEEL_DIAMETER_MM = 32.408f;
constexpr float WHEEL_CIRCUMFERENCE_MM =
    WHEEL_DIAMETER_MM * 3.14159265f;

// Per-wheel size correction from 'wheelcal' (wheel diameter / average).
constexpr float WHEEL_LEFT_DISTANCE_SCALE  = 0.99664f;
constexpr float WHEEL_RIGHT_DISTANCE_SCALE = 1.00336f;

static_assert(
    WHEEL_LEFT_DISTANCE_SCALE > 0.0f && WHEEL_RIGHT_DISTANCE_SCALE > 0.0f,
    "Wheel distance scales must be > 0."
);

constexpr float TRACK_WIDTH_MM = 71.584f;     // trackcal, scaled with the diameter
constexpr float MAZE_CELL_SIZE_MM = 180.0f;

// Sensor positions from the robot centre: forward = +Y, right = +X, 0 deg = ahead.

// ---- Front ToF ----
constexpr float TOF_FRONT_OFFSET_X_MM = 0.0f;
constexpr float TOF_FRONT_OFFSET_Y_MM = 30.0f;
constexpr float TOF_FRONT_ANGLE_DEG = 0.0f;

// ---- Diagonal-left ToF ----
constexpr float TOF_DIAG_LEFT_OFFSET_X_MM = -20.0f;
constexpr float TOF_DIAG_LEFT_OFFSET_Y_MM = 25.0f;
constexpr float TOF_DIAG_LEFT_ANGLE_DEG = -40.0f;

// ---- Diagonal-right ToF ----
constexpr float TOF_DIAG_RIGHT_OFFSET_X_MM = 20.0f;
constexpr float TOF_DIAG_RIGHT_OFFSET_Y_MM = 25.0f;
constexpr float TOF_DIAG_RIGHT_ANGLE_DEG = 40.0f;

// ---- Left ToF ----
constexpr float TOF_LEFT_OFFSET_X_MM = -30.0f;
constexpr float TOF_LEFT_OFFSET_Y_MM = 0.0f;
constexpr float TOF_LEFT_ANGLE_DEG = -90.0f;

// ---- Right ToF ----
constexpr float TOF_RIGHT_OFFSET_X_MM = 30.0f;
constexpr float TOF_RIGHT_OFFSET_Y_MM = 0.0f;
constexpr float TOF_RIGHT_ANGLE_DEG = 90.0f;


// ===== MOTORS / PWM =====

// 1 kHz: at 20 kHz the usable duty range was too narrow.
constexpr int PWM_FREQUENCY_HZ = 1000;
constexpr int PWM_RESOLUTION_BITS = 10;   // 0-1023
constexpr int PWM_MAX_DUTY = (1 << PWM_RESOLUTION_BITS) - 1;

constexpr int MOTOR_PWM_MAX = PWM_MAX_DUTY;
constexpr int MOTOR_PWM_MIN_MOVING = 240;  // lowest duty that reliably moves the robot

// ESP32 LEDC channels
constexpr int LEDC_CH_AIN1 = 0;  // Left motor
constexpr int LEDC_CH_AIN2 = 1;  // Left motor
constexpr int LEDC_CH_BIN1 = 2;  // Right motor
constexpr int LEDC_CH_BIN2 = 3;  // Right motor

constexpr bool MOTOR_LEFT_INVERT  = false;
constexpr bool MOTOR_RIGHT_INVERT = true;

// Trapezoidal motion profile limits.
constexpr float MOTION_MAX_ACCEL_MM_S2 = 1300.0f;
constexpr float MOTION_MAX_DECEL_MM_S2 = 1300.0f;


// ===== PID GAINS =====

// ---- Left wheel speed ----
constexpr float PID_WHEEL_L_KP = 2.0f;
constexpr float PID_WHEEL_L_KI = 8.0f;
constexpr float PID_WHEEL_L_KD = 0.02f;

// ---- Right wheel speed ----
constexpr float PID_WHEEL_R_KP = 2.0f;
constexpr float PID_WHEEL_R_KI = 8.0f;
constexpr float PID_WHEEL_R_KD = 0.02f;

// ---- Heading hold while driving straight ----
constexpr float PID_HEADING_KP = 3.0f;
constexpr float PID_HEADING_KI = 0.0f;
constexpr float PID_HEADING_KD = 0.25f;

// ---- Turn in place ----
constexpr float PID_TURN_KP = 3.0f;
constexpr float PID_TURN_KI = 0.0f;
constexpr float PID_TURN_KD = 0.08f;

// ---- Integral limits ----
constexpr float PID_WHEEL_INTEGRAL_LIMIT = 300.0f;
constexpr float PID_HEADING_INTEGRAL_LIMIT = 50.0f;
constexpr float PID_TURN_INTEGRAL_LIMIT = 50.0f;

// D-term low-pass filter time constant (0 = off).
constexpr float PID_DERIVATIVE_FILTER_TAU_S = 0.01f;

static_assert(
    PID_DERIVATIVE_FILTER_TAU_S >= 0.0f,
    "PID_DERIVATIVE_FILTER_TAU_S must be >= 0."
);

constexpr uint32_t CONTROL_LOOP_PERIOD_MS = 5;  // 200 Hz


// ===== MOTION TARGETS =====

// A one-cell move at 1300 mm/s^2 peaks near 480 mm/s, so higher gains nothing.
constexpr float CRUISE_SPEED_MM_S = 480.0f;

// Unused.
constexpr float TURN_ANGULAR_SPEED_DEG_S = 180.0f;

// Also: the minimum PWM floor is released 2x this before the target.
constexpr float MOVE_SETTLE_TOLERANCE_MM = 2.0f;
constexpr float TURN_SETTLE_TOLERANCE_DEG = 1.5f;

constexpr uint32_t MOVE_SETTLE_TIME_MS = 40;
constexpr uint32_t TURN_SETTLE_TIME_MS = 60;

constexpr float MOVE_SETTLE_MAX_SPEED_MM_S = 20.0f;

constexpr uint32_t ENCODER_STALL_TIMEOUT_MS = 300;
constexpr float ENCODER_STALL_MIN_TARGET_MM_S = 50.0f;
constexpr float ENCODER_STALL_MIN_PROGRESS_MM = 1.0f;


// ===== TOF WALL DETECTION =====

// Walls read 61-93 mm, openings 166+ mm.
constexpr uint16_t TOF_WALL_PRESENT_MM = 120;
constexpr uint16_t TOF_WALL_ABSENT_MM  = 150;
constexpr uint16_t TOF_MAX_VALID_MM = 2000;
constexpr uint32_t TOF_MEASUREMENT_BUDGET_US = 20000;  // 20 ms, the VL53L0X minimum

constexpr uint8_t TOF_MEDIAN_FILTER_SAMPLES = 5;
constexpr uint8_t TOF_CONFIRM_SAMPLES = 3;

static_assert(
    TOF_MEDIAN_FILTER_SAMPLES <= 8,
    "TOF_MEDIAN_FILTER_SAMPLES must be <= 8."
);

static_assert(
    TOF_MEDIAN_FILTER_SAMPLES % 2 == 1,
    "TOF_MEDIAN_FILTER_SAMPLES must be odd."
);


// ===== DIAGONAL FRONT-WALL SQUARING =====

// Rotates in place until the two diagonal readings match. Off: the diagonal
// sensors are then not started at all. Geometry unverified.
constexpr bool NAV_SQUARE_TO_FRONT_WALL_ENABLED = false;

constexpr int ALIGN_DIAG_TOLERANCE_MM = 4;        // square when |diagR - diagL| <= this
constexpr int ALIGN_DIAG_VALID_MAX_MM = 150;      // both readings must be under this
constexpr int ALIGN_DIAG_MAX_DIFF_MM = 25;        // larger difference: skip squaring
constexpr int ALIGN_DIAG_PWM = 240;               // >= MOTOR_PWM_MIN_MOVING
constexpr uint32_t ALIGN_DIAG_PULSE_MS = 15;
constexpr uint32_t ALIGN_DIAG_MAX_TIME_MS = 600;

static_assert(
    ALIGN_DIAG_PWM >= MOTOR_PWM_MIN_MOVING &&
    ALIGN_DIAG_PWM <= MOTOR_PWM_MAX,
    "ALIGN_DIAG_PWM must be between MOTOR_PWM_MIN_MOVING and MOTOR_PWM_MAX."
);


// ===== HEADING (FROM ENCODERS, NO IMU) =====

// heading (rad) = (left mm - right mm) / TRACK_WIDTH_MM, clockwise positive.
// While false, startup and 'odom' print a warning.
constexpr bool ODOMETRY_GEOMETRY_VERIFIED = true;

static_assert(
    TRACK_WIDTH_MM > 0.0f,
    "TRACK_WIDTH_MM must be > 0."
);


// ===== TOF WALL CORRECTION =====

// Applied only from stopped readings of walls that are confirmed and mapped.

// Heading error from the side-wall shift over a one-cell move.
constexpr bool TOF_SIDE_WALL_HEADING_CORRECTION_ENABLED = true;

// Offset inside the cell, folded into the next move (distance + steer).
constexpr bool TOF_WALL_POSITION_CORRECTION_ENABLED = true;

constexpr float WALL_HEADING_CORRECTION_GAIN = 0.5f;
constexpr float WALL_HEADING_CORRECTION_MAX_STEP_DEG = 2.0f;
constexpr float WALL_HEADING_MAX_PLAUSIBLE_DEG = 8.0f;
constexpr float WALL_HEADING_SIDES_AGREE_DEG = 2.0f;

constexpr float WALL_CORRECTION_MAX_GRID_ERROR_DEG = 8.0f;
constexpr float WALL_POSITION_MAX_OFFSET_MM = 40.0f;

constexpr float MOVE_DISTANCE_CORRECTION_MAX_MM = 30.0f;
constexpr float MOVE_STEER_CORRECTION_MAX_DEG = 4.0f;

// Readings with the robot centred (0 = not calibrated, correction off).
constexpr float TOF_FRONT_CENTER_READING_MM = 66.0f;
constexpr float TOF_LEFT_CENTER_READING_MM  = 95.0f;  // 2026-10-05: 95, 94, 96
constexpr float TOF_RIGHT_CENTER_READING_MM = 74.0f;  // 2026-10-05: 75, 75, 73

// Front-wall stop: a move toward a wall ends where FRONT reads
// MOVE_FRONT_WALL_STOP_MM. Two readings must agree; the stop point is locked
// for the last MOVE_FRONT_WALL_FREEZE_MM to avoid sudden braking.
constexpr bool MOVE_FRONT_WALL_STOP_ENABLED = true;
constexpr float MOVE_FRONT_WALL_STOP_MM = 54.0f;
constexpr float MOVE_FRONT_WALL_MAX_SHORTEN_MM = 100.0f;
constexpr float MOVE_FRONT_WALL_MAX_EXTEND_MM = 50.0f;
constexpr float MOVE_FRONT_WALL_AGREE_MM = 15.0f;
constexpr float MOVE_FRONT_WALL_FREEZE_MM = 30.0f;

static_assert(
    MOVE_FRONT_WALL_STOP_MM > 0.0f && MOVE_FRONT_WALL_MAX_SHORTEN_MM > 0.0f &&
    MOVE_FRONT_WALL_MAX_SHORTEN_MM < MAZE_CELL_SIZE_MM &&
    MOVE_FRONT_WALL_MAX_EXTEND_MM > 0.0f &&
    MOVE_FRONT_WALL_MAX_EXTEND_MM < MAZE_CELL_SIZE_MM / 2.0f &&
    MOVE_FRONT_WALL_FREEZE_MM >= 0.0f &&
    MOVE_FRONT_WALL_FREEZE_MM < MAZE_CELL_SIZE_MM / 2.0f,
    "Front-wall stop: shorten limit under one cell, extend and freeze limits under half a cell."
);

static_assert(
    WALL_HEADING_CORRECTION_GAIN > 0.0f && WALL_HEADING_CORRECTION_GAIN <= 1.0f,
    "WALL_HEADING_CORRECTION_GAIN must be in (0, 1]."
);

static_assert(
    MOVE_DISTANCE_CORRECTION_MAX_MM < MAZE_CELL_SIZE_MM / 2.0f &&
    MOVE_STEER_CORRECTION_MAX_DEG < 10.0f,
    "Move correction limits must stay small relative to one cell."
);


// ===== MAZE =====

constexpr int MAZE_WIDTH = 10;
constexpr int MAZE_HEIGHT = 10;

constexpr int START_X = 0;
constexpr int START_Y = 0;

constexpr int START_HEADING = 0;  // NORTH=0, EAST=1, SOUTH=2, WEST=3


// ===== SERIAL =====

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t TELEMETRY_PERIOD_MS = 100;


// ===== START BUTTON =====

// To GND with the internal pull-up: idle HIGH, pressed LOW.
constexpr int PIN_BUTTON_START = 0;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;

// Hold this long in ERROR to recover with the maze kept.
constexpr uint32_t BUTTON_LONG_PRESS_MS = 2000;


// ===== STATUS LED =====

// OFF = starting or running, solid = waiting (fast blinks = start refused),
// fast blink = error.
constexpr int PIN_STATUS_LED = 2;
constexpr uint32_t LED_ERROR_BLINK_PERIOD_MS = 150;


// ===== SAFETY =====

constexpr uint32_t SENSOR_WATCHDOG_TIMEOUT_MS = 500;

// 2S LiPo cutoff (3.2 V per cell); only with a voltage divider fitted.
constexpr float BATTERY_MIN_VOLTAGE = 6.4f;

// Serial character for the emergency stop.
constexpr char ESTOP_TRIGGER_CHAR = 'x';
