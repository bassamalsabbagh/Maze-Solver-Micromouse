#include "EncoderManager.h"
#include "Config.h"

EncoderManager Encoders;

// ---- ISR state ----

static volatile long s_leftCount = 0;
static volatile long s_rightCount = 0;

static volatile uint8_t s_leftLastState = 0;
static volatile uint8_t s_rightLastState = 0;
static bool s_initialized = false;

// 4x quadrature table: index = (previous AB << 2) | current AB.
static const int8_t QUAD_LUT[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static void IRAM_ATTR leftEncoderISR() {
    uint8_t a = digitalRead(PIN_ENC_L_A);
    uint8_t b = digitalRead(PIN_ENC_L_B);

    uint8_t cur = (a << 1) | b;
    uint8_t idx = (s_leftLastState << 2) | cur;

    s_leftCount += QUAD_LUT[idx];
    s_leftLastState = cur;
}

static void IRAM_ATTR rightEncoderISR() {
    uint8_t a = digitalRead(PIN_ENC_R_A);
    uint8_t b = digitalRead(PIN_ENC_R_B);

    uint8_t cur = (a << 1) | b;
    uint8_t idx = (s_rightLastState << 2) | cur;

    s_rightCount += QUAD_LUT[idx];
    s_rightLastState = cur;
}

namespace {

long g_leftCountAtLastUpdate = 0;
long g_rightCountAtLastUpdate = 0;

float g_leftSpeedMMs = 0.0f;
float g_rightSpeedMMs = 0.0f;

uint32_t g_lastUpdateUs = 0;

long g_leftCountAtReset = 0;
long g_rightCountAtReset = 0;

float countsToMM(long counts) {
    float revs = counts / ENCODER_COUNTS_PER_WHEEL_REV;
    return revs * WHEEL_CIRCUMFERENCE_MM;
}

constexpr double MM_PER_COUNT =
    (double)WHEEL_CIRCUMFERENCE_MM / (double)ENCODER_COUNTS_PER_WHEEL_REV;

} // namespace

bool EncoderManager::begin() {
    s_initialized = false;
    if (!ENCODER_LOGIC_LEVEL_VERIFIED_3V3_SAFE) {
        Serial.println(F(
            "[EncoderManager] REFUSING to enable encoder inputs: "
            "ENCODER_LOGIC_LEVEL_VERIFIED_3V3_SAFE is false in Config.h. "
            "ESP32 GPIOs are not 5V-tolerant. Confirm the encoder output "
            "is 3.3V-safe before enabling encoders."
        ));
        return false;
    }

    pinMode(PIN_ENC_L_A, INPUT_PULLUP);
    pinMode(PIN_ENC_L_B, INPUT_PULLUP);
    pinMode(PIN_ENC_R_A, INPUT_PULLUP);
    pinMode(PIN_ENC_R_B, INPUT_PULLUP);

    s_leftLastState =
        (digitalRead(PIN_ENC_L_A) << 1) |
        digitalRead(PIN_ENC_L_B);

    s_rightLastState =
        (digitalRead(PIN_ENC_R_A) << 1) |
        digitalRead(PIN_ENC_R_B);

    attachInterrupt(
        digitalPinToInterrupt(PIN_ENC_L_A),
        leftEncoderISR,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(PIN_ENC_L_B),
        leftEncoderISR,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(PIN_ENC_R_A),
        rightEncoderISR,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(PIN_ENC_R_B),
        rightEncoderISR,
        CHANGE
    );

    g_lastUpdateUs = micros();
    s_initialized = true;
    return true;
}

bool EncoderManager::isInitialized() const { return s_initialized; }

long EncoderManager::getLeftCount() const {
    long c = s_leftCount;
    return ENCODER_LEFT_INVERT ? -c : c;
}

long EncoderManager::getRightCount() const {
    long c = s_rightCount;
    return ENCODER_RIGHT_INVERT ? -c : c;
}

void EncoderManager::getCounts(long& left, long& right) const {
    noInterrupts();

    left = getLeftCount();
    right = getRightCount();

    interrupts();
}

double EncoderManager::leftCountsToMM(long counts) const {
    return (double)counts * MM_PER_COUNT * (double)WHEEL_LEFT_DISTANCE_SCALE;
}

double EncoderManager::rightCountsToMM(long counts) const {
    return (double)counts * MM_PER_COUNT * (double)WHEEL_RIGHT_DISTANCE_SCALE;
}

void EncoderManager::getTravelMM(double& left, double& right) const {
    long leftCounts = 0;
    long rightCounts = 0;

    getCounts(leftCounts, rightCounts);

    left = leftCountsToMM(leftCounts);
    right = rightCountsToMM(rightCounts);
}

void EncoderManager::update() {
    uint32_t now = micros();
    uint32_t dtUs = now - g_lastUpdateUs;

    if (dtUs == 0) {
        return;
    }

    long left = getLeftCount();
    long right = getRightCount();

    float dtS = dtUs / 1000000.0f;

    float leftDeltaMM =
        countsToMM(left - g_leftCountAtLastUpdate) * WHEEL_LEFT_DISTANCE_SCALE;

    float rightDeltaMM =
        countsToMM(right - g_rightCountAtLastUpdate) * WHEEL_RIGHT_DISTANCE_SCALE;

    g_leftSpeedMMs = leftDeltaMM / dtS;
    g_rightSpeedMMs = rightDeltaMM / dtS;

    g_leftCountAtLastUpdate = left;
    g_rightCountAtLastUpdate = right;
    g_lastUpdateUs = now;
}

float EncoderManager::getLeftSpeed() const {
    return g_leftSpeedMMs;
}

float EncoderManager::getRightSpeed() const {
    return g_rightSpeedMMs;
}

float EncoderManager::getLeftRPM() const {
    return (g_leftSpeedMMs / (WHEEL_CIRCUMFERENCE_MM * WHEEL_LEFT_DISTANCE_SCALE)) * 60.0f;
}

float EncoderManager::getRightRPM() const {
    return (g_rightSpeedMMs / (WHEEL_CIRCUMFERENCE_MM * WHEEL_RIGHT_DISTANCE_SCALE)) * 60.0f;
}

void EncoderManager::resetEncoders() {
    noInterrupts();

    long left = getLeftCount();
    long right = getRightCount();

    interrupts();

    g_leftCountAtReset = left;
    g_rightCountAtReset = right;

    g_leftCountAtLastUpdate = left;
    g_rightCountAtLastUpdate = right;

    g_leftSpeedMMs = 0.0f;
    g_rightSpeedMMs = 0.0f;

    g_lastUpdateUs = micros();
}

float EncoderManager::getLeftDistanceMM() const {
    return countsToMM(
        getLeftCount() - g_leftCountAtReset
    ) * WHEEL_LEFT_DISTANCE_SCALE;
}

float EncoderManager::getRightDistanceMM() const {
    return countsToMM(
        getRightCount() - g_rightCountAtReset
    ) * WHEEL_RIGHT_DISTANCE_SCALE;
}

float EncoderManager::getDistanceMM() const {
    return (
        getLeftDistanceMM() +
        getRightDistanceMM()
    ) / 2.0f;
}
