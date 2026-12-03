#include "ToFSensors.h"
#include "Config.h"
#include <Wire.h>

ToFSensors ToF;

namespace {
struct SensorDef {
    TofId id;
    int xshutPin;
    uint8_t address;
    const char* name;
};

const SensorDef kSensorDefs[(int)TofId::COUNT] = {
    {TofId::FRONT,      PIN_XSHUT_FRONT,      TOF_ADDR_FRONT,      "FRONT"},
    {TofId::DIAG_LEFT,  PIN_XSHUT_DIAG_LEFT,  TOF_ADDR_DIAG_LEFT,  "DIAG_LEFT"},
    {TofId::DIAG_RIGHT, PIN_XSHUT_DIAG_RIGHT, TOF_ADDR_DIAG_RIGHT, "DIAG_RIGHT"},
    {TofId::LEFT,       PIN_XSHUT_LEFT,       TOF_ADDR_LEFT,       "LEFT"},
    {TofId::RIGHT,      PIN_XSHUT_RIGHT,      TOF_ADDR_RIGHT,      "RIGHT"},
};

// An I2C error shows only in last_status (or a 65535 reading).
bool commFailed(const VL53L0X& sensor, uint16_t raw) {
    return sensor.last_status != 0 || raw == 65535;
}

// Median-history filler for "no sample yet" (sorts above every real sample).
constexpr uint16_t TOF_NO_SAMPLE = 0xFFFF;
} // namespace

void ToFSensors::initOneSensor(TofId id, int xshutPin, uint8_t address) {
    int idx = (int)id;

    pinMode(xshutPin, OUTPUT);
    digitalWrite(xshutPin, HIGH);
    delay(10);

    m_sensor[idx].setTimeout(200);
    if (!m_sensor[idx].init()) {
        m_sensorOk[idx] = false;
        // Back into reset so it cannot clash at the default address.
        digitalWrite(xshutPin, LOW);
        Serial.print(F("[ToF] FAILED to init "));
        Serial.println(kSensorDefs[idx].name);
        return;
    }

    m_sensor[idx].setAddress(address);
    if (m_sensor[idx].last_status != 0) {
        m_sensorOk[idx] = false;
        digitalWrite(xshutPin, LOW);
        Serial.print(F("[ToF] FAILED to set address for "));
        Serial.println(kSensorDefs[idx].name);
        return;
    }

    if (!m_sensor[idx].setMeasurementTimingBudget(TOF_MEASUREMENT_BUDGET_US)) {
        Serial.println(F("[ToF] Invalid measurement timing budget"));
        return;
    }
    m_sensor[idx].startContinuous();

    // Fill the median history with a first real reading.
    uint16_t seed = m_sensor[idx].readRangeContinuousMillimeters();
    bool seedFailed = m_sensor[idx].timeoutOccurred() || commFailed(m_sensor[idx], seed);
    if (seedFailed || seed > TOF_MAX_VALID_MM) {
        seed = TOF_MAX_VALID_MM;
    }
    for (int j = 0; j < 8; j++) m_history[idx][j] = seed;
    m_historyIndex[idx] = 0;
    m_filtered[idx] = seed;
    m_sensorFresh[idx] = !seedFailed;
    if (!seedFailed) m_lastGoodReadMs[idx] = millis();

    m_sensorOk[idx] = true;
    if (m_sensorFresh[idx]) {
        if (id == TofId::FRONT) classify(seed, m_lastFront, m_pendingFront, m_wallVoteFront);
        if (id == TofId::LEFT) classify(seed, m_lastLeft, m_pendingLeft, m_wallVoteLeft);
        if (id == TofId::RIGHT) classify(seed, m_lastRight, m_pendingRight, m_wallVoteRight);
    }
}

bool ToFSensors::begin() {
    // All sensors share one default address: hold all in reset, then start
    // them one at a time and give each its own address.
    for (int i = 0; i < (int)TofId::COUNT; i++) {
        pinMode(kSensorDefs[i].xshutPin, OUTPUT);
        digitalWrite(kSensorDefs[i].xshutPin, LOW);
    }
    delay(10);

    // The diagonals stay in reset while squaring is off.
    bool allOk = true;
    for (int i = 0; i < (int)TofId::COUNT; i++) {
        const TofId id = kSensorDefs[i].id;
        if (!NAV_SQUARE_TO_FRONT_WALL_ENABLED &&
            (id == TofId::DIAG_LEFT || id == TofId::DIAG_RIGHT)) {
            continue;
        }
        initOneSensor(id, kSensorDefs[i].xshutPin, kSensorDefs[i].address);
        allOk = allOk && m_sensorOk[i];
    }

    return allOk;
}

uint16_t ToFSensors::medianFilter(TofId id, uint16_t newSample) {
    int idx = (int)id;
    uint8_t depth = TOF_MEDIAN_FILTER_SAMPLES;
    if (depth > 8) depth = 8;

    uint8_t slot = m_historyIndex[idx] % depth;
    m_history[idx][slot] = newSample;
    m_historyIndex[idx] = (slot + 1) % depth;

    uint16_t sorted[8];
    for (uint8_t i = 0; i < depth; i++) sorted[i] = m_history[idx][i];
    for (uint8_t i = 1; i < depth; i++) {
        uint16_t key = sorted[i];
        int8_t j = i - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = key;
    }
    return sorted[depth / 2];
}

void ToFSensors::update() {
    for (int i = 0; i < (int)TofId::COUNT; i++) {
        if (!m_sensorOk[i]) continue;

        uint16_t raw = m_sensor[i].readRangeContinuousMillimeters();
        bool timedOut = m_sensor[i].timeoutOccurred();

        if (timedOut || commFailed(m_sensor[i], raw)) {
            m_sensorFresh[i] = false;
            m_lastRawInvalid[i] = true;
            invalidateWall((TofId)i);
            continue;
        }

        // Out of range = nothing in range: clamped and classified as far.
        bool rawInvalid = raw >= TOF_MAX_VALID_MM;
        m_lastRawInvalid[i] = rawInvalid;
        uint16_t sample = rawInvalid ? TOF_MAX_VALID_MM : raw;
        m_lastSampleMM[i] = sample;

        // After a comm failure, start a fresh median history.
        if (!m_sensorFresh[i]) {
            for (uint8_t j = 0; j < 8; j++) m_history[i][j] = TOF_NO_SAMPLE;
            m_historyIndex[i] = 0;
        }
        m_sensorFresh[i] = true;
        m_lastGoodReadMs[i] = millis();

        m_filtered[i] = medianFilter((TofId)i, sample);
        if (i == (int)TofId::FRONT)
            classify(m_filtered[i], m_lastFront, m_pendingFront, m_wallVoteFront);
        if (i == (int)TofId::LEFT)
            classify(m_filtered[i], m_lastLeft, m_pendingLeft, m_wallVoteLeft);
        if (i == (int)TofId::RIGHT)
            classify(m_filtered[i], m_lastRight, m_pendingRight, m_wallVoteRight);
    }
}

bool ToFSensors::pollFrontMM(uint16_t& mm) {
    const int idx = (int)TofId::FRONT;
    if (!m_sensorOk[idx]) return false;

    VL53L0X& sensor = m_sensor[idx];

    // Only read when a measurement is ready, so this never blocks.
    const uint8_t status = sensor.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
    if (sensor.last_status != 0 || (status & 0x07) == 0) return false;

    const uint16_t raw = sensor.readRangeContinuousMillimeters();
    if (sensor.timeoutOccurred() || commFailed(sensor, raw) || raw >= TOF_MAX_VALID_MM) {
        return false;
    }

    mm = raw;
    return true;
}

void ToFSensors::invalidateWall(TofId id) {
    if (id == TofId::FRONT) {
        m_lastFront = m_pendingFront = WallStatus::WALL_UNKNOWN_INVALID;
        m_wallVoteFront = 0;
    } else if (id == TofId::LEFT) {
        m_lastLeft = m_pendingLeft = WallStatus::WALL_UNKNOWN_INVALID;
        m_wallVoteLeft = 0;
    } else if (id == TofId::RIGHT) {
        m_lastRight = m_pendingRight = WallStatus::WALL_UNKNOWN_INVALID;
        m_wallVoteRight = 0;
    }
}

WallStatus ToFSensors::classify(uint16_t distMM, WallStatus& lastState,
                               WallStatus& pendingState, int8_t& vote) const {
    WallStatus instant;
    // Filler median: too few real samples yet.
    if (distMM > TOF_MAX_VALID_MM) {
        lastState = pendingState = WallStatus::WALL_UNKNOWN_INVALID;
        vote = 0;
        return lastState;
    }

    if (distMM <= TOF_WALL_PRESENT_MM) {
        instant = WallStatus::WALL_PRESENT;
    } else if (distMM >= TOF_WALL_ABSENT_MM) {
        instant = WallStatus::WALL_ABSENT;
    } else {
        // Between the thresholds: keep the current state.
        pendingState = WallStatus::WALL_UNKNOWN_INVALID;
        vote = 0;
        return lastState;
    }

    if (instant == lastState) {
        vote = 0;
        pendingState = WallStatus::WALL_UNKNOWN_INVALID;
        return lastState;
    }

    if (instant != pendingState) {
        pendingState = instant;
        vote = 1;
    } else if (vote < (int8_t)TOF_CONFIRM_SAMPLES) {
        vote++;
    }
    if (vote >= (int8_t)TOF_CONFIRM_SAMPLES) {
        lastState = instant;
        vote = 0;
        pendingState = WallStatus::WALL_UNKNOWN_INVALID;
    }
    return lastState;
}

WallStatus ToFSensors::wallFront() const {
    if (!isHealthy(TofId::FRONT)) {
        return WallStatus::WALL_UNKNOWN_INVALID;
    }
    return m_lastFront;
}
WallStatus ToFSensors::wallLeft() const {
    if (!isHealthy(TofId::LEFT)) {
        return WallStatus::WALL_UNKNOWN_INVALID;
    }
    return m_lastLeft;
}
WallStatus ToFSensors::wallRight() const {
    if (!isHealthy(TofId::RIGHT)) {
        return WallStatus::WALL_UNKNOWN_INVALID;
    }
    return m_lastRight;
}

void ToFSensors::resetWallClassifications() {
    // Also clears the median history so old-cell samples don't carry over.
    invalidateWall(TofId::FRONT);
    invalidateWall(TofId::LEFT);
    invalidateWall(TofId::RIGHT);

    const TofId kWallSensors[] = {TofId::FRONT, TofId::LEFT, TofId::RIGHT};
    for (TofId id : kWallSensors) {
        int idx = (int)id;
        for (uint8_t j = 0; j < 8; j++) m_history[idx][j] = TOF_NO_SAMPLE;
        m_historyIndex[idx] = 0;
    }
}

bool ToFSensors::allSensorsOk() const {
    for (int i = 0; i < (int)TofId::COUNT; i++) {
        if (!m_sensorOk[i]) return false;
    }
    return true;
}

bool ToFSensors::isHealthy(TofId id) const {
    int idx = (int)id;
    if (!m_sensorOk[idx]) return false;
    return m_sensorFresh[idx] &&
           (millis() - m_lastGoodReadMs[idx]) < SENSOR_WATCHDOG_TIMEOUT_MS;
}

bool ToFSensors::allSensorsHealthy() const {
    for (int i = 0; i < (int)TofId::COUNT; i++) {
        if (!isHealthy((TofId)i)) return false;
    }
    return true;
}