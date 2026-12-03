#pragma once

#include <Arduino.h>
#include <VL53L0X.h>

// 5x VL53L0X: start-up, filtering and wall detection. FRONT, LEFT and RIGHT
// map the walls; the diagonals are only for squaring and stay off while
// NAV_SQUARE_TO_FRONT_WALL_ENABLED is false.

enum class TofId : uint8_t {
    FRONT = 0,
    DIAG_LEFT,
    DIAG_RIGHT,
    LEFT,
    RIGHT,
    COUNT
};

enum class WallStatus : uint8_t {
    WALL_PRESENT,
    WALL_ABSENT,
    WALL_UNKNOWN_INVALID
};

class ToFSensors {
public:
    bool begin();

    // Reads all sensors and updates the filtered distances.
    void update();

    // ---- Filtered distances ----
    uint16_t frontDistanceMM() const {
        return m_filtered[(int)TofId::FRONT];
    }

    uint16_t diagLeftDistanceMM() const {
        return m_filtered[(int)TofId::DIAG_LEFT];
    }

    uint16_t diagRightDistanceMM() const {
        return m_filtered[(int)TofId::DIAG_RIGHT];
    }

    uint16_t leftDistanceMM() const {
        return m_filtered[(int)TofId::LEFT];
    }

    uint16_t rightDistanceMM() const {
        return m_filtered[(int)TofId::RIGHT];
    }

    // ---- Wall detection ----
    WallStatus wallFront() const;
    WallStatus wallLeft() const;
    WallStatus wallRight() const;

    bool sensorOk(TofId id) const {
        return m_sensorOk[(int)id];
    }

    bool allSensorsOk() const;

    bool isHealthy(TofId id) const;
    bool allSensorsHealthy() const;

    // Last update() round was a timeout or out of range.
    bool lastReadInvalid(TofId id) const {
        return m_lastRawInvalid[(int)id];
    }

    // Raw (unfiltered) sample of the last update() round.
    uint16_t lastRawSampleMM(TofId id) const {
        return m_lastSampleMM[(int)id];
    }

    // Non-blocking raw FRONT read for use while moving; false if none ready.
    bool pollFrontMM(uint16_t& mm);

    // Clears the wall classifications; call on arriving at a new cell.
    void resetWallClassifications();

private:
    void initOneSensor(
        TofId id,
        int xshutPin,
        uint8_t address
    );

    uint16_t medianFilter(
        TofId id,
        uint16_t newSample
    );

    VL53L0X m_sensor[(int)TofId::COUNT];

    bool m_sensorOk[(int)TofId::COUNT] = {
        false, false, false, false, false
    };

    uint16_t m_filtered[(int)TofId::COUNT] = {
        0, 0, 0, 0, 0
    };

    uint16_t m_history[(int)TofId::COUNT][8];

    uint8_t m_historyIndex[(int)TofId::COUNT] = {
        0, 0, 0, 0, 0
    };

    uint32_t m_lastGoodReadMs[(int)TofId::COUNT] = {
        0, 0, 0, 0, 0
    };

    bool m_sensorFresh[(int)TofId::COUNT] = {
        false, false, false, false, false
    };

    bool m_lastRawInvalid[(int)TofId::COUNT] = {
        false, false, false, false, false
    };

    uint16_t m_lastSampleMM[(int)TofId::COUNT] = {
        0, 0, 0, 0, 0
    };

    // Wall-classification hysteresis.
    mutable int8_t m_wallVoteFront = 0;
    mutable int8_t m_wallVoteLeft = 0;
    mutable int8_t m_wallVoteRight = 0;

    mutable WallStatus m_pendingFront =
        WallStatus::WALL_UNKNOWN_INVALID;

    mutable WallStatus m_pendingLeft =
        WallStatus::WALL_UNKNOWN_INVALID;

    mutable WallStatus m_pendingRight =
        WallStatus::WALL_UNKNOWN_INVALID;

    mutable WallStatus m_lastFront =
        WallStatus::WALL_UNKNOWN_INVALID;

    mutable WallStatus m_lastLeft =
        WallStatus::WALL_UNKNOWN_INVALID;

    mutable WallStatus m_lastRight =
        WallStatus::WALL_UNKNOWN_INVALID;

    WallStatus classify(
        uint16_t distMM,
        WallStatus& lastState,
        WallStatus& pendingState,
        int8_t& vote
    ) const;

    void invalidateWall(TofId id);
};

extern ToFSensors ToF;
