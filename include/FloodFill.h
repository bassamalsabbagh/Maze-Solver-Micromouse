#pragma once

#include <Arduino.h>
#include "Config.h"
#include "MazeMap.h"

// BFS flood fill from the target cells. Only CLOSED walls block;
// unknown walls count as open while planning.
struct Cell {
    uint8_t x;
    uint8_t y;
};

static_assert(
    MAZE_WIDTH <= 255 && MAZE_HEIGHT <= 255,
    "Cell coordinates cannot represent a maze dimension > 255."
);

class FloodFill {
public:
    static constexpr int INF_DIST = 32767;  // unreachable

    void compute(const Cell* targets, uint8_t targetCount);
    int valueAt(int x, int y) const;

private:
    int m_flood[MAZE_HEIGHT][MAZE_WIDTH];
};

extern FloodFill Flood;
