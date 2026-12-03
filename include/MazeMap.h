#pragma once

#include <Arduino.h>
#include "Config.h"

enum Heading : uint8_t {
    NORTH = 0,
    EAST  = 1,
    SOUTH = 2,
    WEST  = 3
};

enum WallState : uint8_t {
    WALL_UNKNOWN = 0,
    WALL_OPEN = 1,
    WALL_CLOSED = 2
};

inline Heading opposite(uint8_t d) {
    return (Heading)((d + 2) % 4);
}

inline Heading turnedRight(uint8_t d) {
    return (Heading)((d + 1) % 4);
}

inline Heading turnedLeft(uint8_t d) {
    return (Heading)((d + 3) % 4);
}

// Offsets for NORTH, EAST, SOUTH, WEST.
constexpr int HEADING_DX[4] = {0, 1, 0, -1};
constexpr int HEADING_DY[4] = {1, 0, -1, 0};

class MazeMap {
public:
    // Clears the map and sets the outer walls.
    void begin();

    bool inBounds(int x, int y) const {
        return x >= 0 && x < MAZE_WIDTH &&
               y >= 0 && y < MAZE_HEIGHT;
    }

    // CLOSED outside the maze.
    WallState getWall(int x, int y, uint8_t dir) const {
        if (!inBounds(x, y)) return WALL_CLOSED;
        return m_walls[y][x][dir];
    }

    // Returns true if the stored state changed.
    bool recordWall(int x, int y, uint8_t dir, WallState state);

    // Also records the neighbouring cell's side.
    bool recordSharedWall(
        int x,
        int y,
        uint8_t dir,
        WallState state
    );

    bool isVisited(int x, int y) const {
        if (!inBounds(x, y)) return false;
        return m_visited[y][x];
    }

    void setVisited(int x, int y) {
        if (inBounds(x, y)) {
            m_visited[y][x] = true;
        }
    }

private:
    WallState m_walls[MAZE_HEIGHT][MAZE_WIDTH][4];
    bool m_visited[MAZE_HEIGHT][MAZE_WIDTH];

    void initBoundaryWalls();
};

extern MazeMap Maze;
