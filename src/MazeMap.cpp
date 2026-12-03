#include "MazeMap.h"

MazeMap Maze;

void MazeMap::begin() {
    for (int y = 0; y < MAZE_HEIGHT; y++) {
        for (int x = 0; x < MAZE_WIDTH; x++) {
            for (int d = 0; d < 4; d++) {
                m_walls[y][x][d] = WALL_UNKNOWN;
            }

            m_visited[y][x] = false;
        }
    }

    initBoundaryWalls();
}

void MazeMap::initBoundaryWalls() {
    for (int x = 0; x < MAZE_WIDTH; x++) {
        recordWall(x, 0, SOUTH, WALL_CLOSED);
        recordWall(x, MAZE_HEIGHT - 1, NORTH, WALL_CLOSED);
    }

    for (int y = 0; y < MAZE_HEIGHT; y++) {
        recordWall(0, y, WEST, WALL_CLOSED);
        recordWall(MAZE_WIDTH - 1, y, EAST, WALL_CLOSED);
    }
}

bool MazeMap::recordWall(int x, int y, uint8_t dir, WallState state) {
    if (!inBounds(x, y)) return false;
    if (m_walls[y][x][dir] == state) return false;

    m_walls[y][x][dir] = state;
    return true;
}

bool MazeMap::recordSharedWall(int x, int y, uint8_t dir, WallState state) {
    bool changed = recordWall(x, y, dir, state);

    int nx = x + HEADING_DX[dir];
    int ny = y + HEADING_DY[dir];

    if (inBounds(nx, ny)) {
        if (recordWall(nx, ny, opposite(dir), state)) {
            changed = true;
        }
    }

    return changed;
}