#include "FloodFill.h"

FloodFill Flood;

constexpr int FloodFill::INF_DIST;

void FloodFill::compute(const Cell* targets, uint8_t targetCount) {
    for (int y = 0; y < MAZE_HEIGHT; y++) {
        for (int x = 0; x < MAZE_WIDTH; x++) {
            m_flood[y][x] = INF_DIST;
        }
    }

    static Cell queue[MAZE_WIDTH * MAZE_HEIGHT];

    int qHead = 0;
    int qTail = 0;

    // Targets start at distance 0.
    for (uint8_t i = 0; i < targetCount; i++) {
        int tx = targets[i].x;
        int ty = targets[i].y;

        if (!Maze.inBounds(tx, ty) || m_flood[ty][tx] == 0) {
            continue;
        }

        m_flood[ty][tx] = 0;
        queue[qTail++] = targets[i];
    }

    while (qHead < qTail) {
        Cell c = queue[qHead++];
        int dist = m_flood[c.y][c.x];

        for (int d = 0; d < 4; d++) {
            if (Maze.getWall(c.x, c.y, d) == WALL_CLOSED) {
                continue;
            }

            int nx = c.x + HEADING_DX[d];
            int ny = c.y + HEADING_DY[d];

            if (!Maze.inBounds(nx, ny)) {
                continue;
            }

            if (m_flood[ny][nx] > dist + 1) {
                m_flood[ny][nx] = dist + 1;

                if (qTail < MAZE_WIDTH * MAZE_HEIGHT) {
                    queue[qTail++] = {
                        (uint8_t)nx,
                        (uint8_t)ny
                    };
                }
            }
        }
    }
}

int FloodFill::valueAt(int x, int y) const {
    if (!Maze.inBounds(x, y)) {
        return INF_DIST;
    }

    return m_flood[y][x];
}
