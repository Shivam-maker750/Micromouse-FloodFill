#ifndef MICROMOUSE_FLOOD_FILL_H
#define MICROMOUSE_FLOOD_FILL_H
#include <stdint.h>

// Independent of Arduino: x increases East, y increases North.
// Unknown interior edges are optimistically treated as open.
class FloodFill {
public:
    enum { N = 8, North = 0, East = 1, South = 2, West = 3, INF = 255 };
    struct Cell { int x, y; };

    FloodFill() { reset(); }

    static bool inside(Cell c) {
        return c.x >= 0 && c.x < N && c.y >= 0 && c.y < N;
    }
    static Cell neighbor(Cell c, int d) {
        const int dx[] = {0, 1, 0, -1};
        const int dy[] = {1, 0, -1, 0};
        if (d < 0 || d > 3) return {-1, -1};
        return {c.x + dx[d], c.y + dy[d]};
    }
    void reset() {
        for (int x=0; x<N; ++x)
            for (int y=0; y<N; ++y) {
                walls[x][y] = 0;
                costs[x][y] = INF;
            }
    }
    bool blocked(Cell c, int d) const {
        if (!inside(c) || d < 0 || d > 3 || !inside(neighbor(c,d))) return true;
        return (walls[c.x][c.y] & (1u << d)) != 0;
    }
    void setWall(Cell c, int d, bool blockedEdge=true) {
        Cell n = neighbor(c,d);
        if (!inside(c) || !inside(n) || d<0 || d>3) return;
        const uint8_t bit = uint8_t(1u << d);
        const uint8_t opposite = uint8_t(1u << ((d+2)%4));
        if (blockedEdge) {
            walls[c.x][c.y] |= bit;
            walls[n.x][n.y] |= opposite;
        } else {
            walls[c.x][c.y] &= uint8_t(~bit);
            walls[n.x][n.y] &= uint8_t(~opposite);
        }
    }
    int distance(Cell c) const {
        return inside(c) ? int(costs[c.x][c.y]) : int(INF);
    }

    // Rebuild distances from zero after EVERY new wall observation.
    // BFS visits every reachable cell at most once (64-cell queue).
    void recompute(Cell goal) {
        for (int x=0; x<N; ++x)
            for (int y=0; y<N; ++y) costs[x][y] = INF;
        if (!inside(goal)) return;
        Cell queue[N*N];
        int head=0, tail=0;
        costs[goal.x][goal.y]=0;
        queue[tail++]=goal;
        while (head<tail) {
            Cell c=queue[head++];
            for (int d=0; d<4; ++d) {
                if (blocked(c,d)) continue;
                Cell n=neighbor(c,d);
                if (costs[n.x][n.y]!=INF) continue;
                costs[n.x][n.y]=uint8_t(costs[c.x][c.y]+1);
                queue[tail++]=n;
            }
        }
    }

    // Choose a strictly decreasing cost, preferring straight ahead on ties.
    // Return -1 at the goal, if unreachable, or if costs are not initialized.
    int nextDirection(Cell c, int facing) const {
        if (!inside(c) || facing<0 || facing>3 || distance(c)==INF ||
            distance(c)==0) return -1;
        const int relative[] = {0, 3, 1, 2};
        int best=-1, bestCost=distance(c);
        for (int i=0; i<4; ++i) {
            int d=(facing+relative[i])%4;
            if (!blocked(c,d)) {
                int v=distance(neighbor(c,d));
                if (v<bestCost) { best=d; bestCost=v; }
            }
        }
        return best;
    }

private:
    uint8_t walls[N][N];
    uint8_t costs[N][N];
};
#endif
