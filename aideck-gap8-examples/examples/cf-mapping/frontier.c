#include "frontier.h"
#include <math.h>

// minimum distance from drone to frontier — ignore nearby frontiers
#define MIN_FRONTIER_DIST_M  0.8f

// minimum clearance from destination to any known wall
#define SAFE_RADIUS_CELLS    6      // 6 * 0.05m = 0.30m

// ── helpers ───────────────────────────────────────────────────────────────

// a frontier is a free cell with at least one unknown neighbour
static int is_frontier(OccupancyMap_t *map, int r, int c)
{
    if (map->cells[r][c] >= 0) return 0;  // not free

    if (r > 0          && map->cells[r-1][c] == 0) return 1;
    if (r < MAP_SIZE-1 && map->cells[r+1][c] == 0) return 1;
    if (c > 0          && map->cells[r][c-1] == 0) return 1;
    if (c < MAP_SIZE-1 && map->cells[r][c+1] == 0) return 1;

    return 0;
}

// returns 1 if no occupied cell exists within safe_cells of (r,c)
static int is_safe_landing(OccupancyMap_t *map, int r, int c, int safe_cells)
{
    for (int dr = -safe_cells; dr <= safe_cells; dr++) {
        for (int dc = -safe_cells; dc <= safe_cells; dc++) {
            int nr = r + dr;
            int nc = c + dc;
            if (nr < 0 || nr >= MAP_SIZE) continue;
            if (nc < 0 || nc >= MAP_SIZE) continue;
            if (map->cells[nr][nc] > 0) return 0;  // wall too close
        }
    }
    return 1;
}

// ── frontier_find ─────────────────────────────────────────────────────────

int frontier_find(OccupancyMap_t *map,
                  float pose_x, float pose_y,
                  WaypointPacket_t *wp,
                  float hover_z)
{
    int drone_r = (int)(MAP_ORIGIN + pose_y / MAP_RESOLUTION);
    int drone_c = (int)(MAP_ORIGIN + pose_x / MAP_RESOLUTION);

    // convert minimum distance to grid cells (squared for comparison)
    float min_dist_cells = MIN_FRONTIER_DIST_M / MAP_RESOLUTION;
    float min_dist_sq    = min_dist_cells * min_dist_cells;

    int   best_r    = -1;
    int   best_c    = -1;
    float best_dist = 1e9f;

    for (int r = 1; r < MAP_SIZE - 1; r++) {
        for (int c = 1; c < MAP_SIZE - 1; c++) {

            // must be a frontier cell
            if (!is_frontier(map, r, c)) continue;

            float dr   = (float)(r - drone_r);
            float dc   = (float)(c - drone_c);
            float dist = dr*dr + dc*dc;

            // must be far enough from drone
            if (dist < min_dist_sq) continue;

            // destination must have clearance from known walls
            if (!is_safe_landing(map, r, c, SAFE_RADIUS_CELLS)) continue;

            // nearest valid frontier wins
            if (dist < best_dist) {
                best_dist = dist;
                best_r    = r;
                best_c    = c;
            }
        }
    }

    if (best_r < 0) {
        // no valid frontier found
        wp->valid = 0;
        return 0;
    }

    // convert grid cell back to world coordinates
    float fx = (best_c - MAP_ORIGIN) * MAP_RESOLUTION;
    float fy = (best_r - MAP_ORIGIN) * MAP_RESOLUTION;

    // yaw to face the frontier during travel
    float dx  = fx - pose_x;
    float dy  = fy - pose_y;
    float yaw = atan2f(dy, dx);

    wp->x       = fx;
    wp->y       = fy;
    wp->z       = hover_z;
    wp->yaw     = yaw;
    wp->valid   = 1;
    wp->do_spin = 1;

    return 1;
}


// ## Waypoint selection logic — full walkthrough

// Every `FRONTIER_INTERVAL` scans GAP8 calls `frontier_find`. Here is exactly what it does to pick where the drone goes next:

// **Step 1 — convert drone pose to grid**
// ```
// drone_r = 100 + pose_y / 0.05
// drone_c = 100 + pose_x / 0.05
// ```

// This is where the drone currently sits in the grid.

// **Step 2 — scan every cell**

// All 200×200 = 40,000 cells are checked. For each cell three questions are asked in order:
// ```
// Q1: is this cell a frontier?
//     → must be FREE (cells[r][c] < 0)
//     → must touch at least one UNKNOWN cell (cells == 0)
//     → if no → skip

// Q2: is it far enough from the drone?
//     → distance must be > MIN_FRONTIER_DIST_M (0.8m = 16 cells)
//     → if too close → skip
//     → prevents tiny moves and oscillation

// Q3: is the destination safe to land at?
//     → check every cell within SAFE_RADIUS_CELLS (6 cells = 0.30m)
//     → if any of those cells is OCCUPIED → skip
//     → prevents sending drone into a wall
// ```

// Only cells that pass all three questions are candidates.

// **Step 3 — pick the nearest candidate**
// ```
// nearest valid frontier → becomes the waypoint
// ```

// Nearest is measured as squared distance in grid cells — no sqrt needed, just comparing dr²+dc².

// **Step 4 — compute heading**
// ```
// yaw = atan2(fy - pose_y, fx - pose_x)