#include "frontier.h"
#include <math.h>
#include "cpx.h"

// minimum distance from drone to frontier — ignore nearby frontiers
#define MIN_FRONTIER_DIST_M  0.8f

// minimum clearance from destination to any known wall
#define SAFE_RADIUS_CELLS    6      // 6 * 0.05m = 0.30m clearance around landing point to ensure safe landing
#define PATH_CLEARANCE_CELLS  4 	// 4 * 0.05m = 0.20m clearance along path to avoid flying through objects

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

// to fix the issue of the drone trying to fly through objects// returns 1 if straight line path from drone to frontier is clear
static int is_path_clear(OccupancyMap_t *map,
                          int r0, int c0,
                          int r1, int c1,
                          int clearance_cells)
{
    // Bresenham line from drone to frontier
    int dx =  abs(c1 - c0);
    int dy = -abs(r1 - r0);
    int sx = c0 < c1 ? 1 : -1;
    int sy = r0 < r1 ? 1 : -1;
    int err = dx + dy;
    int x = c0;
    int y = r0;

    while (1) {
        // check cell and surrounding clearance
        for (int dr = -clearance_cells; dr <= clearance_cells; dr++) {
            for (int dc = -clearance_cells; dc <= clearance_cells; dc++) {
                int nr = y + dr;
                int nc = x + dc;
                if (nr < 0 || nr >= MAP_SIZE) continue;
                if (nc < 0 || nc >= MAP_SIZE) continue;
                if (map->cells[nr][nc] > 0) return 0;  // occupied — path blocked
            }
        }

        if (x == c1 && y == r1) break;

        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x += sx; }
        if (e2 <= dx) { err += dx; y += sy; }
    }
    return 1;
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
            if (!is_safe_landing(map, r, c, SAFE_RADIUS_CELLS)){
                cpxPrintToConsole(LOG_TO_CRTP, "frontier failed, too close to wall");
            }
			if (!is_path_clear(map, drone_r, drone_c, r, c, PATH_CLEARANCE_CELLS)){
                cpxPrintToConsole(LOG_TO_CRTP, "frontier failed, path is not clear");
            } 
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
