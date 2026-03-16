#include "frontier.h"
#include <math.h>

static int is_frontier(OccupancyMap_t *map, int r, int c)
{
    if (map->cells[r][c] >= 0) return 0;  // not free

    if (r > 0          && map->cells[r-1][c] == 0) return 1;
    if (r < MAP_SIZE-1 && map->cells[r+1][c] == 0) return 1;
    if (c > 0          && map->cells[r][c-1] == 0) return 1;
    if (c < MAP_SIZE-1 && map->cells[r][c+1] == 0) return 1;

    return 0;
}

int frontier_find(OccupancyMap_t *map,
                  float pose_x, float pose_y,
                  WaypointPacket_t *wp,
                  float hover_z)
{
    int drone_r = (int)(MAP_ORIGIN + pose_y / MAP_RESOLUTION);
    int drone_c = (int)(MAP_ORIGIN + pose_x / MAP_RESOLUTION);

    int   best_r    = -1;
    int   best_c    = -1;
    float best_dist = 1e9f;

    for (int r = 1; r < MAP_SIZE - 1; r++) {
        for (int c = 1; c < MAP_SIZE - 1; c++) {
            if (!is_frontier(map, r, c)) continue;

            float dr   = (float)(r - drone_r);
            float dc   = (float)(c - drone_c);
            float dist = dr*dr + dc*dc;

            if (dist < best_dist) {
                best_dist = dist;
                best_r    = r;
                best_c    = c;
            }
        }
    }

    if (best_r < 0) {
        wp->valid = 0;
        return 0;
    }

    wp->x     = (best_c - MAP_ORIGIN) * MAP_RESOLUTION;
    wp->y     = (best_r - MAP_ORIGIN) * MAP_RESOLUTION;
    wp->z     = hover_z;
    wp->yaw   = 0.0f;
    wp->valid = 1;
    return 1;
}