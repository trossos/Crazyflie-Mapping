#include "map.h"
#include <math.h>
#include <string.h>

void map_init(OccupancyMap_t *map)
{
    memset(map->cells, 0, sizeof(map->cells));
    memset(dirty, 0, MAP_SIZE);
}

static int world_to_grid(float world)
{
    return (int)(MAP_ORIGIN + world / MAP_RESOLUTION);
}

// Cast a raw you bresham from (x0,y0) to (x1,y1). If hit is 1, mark the end cell as occupied, otherwise mark it as free.
static void cast_ray(OccupancyMap_t *map,
                     int x0, int y0,
                     int x1, int y1,
                     int hit)
{
    int dx =  abs(x1 - x0);
    int dy = -abs(y1 - y0);
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (1) {
        if (x0 < 0 || x0 >= MAP_SIZE || y0 < 0 || y0 >= MAP_SIZE)
            break;

        int at_end = (x0 == x1 && y0 == y1);

        if (at_end && hit) {
            int v = map->cells[y0][x0] + CELL_HIT;
            map->cells[y0][x0] = v > CELL_MAX ? CELL_MAX : (int8_t)v;
            dirty[y0] = 1;
        } else if (!at_end) {
            int v = map->cells[y0][x0] + CELL_FREE;
            map->cells[y0][x0] = v < CELL_MIN ? CELL_MIN : (int8_t)v;
            dirty[y0] = 1;
        }

        if (at_end) break;

        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void map_update(OccupancyMap_t *map,
                float pose_x, float pose_y, float pose_yaw,
                float *pts_x, float *pts_y, float *pts_z,
                int num_points)
{
    int gx0 = world_to_grid(pose_x);
    int gy0 = world_to_grid(pose_y);
    float cos_yaw = cosf(pose_yaw);
    float sin_yaw = sinf(pose_yaw);

    for (int i = 0; i < num_points; i++) {
        if (pts_z[i] > 0.01f) continue;

        float wx = pose_x + pts_x[i] * cos_yaw - pts_y[i] * sin_yaw;
        float wy = pose_y + pts_x[i] * sin_yaw + pts_y[i] * cos_yaw;

        int gx1 = world_to_grid(wx);
        int gy1 = world_to_grid(wy);

        cast_ray(map, gx0, gy0, gx1, gy1, 1);
    }
}