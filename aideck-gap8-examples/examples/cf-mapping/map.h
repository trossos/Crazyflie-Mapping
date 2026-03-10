#pragma once
#include <stdint.h>

#define MAP_SIZE       200
#define MAP_RESOLUTION 0.05f
#define MAP_ORIGIN     100

#define CELL_MAX       100
#define CELL_MIN      -100
#define CELL_HIT       10
#define CELL_FREE      -3

typedef struct {
    int8_t cells[MAP_SIZE][MAP_SIZE];
} OccupancyMap_t;

// Dirty row tracking — set by cast_ray, cleared by send_map_delta
extern uint8_t dirty[MAP_SIZE];

void map_init(OccupancyMap_t *map);

void map_update(OccupancyMap_t *map,
                float pose_x, float pose_y, float pose_yaw,
                float *pts_x, float *pts_y, float *pts_z,
                int num_points);