#ifndef ASTAR_H
#define ASTAR_H

#include "planner_common.h"

#define ASTAR_MAX_TIME_LIMIT_MS 5000.0

typedef enum {
    ASTAR_SUCCESS,
    ASTAR_NO_PATH,
    ASTAR_TIMEOUT,
    ASTAR_INVALID_INPUT,
    ASTAR_OUT_OF_MEMORY,
    ASTAR_TIMER_ERROR
} AStarStatus;

/*
 * Searches an N-by-N grid of cell centers, with N in {50, 100, 200, 400}.
 * The exact map start/goal are virtual graph nodes linked to their surrounding
 * cell centers when the connecting segment is collision-free.
 * The output path must be empty on entry. time_limit_ms must be in (0, 5000].
 */
AStarStatus aStarSearch(
    const Map *map,
    unsigned int resolution,
    double time_limit_ms,
    Path *path,
    PerformanceResult *result
);

#endif
