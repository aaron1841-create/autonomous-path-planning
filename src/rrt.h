#ifndef RRT_H
#define RRT_H

#include "planner_common.h"

#define RRT_MAX_TIME_LIMIT_MS 5000.0

typedef enum {
    RRT_SUCCESS,
    RRT_NO_PATH,
    RRT_TIMEOUT,
    RRT_INVALID_INPUT,
    RRT_OUT_OF_MEMORY,
    RRT_TIMER_ERROR
} RrtStatus;

/*
 * RRT samples the map uniformly and scans every existing tree node to find
 * the nearest one. max_iterations counts random sample attempts, including
 * samples that fall inside obstacles. The exact goal is appended when a new
 * node is within step_size and its connecting segment is collision-free.
 * The output path must be empty on entry. time_limit_ms must be in (0, 5000].
 */
RrtStatus rrtSearch(
    const Map *map,
    double step_size,
    size_t max_iterations,
    uint64_t seed,
    double time_limit_ms,
    Path *path,
    PerformanceResult *result
);

#endif
