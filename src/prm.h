#ifndef PRM_H
#define PRM_H

#include "planner_common.h"

#define PRM_MAX_TIME_LIMIT_MS 5000.0

typedef enum {
    PRM_SUCCESS,
    PRM_NO_PATH,
    PRM_TIMEOUT,
    PRM_INVALID_INPUT,
    PRM_OUT_OF_MEMORY,
    PRM_TIMER_ERROR
} PrmStatus;

typedef struct Roadmap Roadmap;

/*
 * Builds an undirected k-nearest-neighbor roadmap from exactly sample_count
 * uniformly sampled free-space points. k must be in [1, sample_count].
 * The Map must remain alive until the roadmap is freed. Build-time measurements
 * and retained roadmap memory are returned separately.
 */
PrmStatus prmRoadmapBuild(
    const Map *map,
    size_t sample_count,
    size_t neighbor_count,
    uint64_t seed,
    double time_limit_ms,
    Roadmap **roadmap,
    PerformanceResult *result
);

/* Queries a built roadmap using Dijkstra and exact start/goal coordinates. */
PrmStatus prmRoadmapQuery(
    const Roadmap *roadmap,
    Point2D start,
    Point2D goal,
    double time_limit_ms,
    Path *path,
    PerformanceResult *result
);

/* Builds a roadmap and performs one query within one total time budget. */
PrmStatus prmSearch(
    const Map *map,
    size_t sample_count,
    size_t neighbor_count,
    uint64_t seed,
    double time_limit_ms,
    Path *path,
    PerformanceResult *result
);

size_t prmRoadmapNodeCount(const Roadmap *roadmap);
size_t prmRoadmapEdgeCount(const Roadmap *roadmap);
size_t prmRoadmapMemoryBytes(const Roadmap *roadmap);
void prmRoadmapFree(Roadmap **roadmap);

#endif
