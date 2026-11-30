#ifndef PLANNER_COMMON_H
#define PLANNER_COMMON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    double x;
    double y;
} Point2D;

typedef struct {
    double min_x;
    double min_y;
    double max_x;
    double max_y;
} Rectangle;

typedef struct {
    double width;
    double height;
    char kind[16];
    unsigned int target_density_percent;
    double actual_density_percent;
    uint64_t generation_seed;
    bool has_metadata;
    Rectangle *obstacles;
    size_t obstacle_count;
    Point2D start;
    Point2D goal;
} Map;

typedef struct {
    Point2D *points;
    size_t count;
} Path;

typedef struct {
    double elapsed_ms;
    double path_length;
    double roadmap_build_ms;
    double query_ms;
    uint64_t explored_nodes;
    uint64_t roadmap_nodes;
    uint64_t query_nodes;
    uint64_t collision_checks;
    size_t additional_memory_bytes;
    size_t roadmap_memory_bytes;
    size_t query_memory_bytes;
    bool success;
} PerformanceResult;

typedef struct {
    uint64_t state;
    uint64_t increment;
} Pcg32;

typedef struct {
    double priority;
    uint64_t insertion_order;
    size_t value;
} HeapEntry;

typedef struct {
    HeapEntry *entries;
    size_t size;
    size_t capacity;
    uint64_t next_insertion_order;
} MinHeap;

typedef struct {
    int64_t start_seconds;
    int32_t start_nanoseconds;
    bool started;
} MonotonicTimer;

bool pointInRectangle(Point2D point, Rectangle rectangle);
bool pointInMapBounds(const Map *map, Point2D point);
bool pointCollidesWithMap(const Map *map, Point2D point);
bool segmentIntersectsRectangle(Point2D start, Point2D end, Rectangle rectangle);
bool segmentCollidesWithMap(const Map *map, Point2D start, Point2D end);

bool loadMapFile(const char *path, Map *map);
void freeMap(Map *map);
bool pathLength(const Path *path, double *length);
void freePath(Path *path);

void pcg32Seed(Pcg32 *rng, uint64_t seed, uint64_t stream);
uint32_t pcg32Next(Pcg32 *rng);
double pcg32NextUnit(Pcg32 *rng);

void minHeapInit(MinHeap *heap);
bool minHeapPush(MinHeap *heap, double priority, size_t value);
bool minHeapPop(MinHeap *heap, HeapEntry *entry);
void minHeapFree(MinHeap *heap);

bool monotonicTimerStart(MonotonicTimer *timer);
bool monotonicTimerElapsedMs(const MonotonicTimer *timer, double *elapsed_ms);

#endif
