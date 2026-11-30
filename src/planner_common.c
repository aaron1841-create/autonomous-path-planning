#define _POSIX_C_SOURCE 200809L

#include "planner_common.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

bool pointInRectangle(Point2D point, Rectangle rectangle) {
    return point.x >= rectangle.min_x && point.x <= rectangle.max_x &&
           point.y >= rectangle.min_y && point.y <= rectangle.max_y;
}

bool pointInMapBounds(const Map *map, Point2D point) {
    return map != NULL && isfinite(point.x) && isfinite(point.y) &&
           point.x >= 0.0 && point.x <= map->width &&
           point.y >= 0.0 && point.y <= map->height;
}

bool pointCollidesWithMap(const Map *map, Point2D point) {
    if (map == NULL || map->obstacles == NULL) {
        return false;
    }

    for (size_t i = 0; i < map->obstacle_count; i++) {
        if (pointInRectangle(point, map->obstacles[i])) {
            return true;
        }
    }
    return false;
}

static bool clipSegment(double p, double q, double *t_min, double *t_max) {
    if (p == 0.0) {
        return q >= 0.0;
    }

    const double ratio = q / p;
    if (p < 0.0) {
        if (ratio > *t_max) {
            return false;
        }
        if (ratio > *t_min) {
            *t_min = ratio;
        }
    } else {
        if (ratio < *t_min) {
            return false;
        }
        if (ratio < *t_max) {
            *t_max = ratio;
        }
    }
    return true;
}

bool segmentIntersectsRectangle(Point2D start, Point2D end, Rectangle rectangle) {
    if (!isfinite(start.x) || !isfinite(start.y) ||
        !isfinite(end.x) || !isfinite(end.y) ||
        !isfinite(rectangle.min_x) || !isfinite(rectangle.min_y) ||
        !isfinite(rectangle.max_x) || !isfinite(rectangle.max_y) ||
        rectangle.min_x > rectangle.max_x || rectangle.min_y > rectangle.max_y) {
        return false;
    }

    const double delta_x = end.x - start.x;
    const double delta_y = end.y - start.y;
    if (!isfinite(delta_x) || !isfinite(delta_y)) {
        return false;
    }
    double t_min = 0.0;
    double t_max = 1.0;

    return clipSegment(-delta_x, start.x - rectangle.min_x, &t_min, &t_max) &&
           clipSegment(delta_x, rectangle.max_x - start.x, &t_min, &t_max) &&
           clipSegment(-delta_y, start.y - rectangle.min_y, &t_min, &t_max) &&
           clipSegment(delta_y, rectangle.max_y - start.y, &t_min, &t_max);
}

bool segmentCollidesWithMap(const Map *map, Point2D start, Point2D end) {
    if (map == NULL || map->obstacles == NULL) {
        return false;
    }

    for (size_t i = 0; i < map->obstacle_count; i++) {
        if (segmentIntersectsRectangle(start, end, map->obstacles[i])) {
            return true;
        }
    }
    return false;
}

static bool readLabel(FILE *file, const char *expected) {
    char label[32];
    return fscanf(file, "%31s", label) == 1 && strcmp(label, expected) == 0;
}

static bool pointIsFreeAndInBounds(const Map *map, Point2D point) {
    return pointInMapBounds(map, point) && !pointCollidesWithMap(map, point);
}

void freeMap(Map *map) {
    if (map == NULL) {
        return;
    }
    free(map->obstacles);
    memset(map, 0, sizeof(*map));
}

bool loadMapFile(const char *path, Map *map) {
    if (path == NULL || map == NULL) {
        return false;
    }
    memset(map, 0, sizeof(*map));

    FILE *file = fopen(path, "r");
    if (file == NULL) {
        return false;
    }

    Map loaded = {0};
    char label[32];
    unsigned int version = 0;
    size_t obstacle_count = 0;
    bool valid = fscanf(file, "%31s %u", label, &version) == 2 &&
                 strcmp(label, "MAP") == 0 && version == 1 &&
                 readLabel(file, "SIZE") &&
                 fscanf(file, "%lf %lf", &loaded.width, &loaded.height) == 2 &&
                 isfinite(loaded.width) && isfinite(loaded.height) &&
                 loaded.width > 0.0 && loaded.height > 0.0 &&
                 readLabel(file, "META") &&
                 fscanf(file, "%15s %u %lf %" SCNu64, loaded.kind,
                        &loaded.target_density_percent,
                        &loaded.actual_density_percent,
                        &loaded.generation_seed) == 4 &&
                 loaded.target_density_percent <= 100 &&
                 isfinite(loaded.actual_density_percent) &&
                 loaded.actual_density_percent >= 0.0 &&
                 loaded.actual_density_percent <= 100.0 &&
                 readLabel(file, "OBSTACLES") &&
                 fscanf(file, "%zu", &obstacle_count) == 1 &&
                 obstacle_count <= SIZE_MAX / sizeof(*loaded.obstacles);
    loaded.has_metadata = valid;

    if (valid && obstacle_count > 0) {
        loaded.obstacles = calloc(obstacle_count, sizeof(*loaded.obstacles));
        valid = loaded.obstacles != NULL;
    }
    loaded.obstacle_count = valid ? obstacle_count : 0;

    for (size_t i = 0; valid && i < obstacle_count; i++) {
        Rectangle *rectangle = &loaded.obstacles[i];
        valid = readLabel(file, "RECT") &&
                fscanf(file, "%lf %lf %lf %lf", &rectangle->min_x,
                       &rectangle->min_y, &rectangle->max_x,
                       &rectangle->max_y) == 4 &&
                isfinite(rectangle->min_x) && isfinite(rectangle->min_y) &&
                isfinite(rectangle->max_x) && isfinite(rectangle->max_y) &&
                rectangle->min_x < rectangle->max_x &&
                rectangle->min_y < rectangle->max_y &&
                rectangle->min_x >= 0.0 && rectangle->min_y >= 0.0 &&
                rectangle->max_x <= loaded.width &&
                rectangle->max_y <= loaded.height;
    }

    if (valid) {
        valid = readLabel(file, "START") &&
                fscanf(file, "%lf %lf", &loaded.start.x, &loaded.start.y) == 2 &&
                readLabel(file, "GOAL") &&
                fscanf(file, "%lf %lf", &loaded.goal.x, &loaded.goal.y) == 2 &&
                isfinite(loaded.start.x) && isfinite(loaded.start.y) &&
                isfinite(loaded.goal.x) && isfinite(loaded.goal.y) &&
                pointIsFreeAndInBounds(&loaded, loaded.start) &&
                pointIsFreeAndInBounds(&loaded, loaded.goal);
    }

    if (valid) {
        valid = fscanf(file, "%31s", label) == EOF && !ferror(file);
    }
    if (fclose(file) != 0) {
        valid = false;
    }

    if (!valid) {
        freeMap(&loaded);
        return false;
    }
    *map = loaded;
    return true;
}

bool pathLength(const Path *path, double *length) {
    if (length == NULL) {
        return false;
    }
    *length = 0.0;
    if (path == NULL || (path->count > 0 && path->points == NULL)) {
        return false;
    }

    for (size_t i = 0; i < path->count; i++) {
        if (!isfinite(path->points[i].x) || !isfinite(path->points[i].y)) {
            return false;
        }
    }

    double total = 0.0;
    for (size_t i = 1; i < path->count; i++) {
        const Point2D previous = path->points[i - 1];
        const Point2D current = path->points[i];
        total += hypot(current.x - previous.x, current.y - previous.y);
        if (!isfinite(total)) {
            return false;
        }
    }
    *length = total;
    return true;
}

void freePath(Path *path) {
    if (path == NULL) {
        return;
    }
    free(path->points);
    path->points = NULL;
    path->count = 0;
}

uint32_t pcg32Next(Pcg32 *rng) {
    const uint64_t old_state = rng->state;
    rng->state = old_state * UINT64_C(6364136223846793005) + rng->increment;
    const uint32_t shifted = (uint32_t)(((old_state >> 18u) ^ old_state) >> 27u);
    const uint32_t rotation = (uint32_t)(old_state >> 59u);
    return (shifted >> rotation) | (shifted << ((uint32_t)(-rotation) & 31u));
}

void pcg32Seed(Pcg32 *rng, uint64_t seed, uint64_t stream) {
    if (rng == NULL) {
        return;
    }
    rng->state = 0;
    rng->increment = (stream << 1u) | UINT64_C(1);
    (void)pcg32Next(rng);
    rng->state += seed;
    (void)pcg32Next(rng);
}

double pcg32NextUnit(Pcg32 *rng) {
    return (double)pcg32Next(rng) / 4294967296.0;
}

void minHeapInit(MinHeap *heap) {
    if (heap == NULL) {
        return;
    }
    heap->entries = NULL;
    heap->size = 0;
    heap->capacity = 0;
    heap->next_insertion_order = 0;
}

static bool heapEntryBefore(HeapEntry left, HeapEntry right) {
    return left.priority < right.priority ||
           (left.priority == right.priority &&
            left.insertion_order < right.insertion_order);
}

static bool minHeapReserve(MinHeap *heap, size_t required_capacity) {
    if (required_capacity <= heap->capacity) {
        return true;
    }

    size_t new_capacity = heap->capacity == 0 ? 16 : heap->capacity;
    while (new_capacity < required_capacity) {
        if (new_capacity > SIZE_MAX / 2) {
            new_capacity = required_capacity;
            break;
        }
        new_capacity *= 2;
    }
    if (new_capacity > SIZE_MAX / sizeof(*heap->entries)) {
        return false;
    }

    HeapEntry *entries = realloc(heap->entries, new_capacity * sizeof(*entries));
    if (entries == NULL) {
        return false;
    }
    heap->entries = entries;
    heap->capacity = new_capacity;
    return true;
}

bool minHeapPush(MinHeap *heap, double priority, size_t value) {
    if (heap == NULL || !isfinite(priority) || heap->size == SIZE_MAX ||
        heap->next_insertion_order == UINT64_MAX ||
        !minHeapReserve(heap, heap->size + 1)) {
        return false;
    }

    size_t index = heap->size++;
    HeapEntry entry = {
        .priority = priority,
        .insertion_order = heap->next_insertion_order++,
        .value = value,
    };
    while (index > 0) {
        const size_t parent = (index - 1) / 2;
        if (!heapEntryBefore(entry, heap->entries[parent])) {
            break;
        }
        heap->entries[index] = heap->entries[parent];
        index = parent;
    }
    heap->entries[index] = entry;
    return true;
}

bool minHeapPop(MinHeap *heap, HeapEntry *entry) {
    if (heap == NULL || entry == NULL || heap->size == 0) {
        return false;
    }
    *entry = heap->entries[0];
    const HeapEntry last = heap->entries[--heap->size];
    if (heap->size == 0) {
        return true;
    }

    size_t index = 0;
    while (index <= (heap->size - 1) / 2) {
        const size_t left = index * 2 + 1;
        const size_t right = left + 1;
        if (left >= heap->size) {
            break;
        }
        size_t child = left;
        if (right < heap->size &&
            heapEntryBefore(heap->entries[right], heap->entries[left])) {
            child = right;
        }
        if (!heapEntryBefore(heap->entries[child], last)) {
            break;
        }
        heap->entries[index] = heap->entries[child];
        index = child;
    }
    heap->entries[index] = last;
    return true;
}

void minHeapFree(MinHeap *heap) {
    if (heap == NULL) {
        return;
    }
    free(heap->entries);
    minHeapInit(heap);
}

bool monotonicTimerStart(MonotonicTimer *timer) {
    if (timer == NULL) {
        return false;
    }

    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        timer->started = false;
        return false;
    }
    timer->start_seconds = (int64_t)now.tv_sec;
    timer->start_nanoseconds = (int32_t)now.tv_nsec;
    timer->started = true;
    return true;
}

bool monotonicTimerElapsedMs(const MonotonicTimer *timer, double *elapsed_ms) {
    if (timer == NULL || elapsed_ms == NULL || !timer->started) {
        return false;
    }

    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        return false;
    }
    const int64_t seconds = (int64_t)now.tv_sec - timer->start_seconds;
    const int64_t nanoseconds = (int64_t)now.tv_nsec - timer->start_nanoseconds;
    *elapsed_ms = (double)seconds * 1000.0 + (double)nanoseconds / 1000000.0;
    return *elapsed_ms >= 0.0;
}
