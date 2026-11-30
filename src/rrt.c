#define _POSIX_C_SOURCE 200809L

#include "rrt.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

typedef struct {
    Point2D point;
    size_t parent;
} RrtNode;

typedef struct {
    RrtNode *nodes;
    size_t count;
    size_t capacity;
} RrtTree;

static void countCollision(PerformanceResult *result) {
    if (result->collision_checks < UINT64_MAX) {
        result->collision_checks++;
    }
}

static bool isTimedOut(const MonotonicTimer *timer, double time_limit_ms,
                       bool *timer_error) {
    double elapsed_ms = 0.0;
    if (!monotonicTimerElapsedMs(timer, &elapsed_ms)) {
        *timer_error = true;
        return false;
    }
    return elapsed_ms >= time_limit_ms;
}

static size_t treeMemoryBytes(const RrtTree *tree) {
    if (tree->capacity > SIZE_MAX / sizeof(*tree->nodes)) {
        return SIZE_MAX;
    }
    return tree->capacity * sizeof(*tree->nodes);
}

static bool reserveTree(RrtTree *tree, size_t required_capacity) {
    if (required_capacity <= tree->capacity) {
        return true;
    }

    size_t capacity = tree->capacity == 0 ? 16 : tree->capacity;
    while (capacity < required_capacity) {
        if (capacity > SIZE_MAX / 2) {
            capacity = required_capacity;
            break;
        }
        capacity *= 2;
    }
    if (capacity > SIZE_MAX / sizeof(*tree->nodes)) {
        return false;
    }

    RrtNode *nodes = realloc(tree->nodes, capacity * sizeof(*nodes));
    if (nodes == NULL) {
        return false;
    }
    tree->nodes = nodes;
    tree->capacity = capacity;
    return true;
}

static bool appendNode(RrtTree *tree, Point2D point, size_t parent,
                       PerformanceResult *result, size_t *node_index) {
    if (tree->count == SIZE_MAX ||
        !reserveTree(tree, tree->count + 1)) {
        return false;
    }
    tree->nodes[tree->count] = (RrtNode){.point = point, .parent = parent};
    *node_index = tree->count++;
    result->explored_nodes++;
    const size_t memory = treeMemoryBytes(tree);
    if (memory > result->additional_memory_bytes) {
        result->additional_memory_bytes = memory;
    }
    return true;
}

static bool reconstructPath(const RrtTree *tree, size_t goal_node, Path *path) {
    size_t count = 0;
    size_t node = goal_node;
    while (node != SIZE_MAX) {
        if (node >= tree->count || count >= tree->count) {
            return false;
        }
        count++;
        node = tree->nodes[node].parent;
    }
    if (count > SIZE_MAX / sizeof(*path->points)) {
        return false;
    }

    Point2D *points = malloc(count * sizeof(*points));
    if (points == NULL) {
        return false;
    }
    node = goal_node;
    for (size_t index = count; index > 0; index--) {
        points[index - 1] = tree->nodes[node].point;
        node = tree->nodes[node].parent;
    }
    path->points = points;
    path->count = count;
    return true;
}

static bool findNearestNode(const RrtTree *tree, Point2D sample,
                            const MonotonicTimer *timer, double time_limit_ms,
                            bool *timer_error, size_t *nearest_index) {
    double nearest_distance = INFINITY;
    *nearest_index = 0;
    for (size_t i = 0; i < tree->count; i++) {
        const double distance = hypot(sample.x - tree->nodes[i].point.x,
                                      sample.y - tree->nodes[i].point.y);
        if (distance < nearest_distance) {
            nearest_distance = distance;
            *nearest_index = i;
        }
        if ((i & 127U) == 127U &&
            isTimedOut(timer, time_limit_ms, timer_error)) {
            return false;
        }
        if (*timer_error) {
            return false;
        }
    }
    return true;
}

RrtStatus rrtSearch(const Map *map, double step_size, size_t max_iterations,
                    uint64_t seed, double time_limit_ms, Path *path,
                    PerformanceResult *result) {
    if (path == NULL || result == NULL) {
        return RRT_INVALID_INPUT;
    }
    path->points = NULL;
    path->count = 0;
    *result = (PerformanceResult){0};

    MonotonicTimer timer = {0};
    if (!monotonicTimerStart(&timer)) {
        return RRT_TIMER_ERROR;
    }

    RrtStatus status = RRT_INVALID_INPUT;
    RrtTree tree = {0};
    Pcg32 rng = {0};
    bool timer_error = false;

    if (map == NULL || !isfinite(map->width) || !isfinite(map->height) ||
        map->width <= 0.0 || map->height <= 0.0 ||
        (map->obstacle_count > 0 && map->obstacles == NULL) ||
        !isfinite(step_size) || step_size <= 0.0 ||
        max_iterations == 0 ||
        !isfinite(time_limit_ms) || time_limit_ms <= 0.0 ||
        time_limit_ms > RRT_MAX_TIME_LIMIT_MS ||
        !pointInMapBounds(map, map->start) ||
        !pointInMapBounds(map, map->goal)) {
        goto cleanup;
    }

    countCollision(result);
    if (pointCollidesWithMap(map, map->start)) {
        goto cleanup;
    }
    countCollision(result);
    if (pointCollidesWithMap(map, map->goal)) {
        goto cleanup;
    }

    size_t root_node = 0;
    if (!appendNode(&tree, map->start, SIZE_MAX, result, &root_node)) {
        status = RRT_OUT_OF_MEMORY;
        goto cleanup;
    }
    pcg32Seed(&rng, seed, UINT64_C(0xda3e39cb94b95bdb));

    const double initial_goal_distance =
        hypot(map->goal.x - map->start.x, map->goal.y - map->start.y);
    if (initial_goal_distance <= step_size) {
        countCollision(result);
        if (!segmentCollidesWithMap(map, map->start, map->goal)) {
            size_t goal_node = 0;
            if (!appendNode(&tree, map->goal, root_node, result, &goal_node)) {
                status = RRT_OUT_OF_MEMORY;
                goto cleanup;
            }
            if (!reconstructPath(&tree, goal_node, path) ||
                !pathLength(path, &result->path_length)) {
                status = RRT_OUT_OF_MEMORY;
                goto cleanup;
            }
            if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
                status = RRT_TIMEOUT;
                goto cleanup;
            }
            if (timer_error) {
                status = RRT_TIMER_ERROR;
                goto cleanup;
            }
            result->success = true;
            status = RRT_SUCCESS;
            goto cleanup;
        }
    }

    for (size_t iteration = 0; iteration < max_iterations; iteration++) {
        if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
            status = RRT_TIMEOUT;
            goto cleanup;
        }
        if (timer_error) {
            status = RRT_TIMER_ERROR;
            goto cleanup;
        }

        const Point2D sample = {
            .x = pcg32NextUnit(&rng) * map->width,
            .y = pcg32NextUnit(&rng) * map->height,
        };
        countCollision(result);
        if (pointCollidesWithMap(map, sample)) {
            continue;
        }

        size_t nearest_index = 0;
        if (!findNearestNode(&tree, sample, &timer, time_limit_ms,
                             &timer_error, &nearest_index)) {
            status = timer_error ? RRT_TIMER_ERROR : RRT_TIMEOUT;
            goto cleanup;
        }
        const Point2D nearest = tree.nodes[nearest_index].point;
        const double delta_x = sample.x - nearest.x;
        const double delta_y = sample.y - nearest.y;
        const double sample_distance = hypot(delta_x, delta_y);
        if (!isfinite(sample_distance) || sample_distance == 0.0) {
            continue;
        }

        Point2D next = sample;
        if (sample_distance > step_size) {
            const double scale = step_size / sample_distance;
            next.x = nearest.x + delta_x * scale;
            next.y = nearest.y + delta_y * scale;
        }
        if (!pointInMapBounds(map, next)) {
            continue;
        }
        countCollision(result);
        if (segmentCollidesWithMap(map, nearest, next)) {
            continue;
        }

        size_t next_node = 0;
        if (!appendNode(&tree, next, nearest_index, result, &next_node)) {
            status = RRT_OUT_OF_MEMORY;
            goto cleanup;
        }

        const double goal_distance =
            hypot(map->goal.x - next.x, map->goal.y - next.y);
        if (goal_distance <= step_size) {
            countCollision(result);
            if (!segmentCollidesWithMap(map, next, map->goal)) {
                size_t goal_node = 0;
                if (!appendNode(&tree, map->goal, next_node, result,
                                &goal_node)) {
                    status = RRT_OUT_OF_MEMORY;
                    goto cleanup;
                }
                if (!reconstructPath(&tree, goal_node, path) ||
                    !pathLength(path, &result->path_length)) {
                    status = RRT_OUT_OF_MEMORY;
                    goto cleanup;
                }
                if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
                    status = RRT_TIMEOUT;
                    goto cleanup;
                }
                if (timer_error) {
                    status = RRT_TIMER_ERROR;
                    goto cleanup;
                }
                result->success = true;
                status = RRT_SUCCESS;
                goto cleanup;
            }
        }

        if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
            status = RRT_TIMEOUT;
            goto cleanup;
        }
        if (timer_error) {
            status = RRT_TIMER_ERROR;
            goto cleanup;
        }
    }

    status = RRT_NO_PATH;

cleanup:
    if (status != RRT_SUCCESS) {
        freePath(path);
    }
    free(tree.nodes);
    double elapsed_ms = 0.0;
    if (!monotonicTimerElapsedMs(&timer, &elapsed_ms)) {
        result->success = false;
        freePath(path);
        status = RRT_TIMER_ERROR;
    } else {
        result->elapsed_ms = elapsed_ms;
    }
    return status;
}
