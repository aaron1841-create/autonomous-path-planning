#define _POSIX_C_SOURCE 200809L

#include "astar.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

typedef struct {
    size_t nodes[4];
    double costs[4];
    size_t count;
} EndpointLinks;

typedef struct {
    const Map *map;
    unsigned int resolution;
    double cell_width;
    double cell_height;
    size_t cell_count;
    size_t start_node;
    size_t goal_node;
} SearchGraph;

static bool supportedResolution(unsigned int resolution) {
    return resolution == 50 || resolution == 100 ||
           resolution == 200 || resolution == 400;
}

static size_t gridNodeIndex(unsigned int x, unsigned int y,
                            unsigned int resolution) {
    return (size_t)y * (size_t)resolution + (size_t)x;
}

static Point2D nodePosition(const SearchGraph *graph, size_t node) {
    if (node == graph->start_node) {
        return graph->map->start;
    }
    if (node == graph->goal_node) {
        return graph->map->goal;
    }

    const unsigned int x = (unsigned int)(node % graph->resolution);
    const unsigned int y = (unsigned int)(node / graph->resolution);
    return (Point2D){
        .x = ((double)x + 0.5) * graph->cell_width,
        .y = ((double)y + 0.5) * graph->cell_height,
    };
}

static double distanceBetween(Point2D first, Point2D second) {
    return hypot(second.x - first.x, second.y - first.y);
}

static size_t accountMemory(size_t base_memory, const MinHeap *open_set) {
    if (open_set->capacity >
        (SIZE_MAX - base_memory) / sizeof(*open_set->entries)) {
        return SIZE_MAX;
    }
    return base_memory + open_set->capacity * sizeof(*open_set->entries);
}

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

static void appendEndpointLinks(const SearchGraph *graph, Point2D endpoint,
                                EndpointLinks *links,
                                PerformanceResult *result) {
    const double scaled_x = endpoint.x / graph->cell_width - 0.5;
    const double scaled_y = endpoint.y / graph->cell_height - 0.5;
    long x_indices[2] = {(long)floor(scaled_x), (long)floor(scaled_x) + 1};
    long y_indices[2] = {(long)floor(scaled_y), (long)floor(scaled_y) + 1};

    for (size_t xi = 0; xi < 2; xi++) {
        if (x_indices[xi] < 0) {
            x_indices[xi] = 0;
        } else if (x_indices[xi] >= (long)graph->resolution) {
            x_indices[xi] = (long)graph->resolution - 1;
        }
    }
    for (size_t yi = 0; yi < 2; yi++) {
        if (y_indices[yi] < 0) {
            y_indices[yi] = 0;
        } else if (y_indices[yi] >= (long)graph->resolution) {
            y_indices[yi] = (long)graph->resolution - 1;
        }
    }

    for (size_t yi = 0; yi < 2; yi++) {
        for (size_t xi = 0; xi < 2; xi++) {
            const size_t node = gridNodeIndex((unsigned int)x_indices[xi],
                                              (unsigned int)y_indices[yi],
                                              graph->resolution);
            bool duplicate = false;
            for (size_t i = 0; i < links->count; i++) {
                if (links->nodes[i] == node) {
                    duplicate = true;
                    break;
                }
            }
            if (duplicate) {
                continue;
            }

            const Point2D center = nodePosition(graph, node);
            countCollision(result);
            if (!pointInMapBounds(graph->map, center) ||
                segmentCollidesWithMap(graph->map, endpoint, center)) {
                continue;
            }
            links->nodes[links->count] = node;
            links->costs[links->count] = distanceBetween(endpoint, center);
            links->count++;
        }
    }
}

static bool pushImprovedNode(size_t from, size_t to, double edge_cost,
                             double heuristic, double *costs, size_t *parents,
                             MinHeap *open_set, size_t base_memory,
                             PerformanceResult *result) {
    const double candidate_cost = costs[from] + edge_cost;
    if (!isfinite(candidate_cost) || candidate_cost >= costs[to]) {
        return true;
    }
    const double priority = candidate_cost + heuristic;
    if (!isfinite(priority) ||
        !minHeapPush(open_set, priority, to)) {
        return false;
    }
    costs[to] = candidate_cost;
    parents[to] = from;
    const size_t current_memory = accountMemory(base_memory, open_set);
    if (current_memory > result->additional_memory_bytes) {
        result->additional_memory_bytes = current_memory;
    }
    return true;
}

static bool considerGridEdge(const SearchGraph *graph, size_t current,
                             size_t neighbor, double *costs, size_t *parents,
                             MinHeap *open_set, size_t base_memory,
                             PerformanceResult *result) {
    const Point2D start = nodePosition(graph, current);
    const Point2D end = nodePosition(graph, neighbor);
    countCollision(result);
    if (segmentCollidesWithMap(graph->map, start, end)) {
        return true;
    }
    return pushImprovedNode(current, neighbor, distanceBetween(start, end),
                            distanceBetween(end, graph->map->goal),
                            costs, parents, open_set, base_memory, result);
}

static bool reconstructPath(const SearchGraph *graph, const size_t *parents,
                            Path *path) {
    size_t count = 1;
    size_t node = graph->goal_node;
    while (node != graph->start_node) {
        if (parents[node] == SIZE_MAX || count >= graph->cell_count + 2) {
            return false;
        }
        node = parents[node];
        count++;
    }
    if (count > SIZE_MAX / sizeof(*path->points)) {
        return false;
    }

    Point2D *points = malloc(count * sizeof(*points));
    if (points == NULL) {
        return false;
    }
    node = graph->goal_node;
    for (size_t index = count; index > 0; index--) {
        points[index - 1] = nodePosition(graph, node);
        if (node == graph->start_node) {
            break;
        }
        node = parents[node];
    }
    path->points = points;
    path->count = count;
    return true;
}

AStarStatus aStarSearch(const Map *map, unsigned int resolution,
                        double time_limit_ms, Path *path,
                        PerformanceResult *result) {
    if (path == NULL || result == NULL) {
        return ASTAR_INVALID_INPUT;
    }
    path->points = NULL;
    path->count = 0;
    *result = (PerformanceResult){0};

    MonotonicTimer timer = {0};
    if (!monotonicTimerStart(&timer)) {
        return ASTAR_TIMER_ERROR;
    }

    AStarStatus status = ASTAR_INVALID_INPUT;
    SearchGraph graph = {0};
    double *costs = NULL;
    size_t *parents = NULL;
    bool *closed = NULL;
    size_t base_memory = 0;
    MinHeap open_set;
    minHeapInit(&open_set);
    bool timer_error = false;

    if (map == NULL || !supportedResolution(resolution) ||
        !isfinite(time_limit_ms) || time_limit_ms <= 0.0 ||
        time_limit_ms > ASTAR_MAX_TIME_LIMIT_MS ||
        !isfinite(map->width) || !isfinite(map->height) ||
        map->width <= 0.0 || map->height <= 0.0 ||
        (map->obstacle_count > 0 && map->obstacles == NULL) ||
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

    graph.map = map;
    graph.resolution = resolution;
    graph.cell_width = map->width / (double)resolution;
    graph.cell_height = map->height / (double)resolution;
    if (!isfinite(graph.cell_width) || !isfinite(graph.cell_height) ||
        graph.cell_width <= 0.0 || graph.cell_height <= 0.0) {
        goto cleanup;
    }
    graph.cell_count = (size_t)resolution * (size_t)resolution;
    graph.start_node = graph.cell_count;
    graph.goal_node = graph.cell_count + 1;
    if (graph.cell_count > SIZE_MAX - 2) {
        goto cleanup;
    }
    const size_t node_count = graph.cell_count + 2;
    if (node_count > SIZE_MAX / sizeof(*costs) ||
        node_count > SIZE_MAX / sizeof(*parents) ||
        node_count > SIZE_MAX / sizeof(*closed)) {
        goto cleanup;
    }
    const size_t cost_bytes = node_count * sizeof(*costs);
    const size_t parent_bytes = node_count * sizeof(*parents);
    const size_t closed_bytes = node_count * sizeof(*closed);
    if (cost_bytes > SIZE_MAX - parent_bytes ||
        cost_bytes + parent_bytes > SIZE_MAX - closed_bytes) {
        goto cleanup;
    }
    base_memory = cost_bytes + parent_bytes + closed_bytes;

    costs = malloc(cost_bytes);
    parents = malloc(parent_bytes);
    closed = calloc(node_count, sizeof(*closed));
    if (costs == NULL || parents == NULL || closed == NULL) {
        status = ASTAR_OUT_OF_MEMORY;
        goto cleanup;
    }
    for (size_t i = 0; i < node_count; i++) {
        costs[i] = INFINITY;
        parents[i] = SIZE_MAX;
    }
    result->additional_memory_bytes = base_memory;

    EndpointLinks start_links = {0};
    EndpointLinks goal_links = {0};
    appendEndpointLinks(&graph, map->start, &start_links, result);
    appendEndpointLinks(&graph, map->goal, &goal_links, result);
    if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
        status = ASTAR_TIMEOUT;
        goto cleanup;
    }
    if (timer_error) {
        status = ASTAR_TIMER_ERROR;
        goto cleanup;
    }

    costs[graph.start_node] = 0.0;
    if (!minHeapPush(&open_set, 0.0, graph.start_node)) {
        status = ASTAR_OUT_OF_MEMORY;
        goto cleanup;
    }
    result->additional_memory_bytes =
        accountMemory(base_memory, &open_set);

    while (open_set.size > 0) {
        if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
            status = ASTAR_TIMEOUT;
            goto cleanup;
        }
        if (timer_error) {
            status = ASTAR_TIMER_ERROR;
            goto cleanup;
        }

        HeapEntry entry;
        if (!minHeapPop(&open_set, &entry)) {
            status = ASTAR_TIMER_ERROR;
            goto cleanup;
        }
        const size_t current = entry.value;
        if (closed[current]) {
            continue;
        }
        closed[current] = true;
        result->explored_nodes++;

        if (current == graph.goal_node) {
            if (!reconstructPath(&graph, parents, path)) {
                status = ASTAR_OUT_OF_MEMORY;
                goto cleanup;
            }
            if (!pathLength(path, &result->path_length)) {
                status = ASTAR_INVALID_INPUT;
                goto cleanup;
            }
            if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
                status = ASTAR_TIMEOUT;
                goto cleanup;
            }
            if (timer_error) {
                status = ASTAR_TIMER_ERROR;
                goto cleanup;
            }
            result->success = true;
            status = ASTAR_SUCCESS;
            goto cleanup;
        }

        if (current == graph.start_node) {
            for (size_t i = 0; i < start_links.count; i++) {
                const size_t neighbor = start_links.nodes[i];
                if (closed[neighbor]) {
                    continue;
                }
                if (!pushImprovedNode(
                        current, neighbor, start_links.costs[i],
                        distanceBetween(nodePosition(&graph, neighbor),
                                        map->goal),
                        costs, parents, &open_set, base_memory, result)) {
                    status = ASTAR_OUT_OF_MEMORY;
                    goto cleanup;
                }
                if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
                    status = ASTAR_TIMEOUT;
                    goto cleanup;
                }
                if (timer_error) {
                    status = ASTAR_TIMER_ERROR;
                    goto cleanup;
                }
            }
            continue;
        }

        const unsigned int x = (unsigned int)(current % resolution);
        const unsigned int y = (unsigned int)(current / resolution);
        for (int dy = -1; dy <= 1; dy++) {
            for (int dx = -1; dx <= 1; dx++) {
                if (dx == 0 && dy == 0) {
                    continue;
                }
                const int next_x = (int)x + dx;
                const int next_y = (int)y + dy;
                if (next_x < 0 || next_y < 0 ||
                    next_x >= (int)resolution || next_y >= (int)resolution) {
                    continue;
                }
                const size_t neighbor =
                    gridNodeIndex((unsigned int)next_x,
                                  (unsigned int)next_y, resolution);
                if (closed[neighbor]) {
                    continue;
                }
                if (!considerGridEdge(&graph, current, neighbor, costs,
                                      parents, &open_set, base_memory, result)) {
                    status = ASTAR_OUT_OF_MEMORY;
                    goto cleanup;
                }
                if (isTimedOut(&timer, time_limit_ms, &timer_error)) {
                    status = ASTAR_TIMEOUT;
                    goto cleanup;
                }
                if (timer_error) {
                    status = ASTAR_TIMER_ERROR;
                    goto cleanup;
                }
            }
        }

        for (size_t i = 0; i < start_links.count; i++) {
            if (start_links.nodes[i] == current && !closed[graph.start_node] &&
                !pushImprovedNode(
                    current, graph.start_node, start_links.costs[i],
                    distanceBetween(map->start, map->goal), costs, parents,
                    &open_set, base_memory, result)) {
                status = ASTAR_OUT_OF_MEMORY;
                goto cleanup;
            }
        }
        for (size_t i = 0; i < goal_links.count; i++) {
            if (goal_links.nodes[i] == current && !closed[graph.goal_node] &&
                !pushImprovedNode(
                    current, graph.goal_node, goal_links.costs[i], 0.0,
                    costs, parents, &open_set, base_memory, result)) {
                status = ASTAR_OUT_OF_MEMORY;
                goto cleanup;
            }
        }
    }

    status = ASTAR_NO_PATH;

cleanup:
    if (status != ASTAR_SUCCESS) {
        freePath(path);
    }
    free(costs);
    free(parents);
    free(closed);
    minHeapFree(&open_set);
    double elapsed_ms = 0.0;
    if (!monotonicTimerElapsedMs(&timer, &elapsed_ms)) {
        result->success = false;
        status = ASTAR_TIMER_ERROR;
    } else {
        result->elapsed_ms = elapsed_ms;
    }
    return status;
}
