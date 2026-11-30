#define _POSIX_C_SOURCE 200809L

#include "prm.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    size_t node;
    double length;
} RoadmapEdge;

typedef struct {
    Point2D point;
    RoadmapEdge *edges;
    size_t edge_count;
    size_t edge_capacity;
} RoadmapNode;

typedef struct {
    size_t first;
    size_t second;
} CandidateEdge;

typedef struct {
    size_t *nodes;
    double *lengths;
    size_t count;
    size_t capacity;
} EndpointConnections;

struct Roadmap {
    const Map *map;
    RoadmapNode *nodes;
    size_t node_count;
    size_t neighbor_count;
    size_t edge_count;
    size_t memory_bytes;
};

static void countCollision(PerformanceResult *result) {
    if (result->collision_checks < UINT64_MAX) {
        result->collision_checks++;
    }
}

static bool timerExpired(const MonotonicTimer *timer, double limit_ms,
                         bool *timer_error) {
    double elapsed_ms = 0.0;
    if (!monotonicTimerElapsedMs(timer, &elapsed_ms)) {
        *timer_error = true;
        return false;
    }
    return elapsed_ms >= limit_ms;
}

static double pointDistance(Point2D first, Point2D second) {
    return hypot(second.x - first.x, second.y - first.y);
}

static bool validateMap(const Map *map) {
    if (map == NULL || !isfinite(map->width) || !isfinite(map->height) ||
        map->width <= 0.0 || map->height <= 0.0 ||
        (map->obstacle_count > 0 && map->obstacles == NULL) ||
        !pointInMapBounds(map, map->start) ||
        !pointInMapBounds(map, map->goal)) {
        return false;
    }
    for (size_t i = 0; i < map->obstacle_count; i++) {
        const Rectangle rectangle = map->obstacles[i];
        if (!isfinite(rectangle.min_x) || !isfinite(rectangle.min_y) ||
            !isfinite(rectangle.max_x) || !isfinite(rectangle.max_y) ||
            rectangle.min_x >= rectangle.max_x ||
            rectangle.min_y >= rectangle.max_y ||
            rectangle.min_x < 0.0 || rectangle.min_y < 0.0 ||
            rectangle.max_x > map->width || rectangle.max_y > map->height) {
            return false;
        }
    }
    return true;
}

static size_t addMemory(size_t first, size_t second) {
    return second > SIZE_MAX - first ? SIZE_MAX : first + second;
}

static size_t roadmapMemory(const Roadmap *roadmap) {
    size_t bytes = sizeof(*roadmap);
    if (roadmap->node_count > SIZE_MAX / sizeof(*roadmap->nodes)) {
        return SIZE_MAX;
    }
    bytes = addMemory(bytes, roadmap->node_count * sizeof(*roadmap->nodes));
    for (size_t i = 0; i < roadmap->node_count; i++) {
        if (roadmap->nodes[i].edge_capacity >
            SIZE_MAX / sizeof(*roadmap->nodes[i].edges)) {
            return SIZE_MAX;
        }
        bytes = addMemory(
            bytes, roadmap->nodes[i].edge_capacity *
                       sizeof(*roadmap->nodes[i].edges));
    }
    return bytes;
}

static void updatePeakMemory(PerformanceResult *result, size_t bytes) {
    if (bytes > result->additional_memory_bytes) {
        result->additional_memory_bytes = bytes;
    }
}

static int compareCandidateEdges(const void *left_pointer,
                                 const void *right_pointer) {
    const CandidateEdge *left = left_pointer;
    const CandidateEdge *right = right_pointer;
    if (left->first < right->first) {
        return -1;
    }
    if (left->first > right->first) {
        return 1;
    }
    if (left->second < right->second) {
        return -1;
    }
    if (left->second > right->second) {
        return 1;
    }
    return 0;
}

static bool reserveNodeEdges(RoadmapNode *node, size_t required_count) {
    if (required_count <= node->edge_capacity) {
        return true;
    }
    size_t capacity = node->edge_capacity == 0 ? 4 : node->edge_capacity;
    while (capacity < required_count) {
        if (capacity > SIZE_MAX / 2) {
            capacity = required_count;
            break;
        }
        capacity *= 2;
    }
    if (capacity > SIZE_MAX / sizeof(*node->edges)) {
        return false;
    }
    RoadmapEdge *edges =
        realloc(node->edges, capacity * sizeof(*node->edges));
    if (edges == NULL) {
        return false;
    }
    node->edges = edges;
    node->edge_capacity = capacity;
    return true;
}

static bool appendUndirectedEdge(Roadmap *roadmap, size_t first, size_t second,
                                double length) {
    RoadmapNode *left = &roadmap->nodes[first];
    RoadmapNode *right = &roadmap->nodes[second];
    if (!reserveNodeEdges(left, left->edge_count + 1) ||
        !reserveNodeEdges(right, right->edge_count + 1)) {
        return false;
    }
    left->edges[left->edge_count++] =
        (RoadmapEdge){.node = second, .length = length};
    right->edges[right->edge_count++] =
        (RoadmapEdge){.node = first, .length = length};
    roadmap->edge_count++;
    return true;
}

static bool findKNearest(const Roadmap *roadmap, Point2D point, size_t k,
                         size_t *nearest, double *distances,
                         size_t excluded_node,
                         const MonotonicTimer *timer, double time_limit_ms,
                         bool *timer_error) {
    size_t count = 0;
    for (size_t node = 0; node < roadmap->node_count; node++) {
        if (node == excluded_node) {
            continue;
        }
        const double distance =
            pointDistance(point, roadmap->nodes[node].point);
        size_t position = 0;
        while (position < count &&
               (distances[position] < distance ||
                (distances[position] == distance &&
                 nearest[position] < node))) {
            position++;
        }
        if (position >= k) {
            continue;
        }
        const size_t new_count = count < k ? count + 1 : k;
        for (size_t index = new_count; index > position + 1; index--) {
            nearest[index - 1] = nearest[index - 2];
            distances[index - 1] = distances[index - 2];
        }
        nearest[position] = node;
        distances[position] = distance;
        count = new_count;

        if ((node & 127U) == 127U &&
            timerExpired(timer, time_limit_ms, timer_error)) {
            return false;
        }
        if (*timer_error) {
            return false;
        }
    }
    return true;
}

static bool gatherEndpointConnections(
    const Roadmap *roadmap, Point2D endpoint, size_t k,
    EndpointConnections *connections, const MonotonicTimer *timer,
    double time_limit_ms, size_t other_connections_bytes,
    PerformanceResult *result, bool *timer_error) {
    size_t candidate_bytes = 0;
    if (k > SIZE_MAX / sizeof(*connections->nodes) ||
        k > SIZE_MAX / (sizeof(*connections->nodes) +
                        sizeof(*connections->lengths))) {
        return false;
    }
    candidate_bytes = k * (sizeof(*connections->nodes) +
                           sizeof(*connections->lengths));
    connections->nodes = malloc(k * sizeof(*connections->nodes));
    connections->lengths = malloc(k * sizeof(*connections->lengths));
    size_t *nearest = malloc(k * sizeof(*nearest));
    double *distances = malloc(k * sizeof(*distances));
    if (connections->nodes == NULL || connections->lengths == NULL ||
        nearest == NULL || distances == NULL) {
        free(nearest);
        free(distances);
        return false;
    }
    connections->capacity = k;
    const size_t temporary_bytes = candidate_bytes +
                                   k * (sizeof(*nearest) +
                                        sizeof(*distances));
    updatePeakMemory(
        result,
        addMemory(roadmap->memory_bytes,
                  addMemory(other_connections_bytes, temporary_bytes)));

    size_t count = 0;
    for (size_t node = 0; node < roadmap->node_count; node++) {
        const double distance =
            pointDistance(endpoint, roadmap->nodes[node].point);
        size_t position = 0;
        while (position < count &&
               (distances[position] < distance ||
                (distances[position] == distance &&
                 nearest[position] < node))) {
            position++;
            if ((position & 127U) == 0 &&
                timerExpired(timer, time_limit_ms, timer_error)) {
                return false;
            }
            if (*timer_error) {
                return false;
            }
        }
        if (position < k) {
            const size_t new_count = count < k ? count + 1 : k;
            for (size_t index = new_count; index > position + 1; index--) {
                nearest[index - 1] = nearest[index - 2];
                distances[index - 1] = distances[index - 2];
            }
            nearest[position] = node;
            distances[position] = distance;
            count = new_count;
        }
        if ((node & 127U) == 127U &&
            timerExpired(timer, time_limit_ms, timer_error)) {
            free(nearest);
            free(distances);
            return false;
        }
        if (*timer_error) {
            free(nearest);
            free(distances);
            return false;
        }
    }

    for (size_t i = 0; i < count; i++) {
        if (timerExpired(timer, time_limit_ms, timer_error)) {
            free(nearest);
            free(distances);
            return false;
        }
        if (*timer_error) {
            free(nearest);
            free(distances);
            return false;
        }
        countCollision(result);
        if (segmentCollidesWithMap(roadmap->map, endpoint,
                                    roadmap->nodes[nearest[i]].point)) {
            continue;
        }
        connections->nodes[connections->count] = nearest[i];
        connections->lengths[connections->count] = distances[i];
        connections->count++;
    }
    free(nearest);
    free(distances);
    return true;
}

static void freeConnections(EndpointConnections *connections) {
    free(connections->nodes);
    free(connections->lengths);
    connections->nodes = NULL;
    connections->lengths = NULL;
    connections->count = 0;
    connections->capacity = 0;
}

static bool relaxNode(size_t from, size_t to, double edge_length,
                      double *distances, size_t *parents, MinHeap *queue,
                      const Roadmap *roadmap, size_t query_base_memory,
                      PerformanceResult *result) {
    const double candidate = distances[from] + edge_length;
    if (!isfinite(candidate) || candidate >= distances[to]) {
        return true;
    }
    if (!minHeapPush(queue, candidate, to)) {
        return false;
    }
    distances[to] = candidate;
    parents[to] = from;
    const size_t heap_bytes =
        queue->capacity > SIZE_MAX / sizeof(*queue->entries)
            ? SIZE_MAX
            : queue->capacity * sizeof(*queue->entries);
    updatePeakMemory(
        result,
        addMemory(roadmap->memory_bytes,
                  addMemory(query_base_memory, heap_bytes)));
    return true;
}

static bool restorePath(const Roadmap *roadmap, Point2D start, Point2D goal,
                        const size_t *parents, size_t start_node,
                        size_t goal_node, Path *path) {
    size_t count = 1;
    size_t node = goal_node;
    while (node != start_node) {
        if (node >= roadmap->node_count + 2 ||
            parents[node] == SIZE_MAX || count >= roadmap->node_count + 2) {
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
    node = goal_node;
    for (size_t index = count; index > 0; index--) {
        if (node == start_node) {
            points[index - 1] = start;
        } else if (node == goal_node) {
            points[index - 1] = goal;
        } else {
            points[index - 1] = roadmap->nodes[node].point;
        }
        if (node == start_node) {
            break;
        }
        node = parents[node];
    }
    path->points = points;
    path->count = count;
    return true;
}

PrmStatus prmRoadmapBuild(const Map *map, size_t sample_count,
                          size_t neighbor_count, uint64_t seed,
                          double time_limit_ms, Roadmap **roadmap_output,
                          PerformanceResult *result) {
    if (roadmap_output == NULL || result == NULL) {
        return PRM_INVALID_INPUT;
    }
    *roadmap_output = NULL;
    *result = (PerformanceResult){0};
    MonotonicTimer timer = {0};
    if (!monotonicTimerStart(&timer)) {
        return PRM_TIMER_ERROR;
    }

    PrmStatus status = PRM_INVALID_INPUT;
    Roadmap *roadmap = NULL;
    size_t *neighbors = NULL;
    double *neighbor_distances = NULL;
    CandidateEdge *candidates = NULL;
    bool timer_error = false;

    if (!validateMap(map) || sample_count == 0 || neighbor_count == 0 ||
        neighbor_count > sample_count ||
        sample_count > SIZE_MAX - 2 ||
        sample_count > SIZE_MAX / sizeof(RoadmapNode) ||
        neighbor_count > SIZE_MAX / sample_count ||
        sample_count * neighbor_count >
            SIZE_MAX / (sizeof(*neighbors) + sizeof(*neighbor_distances) +
                        sizeof(*candidates)) ||
        !isfinite(time_limit_ms) || time_limit_ms <= 0.0 ||
        time_limit_ms > PRM_MAX_TIME_LIMIT_MS) {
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

    roadmap = calloc(1, sizeof(*roadmap));
    if (roadmap == NULL) {
        status = PRM_OUT_OF_MEMORY;
        goto cleanup;
    }
    roadmap->map = map;
    roadmap->node_count = sample_count;
    roadmap->neighbor_count = neighbor_count;
    roadmap->nodes = calloc(sample_count, sizeof(*roadmap->nodes));
    neighbors = malloc(sample_count * neighbor_count * sizeof(*neighbors));
    neighbor_distances =
        malloc(sample_count * neighbor_count * sizeof(*neighbor_distances));
    if (roadmap->nodes == NULL || neighbors == NULL ||
        neighbor_distances == NULL) {
        status = PRM_OUT_OF_MEMORY;
        goto cleanup;
    }
    candidates =
        malloc(sample_count * neighbor_count * sizeof(*candidates));
    if (candidates == NULL) {
        status = PRM_OUT_OF_MEMORY;
        goto cleanup;
    }
    const size_t workspace_bytes =
        sample_count * neighbor_count *
        (sizeof(*neighbors) + sizeof(*neighbor_distances) +
         sizeof(*candidates));
    updatePeakMemory(
        result,
        addMemory(sizeof(*roadmap) + sample_count * sizeof(*roadmap->nodes),
                  workspace_bytes));

    Pcg32 rng = {0};
    pcg32Seed(&rng, seed, UINT64_C(0x853c49e6748fea9b));
    for (size_t i = 0; i < sample_count; i++) {
        if ((i & 31U) == 0 &&
            timerExpired(&timer, time_limit_ms, &timer_error)) {
            status = PRM_TIMEOUT;
            goto cleanup;
        }
        if (timer_error) {
            status = PRM_TIMER_ERROR;
            goto cleanup;
        }
        Point2D sample;
        do {
            sample.x = pcg32NextUnit(&rng) * map->width;
            sample.y = pcg32NextUnit(&rng) * map->height;
            countCollision(result);
            if (!pointInMapBounds(map, sample)) {
                continue;
            }
            if (!pointCollidesWithMap(map, sample)) {
                break;
            }
            if (timerExpired(&timer, time_limit_ms, &timer_error)) {
                status = PRM_TIMEOUT;
                goto cleanup;
            }
            if (timer_error) {
                status = PRM_TIMER_ERROR;
                goto cleanup;
            }
        } while (true);
        roadmap->nodes[i].point = sample;
    }

    for (size_t i = 0; i < sample_count; i++) {
        size_t *row_nodes = &neighbors[i * neighbor_count];
        double *row_distances = &neighbor_distances[i * neighbor_count];
        if (!findKNearest(roadmap, roadmap->nodes[i].point, neighbor_count,
                          row_nodes, row_distances, i, &timer, time_limit_ms,
                          &timer_error)) {
            status = timer_error ? PRM_TIMER_ERROR : PRM_TIMEOUT;
            goto cleanup;
        }
        if (timerExpired(&timer, time_limit_ms, &timer_error)) {
            status = PRM_TIMEOUT;
            goto cleanup;
        }
        if (timer_error) {
            status = PRM_TIMER_ERROR;
            goto cleanup;
        }
    }

    size_t candidate_count = 0;
    for (size_t i = 0; i < sample_count; i++) {
        const size_t *row_nodes = &neighbors[i * neighbor_count];
        for (size_t j = 0; j < neighbor_count; j++) {
            if (row_nodes[j] == i) {
                continue;
            }
            const size_t first = i < row_nodes[j] ? i : row_nodes[j];
            const size_t second = i < row_nodes[j] ? row_nodes[j] : i;
            candidates[candidate_count++] =
                (CandidateEdge){.first = first, .second = second};
            if ((candidate_count & 127U) == 0 &&
                timerExpired(&timer, time_limit_ms, &timer_error)) {
                status = PRM_TIMEOUT;
                goto cleanup;
            }
            if (timer_error) {
                status = PRM_TIMER_ERROR;
                goto cleanup;
            }
        }
    }
    qsort(candidates, candidate_count, sizeof(*candidates),
          compareCandidateEdges);
    if (timerExpired(&timer, time_limit_ms, &timer_error)) {
        status = PRM_TIMEOUT;
        goto cleanup;
    }
    if (timer_error) {
        status = PRM_TIMER_ERROR;
        goto cleanup;
    }

    for (size_t i = 0; i < candidate_count; i++) {
        if (i > 0 && candidates[i].first == candidates[i - 1].first &&
            candidates[i].second == candidates[i - 1].second) {
            continue;
        }
        if ((i & 127U) == 0 &&
            timerExpired(&timer, time_limit_ms, &timer_error)) {
            status = PRM_TIMEOUT;
            goto cleanup;
        }
        if (timer_error) {
            status = PRM_TIMER_ERROR;
            goto cleanup;
        }
        const size_t first = candidates[i].first;
        const size_t second = candidates[i].second;
        countCollision(result);
        if (segmentCollidesWithMap(map, roadmap->nodes[first].point,
                                   roadmap->nodes[second].point)) {
            continue;
        }
        const double length =
            pointDistance(roadmap->nodes[first].point,
                          roadmap->nodes[second].point);
        if (!appendUndirectedEdge(roadmap, first, second, length)) {
            status = PRM_OUT_OF_MEMORY;
            goto cleanup;
        }
    }

    roadmap->memory_bytes = roadmapMemory(roadmap);
    result->roadmap_memory_bytes = roadmap->memory_bytes;
    updatePeakMemory(result,
                     addMemory(roadmap->memory_bytes, workspace_bytes));
    result->roadmap_nodes = (uint64_t)sample_count;
    result->explored_nodes = (uint64_t)sample_count;
    if (result->additional_memory_bytes < roadmap->memory_bytes) {
        result->additional_memory_bytes = roadmap->memory_bytes;
    }
    result->success = true;
    status = PRM_SUCCESS;

cleanup:
    free(neighbors);
    free(neighbor_distances);
    free(candidates);
    if (status != PRM_SUCCESS) {
        if (roadmap != NULL) {
            for (size_t i = 0; i < roadmap->node_count; i++) {
                free(roadmap->nodes == NULL ? NULL : roadmap->nodes[i].edges);
            }
            free(roadmap->nodes);
            free(roadmap);
        }
    } else {
        *roadmap_output = roadmap;
    }
    double elapsed_ms = 0.0;
    if (!monotonicTimerElapsedMs(&timer, &elapsed_ms)) {
        if (*roadmap_output != NULL) {
            prmRoadmapFree(roadmap_output);
        }
        result->success = false;
        status = PRM_TIMER_ERROR;
    } else {
        result->elapsed_ms = elapsed_ms;
        result->roadmap_build_ms = elapsed_ms;
        if (elapsed_ms >= time_limit_ms) {
            if (*roadmap_output != NULL) {
                prmRoadmapFree(roadmap_output);
            }
            result->success = false;
            status = PRM_TIMEOUT;
        }
    }
    return status;
}

PrmStatus prmRoadmapQuery(const Roadmap *roadmap, Point2D start, Point2D goal,
                          double time_limit_ms, Path *path,
                          PerformanceResult *result) {
    if (path == NULL || result == NULL) {
        return PRM_INVALID_INPUT;
    }
    path->points = NULL;
    path->count = 0;
    *result = (PerformanceResult){0};

    MonotonicTimer timer = {0};
    if (!monotonicTimerStart(&timer)) {
        return PRM_TIMER_ERROR;
    }
    PrmStatus status = PRM_INVALID_INPUT;
    double *distances = NULL;
    size_t *parents = NULL;
    bool *closed = NULL;
    MinHeap queue;
    minHeapInit(&queue);
    EndpointConnections start_connections = {0};
    EndpointConnections goal_connections = {0};
    bool timer_error = false;

    if (roadmap == NULL || roadmap->map == NULL || roadmap->node_count == 0 ||
        !pointInMapBounds(roadmap->map, start) ||
        !pointInMapBounds(roadmap->map, goal) ||
        !isfinite(time_limit_ms) || time_limit_ms <= 0.0 ||
        time_limit_ms > PRM_MAX_TIME_LIMIT_MS) {
        goto cleanup;
    }
    result->roadmap_nodes = (uint64_t)roadmap->node_count;
    countCollision(result);
    if (pointCollidesWithMap(roadmap->map, start)) {
        goto cleanup;
    }
    countCollision(result);
    if (pointCollidesWithMap(roadmap->map, goal)) {
        goto cleanup;
    }

    const size_t node_count = roadmap->node_count + 2;
    const size_t start_node = roadmap->node_count;
    const size_t goal_node = start_node + 1;
    if (node_count > SIZE_MAX / sizeof(*distances) ||
        node_count > SIZE_MAX / sizeof(*parents) ||
        node_count >
            SIZE_MAX / (sizeof(*distances) + sizeof(*parents) +
                        sizeof(*closed))) {
        goto cleanup;
    }
    distances = malloc(node_count * sizeof(*distances));
    parents = malloc(node_count * sizeof(*parents));
    closed = calloc(node_count, sizeof(*closed));
    if (distances == NULL || parents == NULL || closed == NULL) {
        status = PRM_OUT_OF_MEMORY;
        goto cleanup;
    }
    result->roadmap_memory_bytes = roadmap->memory_bytes;

    if (!gatherEndpointConnections(
            roadmap, start, roadmap->neighbor_count, &start_connections,
            &timer, time_limit_ms, 0, result, &timer_error) ||
        timer_error) {
        status = timer_error ? PRM_TIMER_ERROR : PRM_OUT_OF_MEMORY;
        if (!timer_error) {
            double elapsed = 0.0;
            status = monotonicTimerElapsedMs(&timer, &elapsed) &&
                             elapsed >= time_limit_ms
                         ? PRM_TIMEOUT
                         : PRM_OUT_OF_MEMORY;
        }
        goto cleanup;
    }
    const size_t start_connections_bytes =
        start_connections.capacity *
        (sizeof(*start_connections.nodes) +
         sizeof(*start_connections.lengths));
    if (!gatherEndpointConnections(
            roadmap, goal, roadmap->neighbor_count, &goal_connections,
            &timer, time_limit_ms, start_connections_bytes, result,
            &timer_error) ||
        timer_error) {
        status = timer_error ? PRM_TIMER_ERROR : PRM_OUT_OF_MEMORY;
        if (!timer_error) {
            double elapsed = 0.0;
            status = monotonicTimerElapsedMs(&timer, &elapsed) &&
                             elapsed >= time_limit_ms
                         ? PRM_TIMEOUT
                         : PRM_OUT_OF_MEMORY;
        }
        goto cleanup;
    }

    const size_t goal_connections_bytes =
        goal_connections.capacity *
        (sizeof(*goal_connections.nodes) +
         sizeof(*goal_connections.lengths));
    const size_t query_base_memory =
        addMemory(
            node_count *
                (sizeof(*distances) + sizeof(*parents) + sizeof(*closed)),
            addMemory(start_connections_bytes, goal_connections_bytes));
    updatePeakMemory(result,
                     addMemory(roadmap->memory_bytes, query_base_memory));

    for (size_t i = 0; i < node_count; i++) {
        distances[i] = INFINITY;
        parents[i] = SIZE_MAX;
    }
    distances[start_node] = 0.0;
    if (!minHeapPush(&queue, 0.0, start_node)) {
        status = PRM_OUT_OF_MEMORY;
        goto cleanup;
    }

    while (queue.size > 0) {
        if (timerExpired(&timer, time_limit_ms, &timer_error)) {
            status = PRM_TIMEOUT;
            goto cleanup;
        }
        if (timer_error) {
            status = PRM_TIMER_ERROR;
            goto cleanup;
        }
        HeapEntry entry;
        if (!minHeapPop(&queue, &entry)) {
            status = PRM_TIMER_ERROR;
            goto cleanup;
        }
        const size_t current = entry.value;
        if (closed[current]) {
            continue;
        }
        closed[current] = true;
        if (result->explored_nodes < UINT64_MAX) {
            result->explored_nodes++;
        }
        if (result->query_nodes < UINT64_MAX) {
            result->query_nodes++;
        }
        if (current == goal_node) {
            if (!restorePath(roadmap, start, goal, parents, start_node,
                             goal_node, path)) {
                status = PRM_OUT_OF_MEMORY;
                goto cleanup;
            }
            if (!pathLength(path, &result->path_length)) {
                status = PRM_INVALID_INPUT;
                goto cleanup;
            }
            updatePeakMemory(
                result,
                addMemory(roadmap->memory_bytes,
                          addMemory(query_base_memory,
                                    path->count * sizeof(*path->points))));
            if (timerExpired(&timer, time_limit_ms, &timer_error)) {
                status = PRM_TIMEOUT;
                goto cleanup;
            }
            if (timer_error) {
                status = PRM_TIMER_ERROR;
                goto cleanup;
            }
            result->success = true;
            status = PRM_SUCCESS;
            goto cleanup;
        }

        if (current == start_node) {
            for (size_t i = 0; i < start_connections.count; i++) {
                if (!closed[start_connections.nodes[i]] &&
                    !relaxNode(current, start_connections.nodes[i],
                               start_connections.lengths[i], distances,
                               parents, &queue, roadmap, query_base_memory,
                               result)) {
                    status = PRM_OUT_OF_MEMORY;
                    goto cleanup;
                }
            }
            continue;
        }
        if (current < roadmap->node_count) {
            const RoadmapNode *node = &roadmap->nodes[current];
            for (size_t i = 0; i < node->edge_count; i++) {
                const RoadmapEdge edge = node->edges[i];
                if (!closed[edge.node] &&
                    !relaxNode(current, edge.node, edge.length, distances,
                               parents, &queue, roadmap, query_base_memory,
                               result)) {
                    status = PRM_OUT_OF_MEMORY;
                    goto cleanup;
                }
            }
            for (size_t i = 0; i < goal_connections.count; i++) {
                if (goal_connections.nodes[i] == current &&
                    !closed[goal_node] &&
                    !relaxNode(current, goal_node, goal_connections.lengths[i],
                               distances, parents, &queue, roadmap,
                               query_base_memory, result)) {
                    status = PRM_OUT_OF_MEMORY;
                    goto cleanup;
                }
            }
        }
    }
    status = PRM_NO_PATH;

cleanup:
    if (status != PRM_SUCCESS) {
        freePath(path);
    }
    free(distances);
    free(parents);
    free(closed);
    minHeapFree(&queue);
    freeConnections(&start_connections);
    freeConnections(&goal_connections);
    result->roadmap_memory_bytes = roadmap == NULL ? 0 : roadmap->memory_bytes;
    result->query_memory_bytes =
        result->additional_memory_bytes > result->roadmap_memory_bytes
            ? result->additional_memory_bytes - result->roadmap_memory_bytes
            : 0;
    double elapsed_ms = 0.0;
    if (!monotonicTimerElapsedMs(&timer, &elapsed_ms)) {
        freePath(path);
        result->success = false;
        status = PRM_TIMER_ERROR;
    } else {
        result->elapsed_ms = elapsed_ms;
        result->query_ms = elapsed_ms;
        if (elapsed_ms >= time_limit_ms && status == PRM_SUCCESS) {
            freePath(path);
            result->success = false;
            status = PRM_TIMEOUT;
        }
    }
    return status;
}

PrmStatus prmSearch(const Map *map, size_t sample_count,
                    size_t neighbor_count, uint64_t seed,
                    double time_limit_ms, Path *path,
                    PerformanceResult *result) {
    if (path == NULL || result == NULL) {
        return PRM_INVALID_INPUT;
    }
    path->points = NULL;
    path->count = 0;
    *result = (PerformanceResult){0};
    if (!isfinite(time_limit_ms) || time_limit_ms <= 0.0 ||
        time_limit_ms > PRM_MAX_TIME_LIMIT_MS) {
        return PRM_INVALID_INPUT;
    }

    MonotonicTimer total_timer = {0};
    if (!monotonicTimerStart(&total_timer)) {
        return PRM_TIMER_ERROR;
    }
    Roadmap *roadmap = NULL;
    PerformanceResult build_result = {0};
    PrmStatus status = prmRoadmapBuild(
        map, sample_count, neighbor_count, seed, time_limit_ms,
        &roadmap, &build_result);
    if (status != PRM_SUCCESS) {
        *result = build_result;
        if (!monotonicTimerElapsedMs(&total_timer, &result->elapsed_ms)) {
            result->success = false;
            return PRM_TIMER_ERROR;
        }
        return status;
    }

    double build_elapsed_ms = 0.0;
    if (!monotonicTimerElapsedMs(&total_timer, &build_elapsed_ms)) {
        prmRoadmapFree(&roadmap);
        *result = build_result;
        return PRM_TIMER_ERROR;
    }
    const double remaining_ms = time_limit_ms - build_elapsed_ms;
    if (remaining_ms <= 0.0) {
        prmRoadmapFree(&roadmap);
        *result = build_result;
        result->success = false;
        result->elapsed_ms = build_elapsed_ms;
        result->roadmap_build_ms = build_result.roadmap_build_ms;
        return PRM_TIMEOUT;
    }

    PerformanceResult query_result = {0};
    status = prmRoadmapQuery(roadmap, map->start, map->goal, remaining_ms,
                             path, &query_result);
    *result = query_result;
    result->roadmap_build_ms = build_result.roadmap_build_ms;
    result->roadmap_memory_bytes = build_result.roadmap_memory_bytes;
    result->collision_checks =
        UINT64_MAX - build_result.collision_checks <
                query_result.collision_checks
            ? UINT64_MAX
            : build_result.collision_checks + query_result.collision_checks;
    result->explored_nodes = query_result.explored_nodes;
    result->roadmap_nodes = build_result.roadmap_nodes;
    result->query_nodes = query_result.query_nodes;
    if (UINT64_MAX - result->explored_nodes < result->roadmap_nodes) {
        result->explored_nodes = UINT64_MAX;
    } else {
        result->explored_nodes += result->roadmap_nodes;
    }
    if (build_result.additional_memory_bytes > result->additional_memory_bytes) {
        result->additional_memory_bytes = build_result.additional_memory_bytes;
    }
    if (!monotonicTimerElapsedMs(&total_timer, &result->elapsed_ms)) {
        freePath(path);
        result->success = false;
        status = PRM_TIMER_ERROR;
    } else if (result->elapsed_ms >= time_limit_ms &&
               status == PRM_SUCCESS) {
        freePath(path);
        result->success = false;
        status = PRM_TIMEOUT;
    }
    prmRoadmapFree(&roadmap);
    return status;
}

size_t prmRoadmapNodeCount(const Roadmap *roadmap) {
    return roadmap == NULL ? 0 : roadmap->node_count;
}

size_t prmRoadmapEdgeCount(const Roadmap *roadmap) {
    return roadmap == NULL ? 0 : roadmap->edge_count;
}

size_t prmRoadmapMemoryBytes(const Roadmap *roadmap) {
    return roadmap == NULL ? 0 : roadmap->memory_bytes;
}

void prmRoadmapFree(Roadmap **roadmap) {
    if (roadmap == NULL || *roadmap == NULL) {
        return;
    }
    for (size_t i = 0; i < (*roadmap)->node_count; i++) {
        free((*roadmap)->nodes[i].edges);
    }
    free((*roadmap)->nodes);
    free(*roadmap);
    *roadmap = NULL;
}
