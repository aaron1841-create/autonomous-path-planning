#include "astar.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int checks = 0;
static int failures = 0;

typedef struct {
    size_t nodes[4];
    double costs[4];
    size_t count;
} ReferenceLinks;

static void check(const char *name, bool condition) {
    checks++;
    if (condition) {
        printf("%s %s\n", condition ? "ok   " : "FAIL ", name);
    } else {
        failures++;
    }
}

static size_t referenceGridIndex(unsigned int x, unsigned int y,
                                 unsigned int resolution) {
    return (size_t)y * resolution + x;
}

static Point2D referenceNodePosition(const Map *map, size_t node,
                                     size_t cell_count,
                                     unsigned int resolution) {
    if (node == cell_count) {
        return map->start;
    }
    if (node == cell_count + 1) {
        return map->goal;
    }
    const double cell_width = map->width / resolution;
    const double cell_height = map->height / resolution;
    return (Point2D){
        ((double)(node % resolution) + 0.5) * cell_width,
        ((double)(node / resolution) + 0.5) * cell_height,
    };
}

static double referenceDistance(Point2D first, Point2D second) {
    return hypot(second.x - first.x, second.y - first.y);
}

static void referenceBuildLinks(const Map *map, unsigned int resolution,
                                size_t cell_count, Point2D endpoint,
                                ReferenceLinks *links) {
    const double cell_width = map->width / resolution;
    const double cell_height = map->height / resolution;
    long x_indices[2] = {
        (long)floor(endpoint.x / cell_width - 0.5),
        (long)floor(endpoint.x / cell_width - 0.5) + 1,
    };
    long y_indices[2] = {
        (long)floor(endpoint.y / cell_height - 0.5),
        (long)floor(endpoint.y / cell_height - 0.5) + 1,
    };
    for (size_t i = 0; i < 2; i++) {
        if (x_indices[i] < 0) {
            x_indices[i] = 0;
        } else if (x_indices[i] >= (long)resolution) {
            x_indices[i] = (long)resolution - 1;
        }
        if (y_indices[i] < 0) {
            y_indices[i] = 0;
        } else if (y_indices[i] >= (long)resolution) {
            y_indices[i] = (long)resolution - 1;
        }
    }

    for (size_t yi = 0; yi < 2; yi++) {
        for (size_t xi = 0; xi < 2; xi++) {
            const size_t node = referenceGridIndex(
                (unsigned int)x_indices[xi], (unsigned int)y_indices[yi],
                resolution);
            bool duplicate = false;
            for (size_t i = 0; i < links->count; i++) {
                duplicate = duplicate || links->nodes[i] == node;
            }
            if (duplicate) {
                continue;
            }
            const Point2D center = referenceNodePosition(
                map, node, cell_count, resolution);
            if (pointInMapBounds(map, center) &&
                !segmentCollidesWithMap(map, endpoint, center)) {
                links->nodes[links->count] = node;
                links->costs[links->count] =
                    referenceDistance(endpoint, center);
                links->count++;
            }
        }
    }
}

static bool referenceRelax(size_t from, size_t to, double edge_cost,
                           double *distances, MinHeap *open_set) {
    const double candidate = distances[from] + edge_cost;
    if (candidate >= distances[to]) {
        return true;
    }
    if (!minHeapPush(open_set, candidate, to)) {
        return false;
    }
    distances[to] = candidate;
    return true;
}

static bool dijkstraReference(const Map *map, unsigned int resolution,
                              double *distance) {
    const size_t cell_count = (size_t)resolution * resolution;
    const size_t start_node = cell_count;
    const size_t goal_node = cell_count + 1;
    const size_t node_count = cell_count + 2;
    double *distances = malloc(node_count * sizeof(*distances));
    bool *visited = calloc(node_count, sizeof(*visited));
    if (distances == NULL || visited == NULL) {
        free(distances);
        free(visited);
        return false;
    }
    for (size_t i = 0; i < node_count; i++) {
        distances[i] = INFINITY;
    }

    ReferenceLinks start_links = {0};
    ReferenceLinks goal_links = {0};
    referenceBuildLinks(map, resolution, cell_count, map->start, &start_links);
    referenceBuildLinks(map, resolution, cell_count, map->goal, &goal_links);
    MinHeap queue;
    minHeapInit(&queue);
    distances[start_node] = 0.0;
    bool valid = minHeapPush(&queue, 0.0, start_node);
    bool found = false;

    while (valid && queue.size > 0) {
        HeapEntry entry;
        valid = minHeapPop(&queue, &entry);
        if (!valid) {
            break;
        }
        const size_t current = entry.value;
        if (visited[current]) {
            continue;
        }
        visited[current] = true;
        if (current == goal_node) {
            *distance = distances[current];
            found = true;
            break;
        }

        if (current == start_node) {
            for (size_t i = 0; valid && i < start_links.count; i++) {
                valid = referenceRelax(current, start_links.nodes[i],
                                      start_links.costs[i], distances, &queue);
            }
            continue;
        }

        const unsigned int x = (unsigned int)(current % resolution);
        const unsigned int y = (unsigned int)(current / resolution);
        const Point2D current_point = referenceNodePosition(
            map, current, cell_count, resolution);
        for (int dy = -1; valid && dy <= 1; dy++) {
            for (int dx = -1; valid && dx <= 1; dx++) {
                if (dx == 0 && dy == 0) {
                    continue;
                }
                const int next_x = (int)x + dx;
                const int next_y = (int)y + dy;
                if (next_x < 0 || next_y < 0 ||
                    next_x >= (int)resolution || next_y >= (int)resolution) {
                    continue;
                }
                const size_t neighbor = referenceGridIndex(
                    (unsigned int)next_x, (unsigned int)next_y, resolution);
                if (visited[neighbor]) {
                    continue;
                }
                const Point2D next_point = referenceNodePosition(
                    map, neighbor, cell_count, resolution);
                if (!segmentCollidesWithMap(map, current_point, next_point)) {
                    valid = referenceRelax(
                        current, neighbor,
                        referenceDistance(current_point, next_point),
                        distances, &queue);
                }
            }
        }
        for (size_t i = 0; valid && i < start_links.count; i++) {
            if (start_links.nodes[i] == current && !visited[start_node]) {
                valid = referenceRelax(current, start_node, start_links.costs[i],
                                       distances, &queue);
            }
        }
        for (size_t i = 0; valid && i < goal_links.count; i++) {
            if (goal_links.nodes[i] == current && !visited[goal_node]) {
                valid = referenceRelax(current, goal_node, goal_links.costs[i],
                                       distances, &queue);
            }
        }
    }

    minHeapFree(&queue);
    free(distances);
    free(visited);
    return valid && found;
}

static bool pathIsCollisionFree(const Map *map, const Path *path) {
    if (path->points == NULL || path->count < 2 ||
        path->points[0].x != map->start.x ||
        path->points[0].y != map->start.y ||
        path->points[path->count - 1].x != map->goal.x ||
        path->points[path->count - 1].y != map->goal.y) {
        return false;
    }
    for (size_t i = 1; i < path->count; i++) {
        if (segmentCollidesWithMap(map, path->points[i - 1],
                                   path->points[i])) {
            return false;
        }
    }
    return true;
}

static void compareWithDijkstra(const char *name, const Map *map,
                                unsigned int resolution) {
    Path path = {0};
    PerformanceResult result = {0};
    const AStarStatus status = aStarSearch(
        map, resolution, ASTAR_MAX_TIME_LIMIT_MS, &path, &result);
    double reference_cost = 0.0;
    const bool reference_found =
        dijkstraReference(map, resolution, &reference_cost);
    double measured_path_length = 0.0;
    const bool valid_path = pathIsCollisionFree(map, &path) &&
                            pathLength(&path, &measured_path_length);
    char label[128];

    (void)snprintf(label, sizeof(label),
                   "%s (resolution %u) succeeds with valid route",
                   name, resolution);
    check(label, status == ASTAR_SUCCESS && result.success && valid_path);
    (void)snprintf(label, sizeof(label),
                   "%s (resolution %u) matches Dijkstra cost",
                   name, resolution);
    check(label, reference_found &&
                 fabs(result.path_length - reference_cost) < 1e-7 &&
                 fabs(result.path_length - measured_path_length) < 1e-7);
    (void)snprintf(label, sizeof(label),
                   "%s (resolution %u) reports metrics",
                   name, resolution);
    check(label, result.elapsed_ms >= 0.0 &&
                 result.elapsed_ms <= ASTAR_MAX_TIME_LIMIT_MS &&
                 result.explored_nodes > 0 &&
                 result.collision_checks > 0 &&
                 result.additional_memory_bytes > 0);
    freePath(&path);
}

int main(void) {
    Map open_map = {
        .width = 1000.0,
        .height = 1000.0,
        .start = {15.0, 15.0},
        .goal = {985.0, 985.0},
    };
    const unsigned int resolutions[] = {50, 100, 200, 400};
    for (size_t i = 0; i < sizeof(resolutions) / sizeof(resolutions[0]); i++) {
        compareWithDijkstra("open map", &open_map, resolutions[i]);
    }

    const Rectangle center_obstacle[] = {{400.0, 300.0, 600.0, 700.0}};
    Map obstacle_map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)center_obstacle,
        .obstacle_count = 1,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    compareWithDijkstra("obstacle map", &obstacle_map, 100);

    const Rectangle corridor_obstacles[] = {
        {490.0, 0.0, 510.0, 450.0},
        {490.0, 550.0, 510.0, 1000.0},
    };
    Map narrow_map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)corridor_obstacles,
        .obstacle_count = 2,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    for (size_t i = 0; i < sizeof(resolutions) / sizeof(resolutions[0]); i++) {
        compareWithDijkstra("narrow passage", &narrow_map, resolutions[i]);
    }

    const Rectangle wall[] = {{490.0, 0.0, 510.0, 1000.0}};
    Map unreachable_map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)wall,
        .obstacle_count = 1,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    Path failed_path = {0};
    PerformanceResult failed_result = {0};
    AStarStatus status = aStarSearch(
        &unreachable_map, 50, ASTAR_MAX_TIME_LIMIT_MS,
        &failed_path, &failed_result);
    check("unreachable destination reports no path",
          status == ASTAR_NO_PATH && !failed_result.success &&
          failed_path.points == NULL && failed_path.count == 0);
    freePath(&failed_path);

    status = aStarSearch(&open_map, 25, ASTAR_MAX_TIME_LIMIT_MS,
                         &failed_path, &failed_result);
    check("unsupported grid resolution is rejected",
          status == ASTAR_INVALID_INPUT);
    status = aStarSearch(&open_map, 50, ASTAR_MAX_TIME_LIMIT_MS + 1.0,
                         &failed_path, &failed_result);
    check("time limit cannot exceed five seconds",
          status == ASTAR_INVALID_INPUT);
    status = aStarSearch(&open_map, 50, 1e-9, &failed_path, &failed_result);
    check("short time limit is enforced",
          status == ASTAR_TIMEOUT && !failed_result.success);

    const Rectangle endpoint_obstacle[] = {{100.0, 100.0, 200.0, 200.0}};
    Map invalid_endpoint_map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)endpoint_obstacle,
        .obstacle_count = 1,
        .start = {100.0, 150.0},
        .goal = {900.0, 900.0},
    };
    status = aStarSearch(&invalid_endpoint_map, 50,
                         ASTAR_MAX_TIME_LIMIT_MS,
                         &failed_path, &failed_result);
    check("endpoint on an obstacle boundary is rejected",
          status == ASTAR_INVALID_INPUT && !failed_result.success);

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
