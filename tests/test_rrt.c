#include "rrt.h"

#include <math.h>
#include <stdio.h>

static int checks = 0;
static int failures = 0;

static void check(const char *name, bool condition) {
    checks++;
    if (condition) {
        printf("ok    %s\n", name);
    } else {
        failures++;
        printf("FAIL  %s\n", name);
    }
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

static bool samePath(const Path *first, const Path *second) {
    if (first->count != second->count) {
        return false;
    }
    for (size_t i = 0; i < first->count; i++) {
        if (first->points[i].x != second->points[i].x ||
            first->points[i].y != second->points[i].y) {
            return false;
        }
    }
    return true;
}

static RrtStatus runRrt(const Map *map, uint64_t seed, Path *path,
                        PerformanceResult *result) {
    return rrtSearch(map, 80.0, 20000, seed, RRT_MAX_TIME_LIMIT_MS,
                     path, result);
}

int main(void) {
    Map open_map = {
        .width = 1000.0,
        .height = 1000.0,
        .start = {50.0, 50.0},
        .goal = {950.0, 950.0},
    };
    Path open_path = {0};
    PerformanceResult open_result = {0};
    const RrtStatus open_status = runRrt(
        &open_map, UINT64_C(123456), &open_path, &open_result);
    check("open map returns a successful route",
          open_status == RRT_SUCCESS && open_result.success);
    check("open map route starts and ends at exact coordinates",
          pathIsCollisionFree(&open_map, &open_path));
    check("open map reports runtime, work and memory metrics",
          open_result.elapsed_ms >= 0.0 &&
          open_result.elapsed_ms <= RRT_MAX_TIME_LIMIT_MS &&
          open_result.path_length > 0.0 &&
          open_result.explored_nodes >= 2 &&
          open_result.collision_checks > 0 &&
          open_result.additional_memory_bytes > 0);

    Path repeated_path = {0};
    PerformanceResult repeated_result = {0};
    const RrtStatus repeated_status = runRrt(
        &open_map, UINT64_C(123456), &repeated_path, &repeated_result);
    check("fixed seed reproduces status, tree and route",
          repeated_status == open_status &&
          repeated_result.success == open_result.success &&
          repeated_result.explored_nodes == open_result.explored_nodes &&
          repeated_result.collision_checks == open_result.collision_checks &&
          repeated_result.path_length == open_result.path_length &&
          samePath(&open_path, &repeated_path));
    freePath(&open_path);
    freePath(&repeated_path);

    const Rectangle obstacle[] = {{400.0, 300.0, 600.0, 700.0}};
    Map obstacle_map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)obstacle,
        .obstacle_count = 1,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    Path obstacle_path = {0};
    PerformanceResult obstacle_result = {0};
    const RrtStatus obstacle_status = runRrt(
        &obstacle_map, UINT64_C(81), &obstacle_path, &obstacle_result);
    check("obstacle map finds a collision-free route",
          obstacle_status == RRT_SUCCESS &&
          pathIsCollisionFree(&obstacle_map, &obstacle_path));
    freePath(&obstacle_path);

    const Rectangle narrow_obstacles[] = {
        {0.0, 0.0, 1000.0, 450.0},
        {0.0, 550.0, 1000.0, 1000.0},
    };
    Map narrow_map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)narrow_obstacles,
        .obstacle_count = 2,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    Path narrow_path = {0};
    PerformanceResult narrow_result = {0};
    const RrtStatus narrow_status = runRrt(
        &narrow_map, UINT64_C(919), &narrow_path, &narrow_result);
    check("narrow passage returns a collision-free route",
          narrow_status == RRT_SUCCESS &&
          pathIsCollisionFree(&narrow_map, &narrow_path));
    freePath(&narrow_path);

    const Rectangle wall[] = {{490.0, 0.0, 510.0, 1000.0}};
    Map unreachable_map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)wall,
        .obstacle_count = 1,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    Path unreachable_path = {0};
    PerformanceResult unreachable_result = {0};
    const RrtStatus unreachable_status = rrtSearch(
        &unreachable_map, 80.0, 2000, UINT64_C(7),
        RRT_MAX_TIME_LIMIT_MS, &unreachable_path, &unreachable_result);
    check("unreachable destination reports no path",
          unreachable_status == RRT_NO_PATH &&
          !unreachable_result.success &&
          unreachable_path.points == NULL &&
          unreachable_path.count == 0);
    freePath(&unreachable_path);

    Path invalid_path = {0};
    PerformanceResult invalid_result = {0};
    check("zero step size is rejected",
          rrtSearch(&open_map, 0.0, 10, UINT64_C(1),
                    RRT_MAX_TIME_LIMIT_MS, &invalid_path,
                    &invalid_result) == RRT_INVALID_INPUT);
    check("zero iteration limit is rejected",
          rrtSearch(&open_map, 10.0, 0, UINT64_C(1),
                    RRT_MAX_TIME_LIMIT_MS, &invalid_path,
                    &invalid_result) == RRT_INVALID_INPUT);
    check("time limit cannot exceed five seconds",
          rrtSearch(&open_map, 10.0, 10, UINT64_C(1),
                    RRT_MAX_TIME_LIMIT_MS + 1.0, &invalid_path,
                    &invalid_result) == RRT_INVALID_INPUT);
    check("short time limit is enforced",
          rrtSearch(&open_map, 10.0, 100, UINT64_C(1), 1e-9,
                    &invalid_path, &invalid_result) == RRT_TIMEOUT);

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
