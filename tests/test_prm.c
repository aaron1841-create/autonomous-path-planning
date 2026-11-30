#include "prm.h"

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

static bool pathIsCollisionFree(const Map *map, const Path *path,
                                Point2D start, Point2D goal) {
    if (path->points == NULL || path->count < 2 ||
        path->points[0].x != start.x || path->points[0].y != start.y ||
        path->points[path->count - 1].x != goal.x ||
        path->points[path->count - 1].y != goal.y) {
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

static void testOpenMapRoadmapReuse(void) {
    Map map = {
        .width = 1000.0,
        .height = 1000.0,
        .start = {50.0, 50.0},
        .goal = {950.0, 950.0},
    };
    Roadmap *roadmap = NULL;
    Roadmap *repeated_roadmap = NULL;
    PerformanceResult build_result = {0};
    PerformanceResult repeated_build_result = {0};
    const PrmStatus build_status = prmRoadmapBuild(
        &map, 400, 12, UINT64_C(12345), PRM_MAX_TIME_LIMIT_MS,
        &roadmap, &build_result);
    check("open map builds requested roadmap",
          build_status == PRM_SUCCESS && roadmap != NULL &&
          prmRoadmapNodeCount(roadmap) == 400 &&
          prmRoadmapEdgeCount(roadmap) > 0);
    check("roadmap build reports time, collision checks and memory",
          build_result.roadmap_build_ms > 0.0 &&
          build_result.roadmap_build_ms <= PRM_MAX_TIME_LIMIT_MS &&
          build_result.collision_checks > 0 &&
          build_result.roadmap_nodes == 400 &&
          build_result.explored_nodes == 400 &&
          build_result.roadmap_memory_bytes > 0 &&
          build_result.additional_memory_bytes >=
              build_result.roadmap_memory_bytes);

    const PrmStatus repeated_status = prmRoadmapBuild(
        &map, 400, 12, UINT64_C(12345), PRM_MAX_TIME_LIMIT_MS,
        &repeated_roadmap, &repeated_build_result);
    check("fixed seed reproduces roadmap nodes and edges",
          repeated_status == PRM_SUCCESS &&
          prmRoadmapNodeCount(repeated_roadmap) ==
              prmRoadmapNodeCount(roadmap) &&
          prmRoadmapEdgeCount(repeated_roadmap) ==
              prmRoadmapEdgeCount(roadmap) &&
          prmRoadmapMemoryBytes(repeated_roadmap) ==
              prmRoadmapMemoryBytes(roadmap));

    Path first_path = {0};
    Path repeated_path = {0};
    PerformanceResult first_query = {0};
    PerformanceResult repeated_query = {0};
    const PrmStatus first_status = prmRoadmapQuery(
        roadmap, map.start, map.goal, PRM_MAX_TIME_LIMIT_MS,
        &first_path, &first_query);
    const PrmStatus second_status = prmRoadmapQuery(
        roadmap, map.start, map.goal, PRM_MAX_TIME_LIMIT_MS,
        &repeated_path, &repeated_query);
    check("reused roadmap answers repeated collision-free queries",
          first_status == PRM_SUCCESS && second_status == PRM_SUCCESS &&
          pathIsCollisionFree(&map, &first_path, map.start, map.goal) &&
          pathIsCollisionFree(&map, &repeated_path, map.start, map.goal));
    check("identical roadmap queries reproduce route and distance",
          samePath(&first_path, &repeated_path) &&
          first_query.path_length == repeated_query.path_length);
    Path repeated_roadmap_path = {0};
    PerformanceResult repeated_roadmap_query = {0};
    const PrmStatus repeated_roadmap_status = prmRoadmapQuery(
        repeated_roadmap, map.start, map.goal, PRM_MAX_TIME_LIMIT_MS,
        &repeated_roadmap_path, &repeated_roadmap_query);
    check("same seed reproduces the roadmap query path",
          repeated_roadmap_status == PRM_SUCCESS &&
          samePath(&first_path, &repeated_roadmap_path));
    check("query timing and memory are reported separately",
          first_query.query_ms > 0.0 &&
          first_query.query_ms <= PRM_MAX_TIME_LIMIT_MS &&
          first_query.roadmap_nodes == 400 &&
          first_query.query_nodes == first_query.explored_nodes &&
          first_query.roadmap_memory_bytes ==
              prmRoadmapMemoryBytes(roadmap) &&
          first_query.query_memory_bytes > 0 &&
          first_query.additional_memory_bytes >=
              first_query.roadmap_memory_bytes);

    Path alternate_path = {0};
    PerformanceResult alternate_query = {0};
    const Point2D alternate_start = {80.0, 920.0};
    const Point2D alternate_goal = {920.0, 80.0};
    check("same roadmap can be reused for a different query",
          prmRoadmapQuery(roadmap, alternate_start, alternate_goal,
                          PRM_MAX_TIME_LIMIT_MS, &alternate_path,
                          &alternate_query) == PRM_SUCCESS &&
          pathIsCollisionFree(&map, &alternate_path, alternate_start,
                              alternate_goal));
    freePath(&first_path);
    freePath(&repeated_path);
    freePath(&repeated_roadmap_path);
    freePath(&alternate_path);
    prmRoadmapFree(&roadmap);
    check("roadmap free releases and clears handle",
          roadmap == NULL && prmRoadmapNodeCount(roadmap) == 0 &&
          prmRoadmapEdgeCount(roadmap) == 0);
    prmRoadmapFree(&repeated_roadmap);
    check("second roadmap is also released", repeated_roadmap == NULL);
}

static void testObstacleMap(void) {
    const Rectangle obstacles[] = {{400.0, 300.0, 600.0, 700.0}};
    Map map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)obstacles,
        .obstacle_count = 1,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    Path path = {0};
    PerformanceResult result = {0};
    const PrmStatus status = prmSearch(
        &map, 700, 16, UINT64_C(81), PRM_MAX_TIME_LIMIT_MS, &path, &result);
    check("obstacle map finds a collision-free route",
          status == PRM_SUCCESS && result.success &&
          pathIsCollisionFree(&map, &path, map.start, map.goal));
    check("one-shot search includes roadmap and query timings",
          result.elapsed_ms >= result.roadmap_build_ms &&
          result.roadmap_build_ms > 0.0 && result.query_ms > 0.0 &&
          result.elapsed_ms <= PRM_MAX_TIME_LIMIT_MS);
    freePath(&path);
}

static void testNarrowPassage(void) {
    const Rectangle obstacles[] = {
        {490.0, 0.0, 510.0, 450.0},
        {490.0, 550.0, 510.0, 1000.0},
    };
    Map map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)obstacles,
        .obstacle_count = 2,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    Roadmap *roadmap = NULL;
    PerformanceResult build_result = {0};
    const PrmStatus build_status = prmRoadmapBuild(
        &map, 1800, 18, UINT64_C(919), PRM_MAX_TIME_LIMIT_MS,
        &roadmap, &build_result);
    Path path = {0};
    PerformanceResult query_result = {0};
    const PrmStatus query_status =
        build_status == PRM_SUCCESS
            ? prmRoadmapQuery(roadmap, map.start, map.goal,
                              PRM_MAX_TIME_LIMIT_MS, &path, &query_result)
            : build_status;
    check("narrow passage remains traversable",
          query_status == PRM_SUCCESS &&
          pathIsCollisionFree(&map, &path, map.start, map.goal));
    freePath(&path);
    prmRoadmapFree(&roadmap);
}

static void testUnreachableMap(void) {
    const Rectangle wall[] = {{490.0, 0.0, 510.0, 1000.0}};
    Map map = {
        .width = 1000.0,
        .height = 1000.0,
        .obstacles = (Rectangle *)wall,
        .obstacle_count = 1,
        .start = {100.0, 500.0},
        .goal = {900.0, 500.0},
    };
    Roadmap *roadmap = NULL;
    PerformanceResult build_result = {0};
    const PrmStatus build_status = prmRoadmapBuild(
        &map, 500, 14, UINT64_C(7), PRM_MAX_TIME_LIMIT_MS,
        &roadmap, &build_result);
    Path path = {0};
    PerformanceResult query_result = {0};
    const PrmStatus query_status =
        build_status == PRM_SUCCESS
            ? prmRoadmapQuery(roadmap, map.start, map.goal,
                              PRM_MAX_TIME_LIMIT_MS, &path, &query_result)
            : build_status;
    check("disconnected roadmap reports unreachable goal",
          query_status == PRM_NO_PATH && !query_result.success &&
          path.points == NULL && path.count == 0);
    freePath(&path);
    prmRoadmapFree(&roadmap);
}

int main(void) {
    testOpenMapRoadmapReuse();
    testObstacleMap();
    testNarrowPassage();
    testUnreachableMap();

    Map empty_map = {
        .width = 100.0,
        .height = 100.0,
        .start = {10.0, 10.0},
        .goal = {90.0, 90.0},
    };
    Roadmap *invalid_roadmap = NULL;
    PerformanceResult invalid_result = {0};
    check("zero neighbor count is rejected",
          prmRoadmapBuild(&empty_map, 10, 0, UINT64_C(1),
                          PRM_MAX_TIME_LIMIT_MS, &invalid_roadmap,
                          &invalid_result) == PRM_INVALID_INPUT);
    check("neighbor count larger than sample count is rejected",
          prmRoadmapBuild(&empty_map, 10, 11, UINT64_C(1),
                          PRM_MAX_TIME_LIMIT_MS, &invalid_roadmap,
                          &invalid_result) == PRM_INVALID_INPUT);
    check("time limit cannot exceed five seconds",
          prmRoadmapBuild(&empty_map, 10, 3, UINT64_C(1),
                          PRM_MAX_TIME_LIMIT_MS + 1.0, &invalid_roadmap,
                          &invalid_result) == PRM_INVALID_INPUT);

    Path timeout_path = {0};
    PerformanceResult timeout_result = {0};
    check("short total build limit is enforced",
          prmSearch(&empty_map, 1000, 10, UINT64_C(1), 1e-9,
                    &timeout_path, &timeout_result) == PRM_TIMEOUT);

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
