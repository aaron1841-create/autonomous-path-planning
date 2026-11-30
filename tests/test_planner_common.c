#include "planner_common.h"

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

int main(void) {
    const Rectangle rectangle = {2.0, 2.0, 4.0, 4.0};
    check("point inside rectangle", pointInRectangle((Point2D){3.0, 3.0}, rectangle));
    check("point on rectangle boundary",
          pointInRectangle((Point2D){2.0, 3.0}, rectangle));
    check("point outside rectangle",
          !pointInRectangle((Point2D){1.99, 3.0}, rectangle));
    check("horizontal segment crosses rectangle",
          segmentIntersectsRectangle((Point2D){0.0, 3.0},
                                     (Point2D){6.0, 3.0}, rectangle));
    check("vertical segment touches rectangle edge",
          segmentIntersectsRectangle((Point2D){2.0, 0.0},
                                     (Point2D){2.0, 6.0}, rectangle));
    check("diagonal segment touches rectangle corner",
          segmentIntersectsRectangle((Point2D){0.0, 0.0},
                                     (Point2D){2.0, 2.0}, rectangle));
    check("parallel segment outside rectangle",
          !segmentIntersectsRectangle((Point2D){0.0, 1.99},
                                      (Point2D){6.0, 1.99}, rectangle));
    check("zero-length segment inside rectangle",
          segmentIntersectsRectangle((Point2D){3.0, 3.0},
                                     (Point2D){3.0, 3.0}, rectangle));
    check("zero-length segment outside rectangle",
          !segmentIntersectsRectangle((Point2D){5.0, 5.0},
                                      (Point2D){5.0, 5.0}, rectangle));

    Map map = {0};
    check("load versioned map fixture",
          loadMapFile("tests/fixtures/basic.map", &map));
    check("map fixture metadata and obstacle count",
          map.width == 1000.0 && map.height == 1000.0 &&
          map.has_metadata && map.target_density_percent == 10 &&
          map.actual_density_percent == 10.0 &&
          map.generation_seed == UINT64_C(123) &&
          map.obstacle_count == 1 && map.start.x == 100.0 &&
          map.goal.y == 900.0);
    check("point inside obstacle collides",
          pointCollidesWithMap(&map, (Point2D){500.0, 500.0}));
    check("point touching obstacle boundary collides",
          pointCollidesWithMap(&map, (Point2D){400.0, 500.0}));
    check("segment crossing obstacle collides",
          segmentCollidesWithMap(&map, (Point2D){100.0, 500.0},
                                 (Point2D){900.0, 500.0}));
    check("map boundary is inclusive",
          pointInMapBounds(&map, (Point2D){1000.0, 1000.0}));
    check("point beyond map boundary is rejected",
          !pointInMapBounds(&map, (Point2D){1000.01, 500.0}));
    freeMap(&map);
    check("map free resets state", map.obstacles == NULL && map.width == 0.0);

    const Point2D path_points[] = {{0.0, 0.0}, {3.0, 4.0}, {6.0, 8.0}};
    const Path path = {.points = (Point2D *)path_points, .count = 3};
    double length = -1.0;
    check("path length sums Euclidean segments",
          pathLength(&path, &length) && fabs(length - 10.0) < 1e-12);
    const Path empty_path = {.points = NULL, .count = 0};
    check("empty path length is zero",
          pathLength(&empty_path, &length) && length == 0.0);

    Pcg32 rng_a;
    Pcg32 rng_b;
    pcg32Seed(&rng_a, UINT64_C(42), UINT64_C(7));
    pcg32Seed(&rng_b, UINT64_C(42), UINT64_C(7));
    bool same_sequence = true;
    for (size_t i = 0; i < 100; i++) {
        same_sequence = same_sequence && pcg32Next(&rng_a) == pcg32Next(&rng_b);
    }
    check("PCG32 sequence is reproducible for a fixed seed", same_sequence);
    pcg32Seed(&rng_a, UINT64_C(42), UINT64_C(7));
    const double unit_value = pcg32NextUnit(&rng_a);
    check("PCG32 unit values are in [0, 1)",
          unit_value >= 0.0 && unit_value < 1.0);

    MinHeap heap;
    minHeapInit(&heap);
    check("empty heap cannot pop", !minHeapPop(&heap, &(HeapEntry){0}));
    bool heap_pushes = minHeapPush(&heap, 4.0, 40) &&
                       minHeapPush(&heap, 1.0, 10) &&
                       minHeapPush(&heap, 3.0, 30) &&
                       minHeapPush(&heap, 1.0, 11);
    check("heap accepts entries", heap_pushes);
    HeapEntry entry = {0};
    bool heap_order = minHeapPop(&heap, &entry) &&
                      entry.value == 10 && entry.priority == 1.0 &&
                      minHeapPop(&heap, &entry) &&
                      entry.value == 11 && entry.priority == 1.0 &&
                      minHeapPop(&heap, &entry) &&
                      entry.value == 30 && entry.priority == 3.0 &&
                      minHeapPop(&heap, &entry) &&
                      entry.value == 40 && entry.priority == 4.0;
    check("heap pops minimum priorities in stable order", heap_order);
    heap_pushes = true;
    for (size_t i = 0; i < 100; i++) {
        heap_pushes = heap_pushes && minHeapPush(&heap, (double)(100 - i), i);
    }
    check("heap grows beyond its initial capacity", heap_pushes && heap.size == 100);
    minHeapFree(&heap);
    check("heap free resets state",
          heap.entries == NULL && heap.size == 0 && heap.capacity == 0);

    MonotonicTimer timer = {0};
    double elapsed_ms = -1.0;
    check("monotonic timer starts and reports elapsed time",
          monotonicTimerStart(&timer) &&
          monotonicTimerElapsedMs(&timer, &elapsed_ms) && elapsed_ms >= 0.0);

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
