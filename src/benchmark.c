#define _POSIX_C_SOURCE 200809L

#include "astar.h"
#include "prm.h"
#include "rrt.h"

#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef BENCHMARK_COMPILER
#define BENCHMARK_COMPILER "unknown"
#endif

#ifndef BENCHMARK_BUILD_FLAGS
#define BENCHMARK_BUILD_FLAGS "unknown"
#endif

typedef enum {
    ALGORITHM_ASTAR,
    ALGORITHM_RRT,
    ALGORITHM_PRM,
    ALGORITHM_ALL,
    ALGORITHM_PRM_REUSE
} Algorithm;

typedef struct {
    const char *map_path;
    const char *map_id;
    const char *experiment_id;
    const char *csv_path;
    const char *json_path;
    const char *query_pairs_path;
    const char *compiler;
    const char *compile_flags;
    Algorithm algorithm;
    unsigned int resolution;
    double rrt_step_size;
    size_t rrt_max_iterations;
    size_t prm_samples;
    size_t prm_neighbors;
    size_t reuse_queries;
    uint64_t seed;
    double time_limit_ms;
} Options;

typedef struct {
    Point2D start;
    Point2D goal;
} QueryPair;

typedef struct {
    const char *name;
    const char *parameters;
    const char *status;
    PerformanceResult performance;
    Path path;
    Point2D start;
    Point2D goal;
    size_t query_index;
    bool has_query_index;
    bool reused_roadmap;
    bool query_ran;
    bool has_execution_time;
    bool path_valid;
} RunRecord;

static void printUsage(FILE *output, const char *program) {
    fprintf(output,
            "Usage: %s --map FILE --algorithm astar|rrt|prm|prm-reuse|all [options]\n"
            "Options:\n"
            "  --map-id ID                 Map identifier (default: map path)\n"
            "  --experiment-id ID          Experiment identifier\n"
            "  --resolution N              A* grid resolution (default: 100)\n"
            "  --step-size DISTANCE        RRT step size (default: 25)\n"
            "  --max-iterations N          RRT attempt limit (default: 20000)\n"
            "  --samples N                 PRM sample count (default: 400)\n"
            "  --neighbors K               PRM neighbor count (default: 12)\n"
            "  --reuse-queries N           PRM roadmap reuse queries (default: 5)\n"
            "  --query-pairs FILE          PRM endpoint rows: sx sy gx gy\n"
            "  --seed N                    RRT/PRM seed (default: 1)\n"
            "  --time-limit-ms N           Limit in (0, 5000] (default: 5000)\n"
            "  --csv FILE                  Append CSV row(s) (default: results.csv)\n"
            "  --json FILE                 Write visualization JSON\n"
            "  --compiler NAME             Compiler label\n"
            "  --compile-flags FLAGS       Build flags label\n",
            program);
}

static bool parseUnsigned(const char *text, uint64_t *value) {
    if (text == NULL || text[0] == '\0' || text[0] == '-') {
        return false;
    }
    errno = 0;
    char *end = NULL;
    const unsigned long long parsed = strtoull(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0') {
        return false;
    }
    *value = (uint64_t)parsed;
    return true;
}

static bool parseDouble(const char *text, double *value) {
    if (text == NULL || text[0] == '\0') {
        return false;
    }
    errno = 0;
    char *end = NULL;
    const double parsed = strtod(text, &end);
    if (errno != 0 || end == text || *end != '\0' || !isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

static bool assignValue(int argc, char **argv, int *index,
                        const char **value) {
    if (*index + 1 >= argc) {
        return false;
    }
    *value = argv[++(*index)];
    return true;
}

static bool parseOptions(int argc, char **argv, Options *options) {
    *options = (Options){
        .csv_path = "results.csv",
        .json_path = "results.json",
        .compiler = BENCHMARK_COMPILER,
        .compile_flags = BENCHMARK_BUILD_FLAGS,
        .resolution = 100,
        .rrt_step_size = 25.0,
        .rrt_max_iterations = 20000,
        .prm_samples = 400,
        .prm_neighbors = 12,
        .reuse_queries = 5,
        .seed = 1,
        .time_limit_ms = 5000.0,
    };
    bool algorithm_set = false;

    for (int i = 1; i < argc; i++) {
        const char *value = NULL;
        uint64_t integer = 0;
        if (strcmp(argv[i], "--help") == 0) {
            printUsage(stdout, argv[0]);
            exit(EXIT_SUCCESS);
        } else if (strcmp(argv[i], "--map") == 0) {
            if (!assignValue(argc, argv, &i, &options->map_path)) return false;
        } else if (strcmp(argv[i], "--map-id") == 0) {
            if (!assignValue(argc, argv, &i, &options->map_id)) return false;
        } else if (strcmp(argv[i], "--experiment-id") == 0) {
            if (!assignValue(argc, argv, &i, &options->experiment_id)) return false;
        } else if (strcmp(argv[i], "--csv") == 0) {
            if (!assignValue(argc, argv, &i, &options->csv_path)) return false;
        } else if (strcmp(argv[i], "--json") == 0) {
            if (!assignValue(argc, argv, &i, &options->json_path)) return false;
        } else if (strcmp(argv[i], "--query-pairs") == 0) {
            if (!assignValue(argc, argv, &i, &options->query_pairs_path)) return false;
        } else if (strcmp(argv[i], "--compiler") == 0) {
            if (!assignValue(argc, argv, &i, &options->compiler)) return false;
        } else if (strcmp(argv[i], "--compile-flags") == 0) {
            if (!assignValue(argc, argv, &i, &options->compile_flags)) return false;
        } else if (strcmp(argv[i], "--algorithm") == 0) {
            if (!assignValue(argc, argv, &i, &value)) return false;
            algorithm_set = true;
            if (strcmp(value, "astar") == 0) options->algorithm = ALGORITHM_ASTAR;
            else if (strcmp(value, "rrt") == 0) options->algorithm = ALGORITHM_RRT;
            else if (strcmp(value, "prm") == 0) options->algorithm = ALGORITHM_PRM;
            else if (strcmp(value, "all") == 0) options->algorithm = ALGORITHM_ALL;
            else if (strcmp(value, "prm-reuse") == 0) options->algorithm = ALGORITHM_PRM_REUSE;
            else return false;
        } else if (strcmp(argv[i], "--resolution") == 0) {
            if (!assignValue(argc, argv, &i, &value) ||
                !parseUnsigned(value, &integer) || integer > UINT32_MAX) return false;
            options->resolution = (unsigned int)integer;
        } else if (strcmp(argv[i], "--max-iterations") == 0) {
            if (!assignValue(argc, argv, &i, &value) ||
                !parseUnsigned(value, &integer) || integer > SIZE_MAX) return false;
            options->rrt_max_iterations = (size_t)integer;
        } else if (strcmp(argv[i], "--samples") == 0) {
            if (!assignValue(argc, argv, &i, &value) ||
                !parseUnsigned(value, &integer) || integer > SIZE_MAX) return false;
            options->prm_samples = (size_t)integer;
        } else if (strcmp(argv[i], "--neighbors") == 0) {
            if (!assignValue(argc, argv, &i, &value) ||
                !parseUnsigned(value, &integer) || integer > SIZE_MAX) return false;
            options->prm_neighbors = (size_t)integer;
        } else if (strcmp(argv[i], "--reuse-queries") == 0) {
            if (!assignValue(argc, argv, &i, &value) ||
                !parseUnsigned(value, &integer) || integer > SIZE_MAX) return false;
            options->reuse_queries = (size_t)integer;
        } else if (strcmp(argv[i], "--seed") == 0) {
            if (!assignValue(argc, argv, &i, &value) ||
                !parseUnsigned(value, &options->seed)) return false;
        } else if (strcmp(argv[i], "--step-size") == 0) {
            if (!assignValue(argc, argv, &i, &value) ||
                !parseDouble(value, &options->rrt_step_size)) return false;
        } else if (strcmp(argv[i], "--time-limit-ms") == 0) {
            if (!assignValue(argc, argv, &i, &value) ||
                !parseDouble(value, &options->time_limit_ms)) return false;
        } else {
            return false;
        }
    }
    return options->map_path != NULL && algorithm_set &&
           (options->query_pairs_path == NULL ||
            options->algorithm == ALGORITHM_PRM ||
            options->algorithm == ALGORITHM_PRM_REUSE) &&
           options->time_limit_ms > 0.0 &&
           options->time_limit_ms <= ASTAR_MAX_TIME_LIMIT_MS &&
           options->resolution > 0 && options->rrt_step_size > 0.0 &&
           options->rrt_max_iterations > 0 && options->prm_samples > 0 &&
           options->prm_neighbors > 0 &&
           options->prm_neighbors <= options->prm_samples &&
           options->reuse_queries > 0 &&
           options->reuse_queries <= 10000;
}

static bool pointInBoundsIndependently(const Map *map, Point2D point) {
    return isfinite(point.x) && isfinite(point.y) && point.x >= 0.0 &&
           point.y >= 0.0 && point.x <= map->width && point.y <= map->height;
}

static bool pointInObstacleIndependently(Point2D point,
                                         const Rectangle *rectangle) {
    return point.x >= rectangle->min_x && point.x <= rectangle->max_x &&
           point.y >= rectangle->min_y && point.y <= rectangle->max_y;
}

static bool segmentHitsObstacleIndependently(
    Point2D start, Point2D end, const Rectangle *rectangle) {
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    double low = 0.0;
    double high = 1.0;
    const double p[4] = {-dx, dx, -dy, dy};
    const double q[4] = {
        start.x - rectangle->min_x,
        rectangle->max_x - start.x,
        start.y - rectangle->min_y,
        rectangle->max_y - start.y,
    };
    for (size_t i = 0; i < 4; i++) {
        if (p[i] == 0.0) {
            if (q[i] < 0.0) return false;
            continue;
        }
        const double ratio = q[i] / p[i];
        if (p[i] < 0.0) {
            if (ratio > high) return false;
            if (ratio > low) low = ratio;
        } else {
            if (ratio < low) return false;
            if (ratio < high) high = ratio;
        }
    }
    return true;
}

static bool validatePathIndependently(const Map *map, Point2D start,
                                      Point2D goal, const Path *path,
                                      double *length) {
    if (map == NULL || path == NULL || path->points == NULL ||
        path->count < 2 || length == NULL) {
        return false;
    }
    if (path->points[0].x != start.x ||
        path->points[0].y != start.y ||
        path->points[path->count - 1].x != goal.x ||
        path->points[path->count - 1].y != goal.y) {
        return false;
    }
    double total = 0.0;
    for (size_t i = 0; i < path->count; i++) {
        const Point2D point = path->points[i];
        if (!pointInBoundsIndependently(map, point)) return false;
        for (size_t obstacle = 0; obstacle < map->obstacle_count; obstacle++) {
            if (pointInObstacleIndependently(point, &map->obstacles[obstacle])) {
                return false;
            }
        }
        if (i > 0) {
            const Point2D previous = path->points[i - 1];
            total += hypot(point.x - previous.x, point.y - previous.y);
            if (!isfinite(total)) return false;
            for (size_t obstacle = 0; obstacle < map->obstacle_count; obstacle++) {
                if (segmentHitsObstacleIndependently(
                        previous, point, &map->obstacles[obstacle])) {
                    return false;
                }
            }
        }
    }
    *length = total;
    return true;
}

static const char *statusName(const char *algorithm, int status) {
    if (strcmp(algorithm, "astar") == 0) {
        if (status == ASTAR_SUCCESS) return "success";
        if (status == ASTAR_NO_PATH) return "no_path";
        if (status == ASTAR_TIMEOUT) return "timeout";
    } else if (strcmp(algorithm, "rrt") == 0) {
        if (status == RRT_SUCCESS) return "success";
        if (status == RRT_NO_PATH) return "no_path";
        if (status == RRT_TIMEOUT) return "timeout";
    } else {
        if (status == PRM_SUCCESS) return "success";
        if (status == PRM_NO_PATH) return "no_path";
        if (status == PRM_TIMEOUT) return "timeout";
    }
    return "execution_error";
}

static void csvString(FILE *file, const char *value) {
    fputc('"', file);
    for (const char *cursor = value == NULL ? "" : value; *cursor; cursor++) {
        if (*cursor == '"') fputc('"', file);
        fputc(*cursor, file);
    }
    fputc('"', file);
}

static bool writeCsv(const Options *options, const Map *map,
                     const RunRecord *runs, size_t run_count) {
    FILE *file = fopen(options->csv_path, "a+");
    if (file == NULL) return false;
    bool valid = fseek(file, 0, SEEK_END) == 0;
    const long file_size = valid ? ftell(file) : -1;
    if (file_size < 0) valid = false;
    if (valid && file_size == 0) {
        valid = fputs(
            "experiment_id,map_id,map_file,map_kind,target_density_percent,"
            "actual_density_percent,width,height,start_x,start_y,goal_x,goal_y,"
            "algorithm,parameters,resolution,random_seed,query_index,"
            "roadmap_reused,status,execution_time_ms,"
            "roadmap_build_ms,query_ms,path_length,explored_nodes,roadmap_nodes,"
            "query_nodes,collision_checks,additional_memory_bytes,"
            "roadmap_memory_bytes,query_memory_bytes,path_validation,json_file,"
            "compiler,compile_flags\n",
            file) >= 0;
    }
    for (size_t i = 0; valid && i < run_count; i++) {
        const RunRecord *run = &runs[i];
        csvString(file, options->experiment_id);
        fputc(',', file);
        csvString(file, options->map_id);
        fputc(',', file);
        csvString(file, options->map_path);
        fprintf(file, ",");
        csvString(file, map->has_metadata ? map->kind : "");
        if (map->has_metadata) {
            fprintf(file, ",%u,%.10g", map->target_density_percent,
                    map->actual_density_percent);
        } else {
            fputs(",,", file);
        }
        fprintf(file, ",%.10g,%.10g,%.10g,%.10g,%.10g,",
                map->width, map->height, run->start.x, run->start.y,
                run->goal.x);
        fprintf(file, "%.10g,", run->goal.y);
        csvString(file, run->name);
        fputc(',', file);
        csvString(file, run->parameters);
        if (strcmp(run->name, "astar") == 0) {
            fprintf(file, ",%u,", options->resolution);
        } else {
            fputs(",,", file);
        }
        if (strcmp(run->name, "astar") == 0) fputc(',', file);
        else fprintf(file, "%" PRIu64 ",", options->seed);
        if (run->has_query_index) fprintf(file, "%zu", run->query_index);
        fputc(',', file);
        if (run->has_query_index) {
            fputs(run->reused_roadmap ? "reused" : "first", file);
        }
        fputc(',', file);
        csvString(file, run->status);
        const bool is_prm = strcmp(run->name, "prm") == 0 ||
                            strcmp(run->name, "prm_reuse") == 0;
        if (run->has_execution_time) {
            fprintf(file, ",%.10g", run->performance.elapsed_ms);
        }
        fputc(',', file);
        if (is_prm &&
            (strcmp(run->name, "prm") == 0 ||
             (run->has_query_index && run->query_index == 0))) {
            fprintf(file, "%.10g", run->performance.roadmap_build_ms);
        }
        fputc(',', file);
        if (is_prm &&
            (strcmp(run->name, "prm") == 0 || run->query_ran)) {
            fprintf(file, "%.10g", run->performance.query_ms);
        }
        fputc(',', file);
        if (strcmp(run->status, "success") == 0 && run->path_valid) {
            fprintf(file, "%.10g", run->performance.path_length);
        }
        fprintf(file, ",%" PRIu64 ",", run->performance.explored_nodes);
        if (is_prm) fprintf(file, "%" PRIu64, run->performance.roadmap_nodes);
        fputc(',', file);
        if (is_prm &&
            (strcmp(run->name, "prm") == 0 || run->query_ran)) {
            fprintf(file, "%" PRIu64, run->performance.query_nodes);
        }
        fprintf(file, ",%" PRIu64 ",%zu,", run->performance.collision_checks,
                run->performance.additional_memory_bytes);
        if (is_prm) fprintf(file, "%zu", run->performance.roadmap_memory_bytes);
        fputc(',', file);
        if (is_prm &&
            (strcmp(run->name, "prm") == 0 || run->query_ran)) {
            fprintf(file, "%zu", run->performance.query_memory_bytes);
        }
        fputc(',', file);
        csvString(file, run->status[0] == 's'
                            ? (run->path_valid ? "valid" : "invalid")
                            : "not_applicable");
        fputc(',', file);
        csvString(file, options->json_path);
        fputc(',', file);
        csvString(file, options->compiler);
        fputc(',', file);
        csvString(file, options->compile_flags);
        fputc('\n', file);
        valid = !ferror(file);
    }
    if (fclose(file) != 0) valid = false;
    return valid;
}

static void writeJsonString(FILE *file, const char *value) {
    fputc('"', file);
    for (const unsigned char *cursor = (const unsigned char *)(value == NULL ? "" : value);
         *cursor; cursor++) {
        switch (*cursor) {
            case '"': fputs("\\\"", file); break;
            case '\\': fputs("\\\\", file); break;
            case '\b': fputs("\\b", file); break;
            case '\f': fputs("\\f", file); break;
            case '\n': fputs("\\n", file); break;
            case '\r': fputs("\\r", file); break;
            case '\t': fputs("\\t", file); break;
            default:
                if (*cursor < 0x20) fprintf(file, "\\u%04x", *cursor);
                else fputc(*cursor, file);
        }
    }
    fputc('"', file);
}

static bool writeJson(const Options *options, const Map *map,
                      const RunRecord *runs, size_t run_count) {
    FILE *file = fopen(options->json_path, "w");
    if (file == NULL) return false;
    fprintf(file, "{\n  \"format_version\": 1,\n  \"experiment_id\": ");
    writeJsonString(file, options->experiment_id);
    fputs(",\n  \"map_id\": ", file);
    writeJsonString(file, options->map_id);
    fputs(",\n  \"map_file\": ", file);
    writeJsonString(file, options->map_path);
    fputs(",\n  \"map\": {\"width\": ", file);
    fprintf(file, "%.10g, \"height\": %.10g, \"kind\": ",
            map->width, map->height);
    writeJsonString(file, map->kind);
    fprintf(file, ", \"generation_seed\": ");
    if (map->has_metadata) fprintf(file, "%" PRIu64, map->generation_seed);
    else fputs("null", file);
    fprintf(file, ", \"target_density_percent\": %u, "
                  "\"actual_density_percent\": %.10g, \"start\": [%.10g, %.10g], "
                  "\"goal\": [%.10g, %.10g], \"obstacles\": [",
            map->target_density_percent, map->actual_density_percent,
            map->start.x, map->start.y, map->goal.x, map->goal.y);
    for (size_t i = 0; i < map->obstacle_count; i++) {
        const Rectangle obstacle = map->obstacles[i];
        fprintf(file, "%s[%.10g, %.10g, %.10g, %.10g]",
                i == 0 ? "" : ", ", obstacle.min_x, obstacle.min_y,
                obstacle.max_x, obstacle.max_y);
    }
    fputs("]},\n  \"runs\": [\n", file);
    for (size_t i = 0; i < run_count; i++) {
        const RunRecord *run = &runs[i];
        fprintf(file, "    {\"algorithm\": ");
        writeJsonString(file, run->name);
        fputs(", \"parameters\": ", file);
        writeJsonString(file, run->parameters);
        fputs(", \"resolution\": ", file);
        if (strcmp(run->name, "astar") == 0) {
            fprintf(file, "%u", options->resolution);
        } else {
            fputs("null", file);
        }
        fputs(", \"random_seed\": ", file);
        if (strcmp(run->name, "astar") == 0) fputs("null", file);
        else fprintf(file, "%" PRIu64, options->seed);
        fputs(", \"query_index\": ", file);
        if (run->has_query_index) fprintf(file, "%zu", run->query_index);
        else fputs("null", file);
        fputs(", \"roadmap_reused\": ", file);
        if (run->has_query_index) {
            fputs(run->reused_roadmap ? "true" : "false", file);
        } else {
            fputs("null", file);
        }
        fprintf(file, ", \"start\": [%.10g, %.10g], "
                      "\"goal\": [%.10g, %.10g]",
                run->start.x, run->start.y, run->goal.x, run->goal.y);
        fputs(", \"status\": ", file);
        writeJsonString(file, run->status);
        const bool is_prm = strcmp(run->name, "prm") == 0 ||
                            strcmp(run->name, "prm_reuse") == 0;
        fprintf(file,
                ", \"path_valid\": %s, \"execution_time_ms\": ",
                run->path_valid ? "true" : "false");
        if (run->has_execution_time) {
            fprintf(file, "%.10g", run->performance.elapsed_ms);
        } else {
            fputs("null", file);
        }
        fputs(", \"roadmap_build_ms\": ", file);
        if (is_prm &&
            (strcmp(run->name, "prm") == 0 ||
             (run->has_query_index && run->query_index == 0))) {
            fprintf(file, "%.10g", run->performance.roadmap_build_ms);
        } else {
            fputs("null", file);
        }
        fputs(", \"query_ms\": ", file);
        if (is_prm && (strcmp(run->name, "prm") == 0 || run->query_ran)) {
            fprintf(file, "%.10g", run->performance.query_ms);
        } else {
            fputs("null", file);
        }
        fputs(
            ", \"path_length\": ", file);
        if (strcmp(run->status, "success") == 0 && run->path_valid) {
            fprintf(file, "%.10g", run->performance.path_length);
        } else {
            fputs("null", file);
        }
        fputs(", \"path\": [", file);
        if (run->path_valid) {
            for (size_t point = 0; point < run->path.count; point++) {
                fprintf(file, "%s[%.10g, %.10g]", point == 0 ? "" : ", ",
                        run->path.points[point].x, run->path.points[point].y);
            }
        }
        fprintf(file, "], \"explored_nodes\": %" PRIu64
                      ", \"roadmap_nodes\": ",
                run->performance.explored_nodes);
        if (is_prm) fprintf(file, "%" PRIu64, run->performance.roadmap_nodes);
        else fputs("null", file);
        fputs(", \"query_nodes\": ", file);
        if (is_prm &&
            (strcmp(run->name, "prm") == 0 || run->query_ran)) {
            fprintf(file, "%" PRIu64, run->performance.query_nodes);
        }
        else fputs("null", file);
        fprintf(file, ", \"collision_checks\": %" PRIu64
                      ", \"additional_memory_bytes\": %zu"
                      ", \"roadmap_memory_bytes\": ",
                run->performance.collision_checks,
                run->performance.additional_memory_bytes);
        if (is_prm) fprintf(file, "%zu", run->performance.roadmap_memory_bytes);
        else fputs("null", file);
        fputs(", \"query_memory_bytes\": ", file);
        if (is_prm &&
            (strcmp(run->name, "prm") == 0 || run->query_ran)) {
            fprintf(file, "%zu", run->performance.query_memory_bytes);
        }
        else fputs("null", file);
        fprintf(file, "}%s\n", i + 1 == run_count ? "" : ",");
    }
    fputs("  ]\n}\n", file);
    const bool valid = !ferror(file);
    return fclose(file) == 0 && valid;
}

static void runAlgorithm(const Options *options, const Map *map,
                         const char *algorithm, const QueryPair *query,
                         RunRecord *run) {
    run->has_execution_time = true;
    run->name = algorithm;
    run->start = query == NULL ? map->start : query->start;
    run->goal = query == NULL ? map->goal : query->goal;
    Map query_map = *map;
    query_map.start = run->start;
    query_map.goal = run->goal;
    char parameters[192];
    if (strcmp(algorithm, "astar") == 0) {
        (void)snprintf(parameters, sizeof(parameters), "resolution=%u",
                       options->resolution);
        const AStarStatus status = aStarSearch(
            &query_map, options->resolution, options->time_limit_ms,
            &run->path, &run->performance);
        run->status = statusName(algorithm, status);
    } else if (strcmp(algorithm, "rrt") == 0) {
        (void)snprintf(parameters, sizeof(parameters),
                       "step_size=%.10g;max_iterations=%zu",
                       options->rrt_step_size, options->rrt_max_iterations);
        const RrtStatus status = rrtSearch(
            &query_map, options->rrt_step_size, options->rrt_max_iterations,
            options->seed, options->time_limit_ms,
            &run->path, &run->performance);
        run->status = statusName(algorithm, status);
    } else {
        (void)snprintf(parameters, sizeof(parameters),
                       "samples=%zu;neighbors=%zu",
                       options->prm_samples, options->prm_neighbors);
        const PrmStatus status = prmSearch(
            &query_map, options->prm_samples, options->prm_neighbors,
            options->seed, options->time_limit_ms,
            &run->path, &run->performance);
        run->status = statusName(algorithm, status);
        run->query_ran = run->performance.query_ms > 0.0;
    }
    run->parameters = strdup(parameters);
    if (run->parameters == NULL) {
        run->status = "execution_error";
        return;
    }
    if (strcmp(run->status, "success") == 0) {
        double checked_length = 0.0;
        run->path_valid = validatePathIndependently(
            map, run->start, run->goal, &run->path, &checked_length);
        if (!run->path_valid) {
            run->status = "invalid_path";
        } else {
            run->performance.path_length = checked_length;
        }
    }
}

static uint64_t addCounter(uint64_t left, uint64_t right) {
    return UINT64_MAX - left < right ? UINT64_MAX : left + right;
}

static void runPrmReuse(const Options *options, const Map *map,
                        const QueryPair *queries, RunRecord *runs) {
    char parameters[192];
    (void)snprintf(parameters, sizeof(parameters),
                   "samples=%zu;neighbors=%zu;reuse_queries=%zu",
                   options->prm_samples, options->prm_neighbors,
                   options->reuse_queries);

    Roadmap *roadmap = NULL;
    PerformanceResult build_result = {0};
    const PrmStatus build_status = prmRoadmapBuild(
        map, options->prm_samples, options->prm_neighbors, options->seed,
        options->time_limit_ms, &roadmap, &build_result);

    for (size_t i = 0; i < options->reuse_queries; i++) {
        RunRecord *run = &runs[i];
        run->name = "prm_reuse";
        run->start = queries[i].start;
        run->goal = queries[i].goal;
        run->parameters = strdup(parameters);
        run->has_query_index = true;
        run->query_index = i;
        run->reused_roadmap = i > 0;
        run->performance.roadmap_build_ms =
            i == 0 ? build_result.roadmap_build_ms : 0.0;
        run->performance.roadmap_nodes = build_result.roadmap_nodes;
        run->performance.roadmap_memory_bytes =
            build_result.roadmap_memory_bytes;
        run->performance.additional_memory_bytes =
            build_result.additional_memory_bytes;

        if (run->parameters == NULL) {
            run->status = "execution_error";
            continue;
        }
        if (build_status != PRM_SUCCESS) {
            run->status = statusName("prm", build_status);
            if (i == 0) {
                run->has_execution_time = true;
                run->performance.elapsed_ms = build_result.elapsed_ms;
                run->performance.collision_checks =
                    build_result.collision_checks;
            }
            continue;
        }

        PerformanceResult query_result = {0};
        const PrmStatus query_status = prmRoadmapQuery(
            roadmap, run->start, run->goal, options->time_limit_ms,
            &run->path, &query_result);
        run->status = statusName("prm", query_status);
        run->query_ran = true;
        run->has_execution_time = true;
        run->performance = query_result;
        run->performance.roadmap_build_ms =
            i == 0 ? build_result.roadmap_build_ms : 0.0;
        run->performance.roadmap_nodes = build_result.roadmap_nodes;
        run->performance.roadmap_memory_bytes =
            build_result.roadmap_memory_bytes;
        if (i == 0) {
            run->performance.elapsed_ms += build_result.elapsed_ms;
            run->performance.collision_checks = addCounter(
                run->performance.collision_checks,
                build_result.collision_checks);
            run->performance.explored_nodes = addCounter(
                run->performance.explored_nodes,
                build_result.roadmap_nodes);
        }
        if (run->performance.additional_memory_bytes <
            build_result.additional_memory_bytes) {
            run->performance.additional_memory_bytes =
                build_result.additional_memory_bytes;
        }
        if (strcmp(run->status, "success") == 0) {
            double checked_length = 0.0;
            run->path_valid = validatePathIndependently(
                map, run->start, run->goal, &run->path, &checked_length);
            if (!run->path_valid) {
                run->status = "invalid_path";
            } else {
                run->performance.path_length = checked_length;
            }
        }
    }
    prmRoadmapFree(&roadmap);
}

static bool readQueryPairs(const char *path, size_t expected_count,
                           const Map *map, QueryPair *queries) {
    FILE *file = fopen(path, "r");
    if (file == NULL) return false;
    char line[256];
    size_t count = 0;
    bool valid = true;
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strchr(line, '\n') == NULL) {
            const int next_character = fgetc(file);
            if (next_character != EOF) {
                valid = false;
                break;
            }
        }
        double start_x = 0.0;
        double start_y = 0.0;
        double goal_x = 0.0;
        double goal_y = 0.0;
        char extra = '\0';
        const int parsed = sscanf(line, " %lf %lf %lf %lf %c",
                                  &start_x, &start_y, &goal_x, &goal_y,
                                  &extra);
        if (parsed == EOF) continue;
        if (parsed != 4 || count >= expected_count) {
            valid = false;
            break;
        }
        queries[count] = (QueryPair){
            .start = {.x = start_x, .y = start_y},
            .goal = {.x = goal_x, .y = goal_y},
        };
        if (!pointInMapBounds(map, queries[count].start) ||
            !pointInMapBounds(map, queries[count].goal) ||
            pointCollidesWithMap(map, queries[count].start) ||
            pointCollidesWithMap(map, queries[count].goal)) {
            valid = false;
            break;
        }
        count++;
    }
    const bool read_error = ferror(file) != 0;
    const int close_status = fclose(file);
    if (read_error || close_status != 0 || count != expected_count) {
        valid = false;
    }
    return valid;
}

int main(int argc, char **argv) {
    Options options;
    if (!parseOptions(argc, argv, &options)) {
        printUsage(stderr, argv[0]);
        return EXIT_FAILURE;
    }
    if (options.map_id == NULL) options.map_id = options.map_path;
    Map map = {0};
    if (!loadMapFile(options.map_path, &map)) {
        fprintf(stderr, "Unable to load valid map: %s\n", options.map_path);
        return EXIT_FAILURE;
    }

    const size_t query_count = options.algorithm == ALGORITHM_PRM_REUSE
                                   ? options.reuse_queries
                                   : 1;
    QueryPair *queries = calloc(query_count, sizeof(*queries));
    if (queries == NULL) {
        freeMap(&map);
        fprintf(stderr, "Unable to allocate query endpoint records\n");
        return EXIT_FAILURE;
    }
    for (size_t i = 0; i < query_count; i++) {
        queries[i] = (QueryPair){.start = map.start, .goal = map.goal};
    }
    if (options.query_pairs_path != NULL &&
        !readQueryPairs(options.query_pairs_path, query_count, &map, queries)) {
        free(queries);
        freeMap(&map);
        fprintf(stderr, "Unable to read valid query pairs: %s\n",
                options.query_pairs_path);
        return EXIT_FAILURE;
    }

    const size_t capacity = options.algorithm == ALGORITHM_ALL
                                ? 3
                                : options.algorithm == ALGORITHM_PRM_REUSE
                                      ? options.reuse_queries
                                      : 1;
    RunRecord *runs = calloc(capacity, sizeof(*runs));
    if (runs == NULL) {
        free(queries);
        freeMap(&map);
        fprintf(stderr, "Unable to allocate result records\n");
        return EXIT_FAILURE;
    }
    size_t run_count = 0;
    if (options.algorithm == ALGORITHM_PRM_REUSE) {
        run_count = options.reuse_queries;
        runPrmReuse(&options, &map, queries, runs);
    } else {
        const char *names[] = {"astar", "rrt", "prm"};
        for (size_t i = 0; i < 3; i++) {
            if (options.algorithm != ALGORITHM_ALL &&
                (int)options.algorithm != (int)i) {
                continue;
            }
            runAlgorithm(&options, &map, names[i],
                         options.algorithm == ALGORITHM_PRM
                             ? &queries[0]
                             : NULL,
                         &runs[run_count]);
            run_count++;
        }
    }
    for (size_t i = 0; i < run_count; i++) {
        printf("%s%s: %s (%.3f ms)\n",
               runs[i].name, runs[i].has_query_index ? " query" : "",
               runs[i].status,
               runs[i].performance.elapsed_ms);
        if (runs[i].has_query_index) {
            printf("  query_index=%zu roadmap=%s\n",
                   runs[i].query_index,
                   runs[i].reused_roadmap ? "reused" : "built");
        }
    }

    bool valid = writeCsv(&options, &map, runs, run_count);
    if (!valid) fprintf(stderr, "Unable to write CSV: %s\n", options.csv_path);
    if (valid) {
        valid = writeJson(&options, &map, runs, run_count);
        if (!valid) fprintf(stderr, "Unable to write JSON: %s\n", options.json_path);
    }
    for (size_t i = 0; i < run_count; i++) {
        free((void *)runs[i].parameters);
        freePath(&runs[i].path);
    }
    free(runs);
    free(queries);
    freeMap(&map);
    return valid ? EXIT_SUCCESS : EXIT_FAILURE;
}
