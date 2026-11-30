# Benchmark Analysis

## Scope and reproducibility

This analysis uses the existing 8,640-run dataset in
[`benchmark-results/full-recommended-20261130-0502/`](benchmark-results/full-recommended-20261130-0502/),
the existing parameter sweep in
[`benchmark-results/tune-parameter-comparison-followup/`](benchmark-results/tune-parameter-comparison-followup/),
and a separate, 300-query PRM reuse comparison in
[`benchmark-results/prm-reuse-20261130-0739/`](benchmark-results/prm-reuse-20261130-0739/).
The full benchmark results were not edited or rerun.

Install the optional plotting dependency and regenerate the figures with:

```sh
python3 -m pip install -r requirements-analysis.txt
python3 scripts/plot_results.py
```

The PRM reuse experiment is reproducible with the same maps, endpoint pairs,
parameters, and seeds by choosing a new output directory:

```sh
make src/benchmark.out
python3 scripts/benchmark_prm_reuse.py \
  --output-dir benchmark-results/prm-reuse-repeat
python3 scripts/plot_results.py \
  --reuse-dir benchmark-results/prm-reuse-repeat
```

All figures are PNGs saved at 300 dpi; axes and plot labels are English. Error
bars show sample standard deviation (`ddof=1`). For all-run timing summaries,
timeouts are counted as 5,000 ms per the experiment limit; other failures keep
their observed elapsed time. Successful-only timing and successful-path-length
statistics are reported separately. Path length is never imputed for a failed
run.

## Dataset integrity

| Check | Result |
|---|---:|
| Full-run result rows | 8,640 / 8,640 planned |
| Unique maps | 360 |
| Runs per map | 24 |
| Map conditions | 3 map types × 4 densities × 30 maps |
| Rows per map-type/density condition | 720 |
| A* / RRT / PRM rows | 1,440 / 3,600 / 3,600 |
| Duplicate run keys | 0 |
| Missing expected run combinations | 0 |
| Missing map or visualization files | 0 |
| Maps outside the specified density tolerance (±0.5 percentage point) | 0 |
| Successful routes independently checked | 4,602 |
| Invalid successful routes | 0 |

Every map has four A* resolutions, ten RRT seeds, and ten PRM seeds. The
independent route check tests endpoints, bounds, obstacle points, and
closed-rectangle segment intersections. Full-run statuses were 4,602 success
(53.26%), 3,974 `no_path` (46.00%), and 64 timeout (0.74%). There were no
`invalid_path` or `execution_error` rows. The reported status totals agree
with the experiment metadata.

## Main algorithm comparison

The main comparison fixes A* at resolution 100; RRT uses step size 50 and
20,000 maximum iterations, and PRM uses 1,000 samples and 30 neighbors. The
sample counts below span all map types and obstacle densities.

| Algorithm | Runs | Successes | Success rate | All-run time, ms (mean ± SD) | Successful-only time, ms (mean ± SD) | Successful path length, map units (mean ± SD) |
|---|---:|---:|---:|---:|---:|---:|
| A* (resolution 100) | 360 | 310 | 86.1% | 180.32 ± 147.50 | 189.77 ± 134.48 | 3,309.66 ± 2,260.19 |
| RRT | 3,600 | 1,339 | 37.2% | 321.03 ± 318.28 | 169.62 ± 242.85 | 1,962.26 ± 645.05 |
| PRM | 3,600 | 2,131 | 59.2% | 223.96 ± 73.21 | 203.26 ± 71.89 | 3,384.95 ± 2,348.54 |

RRT has the shortest mean path among its successful runs, but it succeeds on
fewer than four in ten runs; path-length means therefore describe different
success subsets and are not an unconditional quality ranking. A* at resolution
100 has the highest overall success rate. PRM is faster than RRT in the
all-run mean and has a substantially higher success rate. The difference
between all-run and successful-only timing is especially visible for RRT
because long unsuccessful attempts remain in the all-run statistic.

### Map type and density

Success rates by map type (A* at resolution 100):

| Algorithm | Open | Narrow passage | Maze |
|---|---:|---:|---:|
| A* | 70/120 (58.3%) | 120/120 (100%) | 120/120 (100%) |
| RRT | 520/1,200 (43.3%) | 810/1,200 (67.5%) | 9/1,200 (0.75%) |
| PRM | 386/1,200 (32.2%) | 997/1,200 (83.1%) | 748/1,200 (62.3%) |

Success rate by target obstacle density (A*: 90 runs per density; RRT and PRM:
900 runs per density):

| Algorithm | 10% | 20% | 30% | 40% |
|---|---:|---:|---:|---:|
| A* (resolution 100) | 97.8% | 95.6% | 84.4% | 66.7% |
| RRT | 65.3% | 60.0% | 23.4% | 0.0% |
| PRM | 95.9% | 69.3% | 41.7% | 29.9% |

Observed success rates fall at each successive density for all three
algorithms. This is a descriptive trend across different generated maps, not a
paired significance test. The sharpest failure is RRT in maze maps; PRM has
the strongest stochastic success rate in narrow and maze maps under these
settings.

### Work and additional memory

Means below use every run in the same A* resolution-100 baseline; standard
deviations are sample SD. Memory is the recorded additional algorithm memory
in MiB (1 MiB = 1,048,576 bytes).

| Algorithm | Explored nodes (mean ± SD) | Collision checks (mean ± SD) | Additional memory, MiB (mean ± SD) |
|---|---:|---:|---:|
| A* (resolution 100) | 3,644.5 ± 2,615.0 | 17,489.4 ± 12,137.4 | 0.169 ± 0.006 |
| RRT | 2,645.7 ± 2,489.1 | 25,145.7 ± 12,988.4 | 0.088 ± 0.089 |
| PRM | 1,587.6 ± 355.8 | 18,138.5 ± 232.2 | 1.155 ± 0.101 |

PRM retains its roadmap and consequently uses more additional memory. Its
explored-node count includes the roadmap nodes plus query search work as
recorded by the benchmark; it should not be read as the same internal event as
an A* expansion or RRT tree insertion.

## A* resolution

| Resolution | Successes / 360 | All-run time, ms (mean ± SD) | Successful-only time, ms | Successful path length, map units (mean ± SD) |
|---:|---:|---:|---:|---:|
| 50 | 253 (70.3%) | 26.07 ± 22.01 | 35.81 | 5,484.81 ± 2,246.87 |
| 100 | 310 (86.1%) | 180.32 ± 147.50 | 189.77 | 3,309.66 ± 2,260.19 |
| 200 | 310 (86.1%) | 698.28 ± 594.31 | 719.71 | 3,247.47 ± 2,248.24 |
| 400 | 259 (71.9%) | 2,507.47 ± 1,975.98 | 2,237.17 | 2,908.06 ± 2,229.82 |

Increasing resolution from 50 to 400 increases measured time and lowers the
mean successful path length, but resolution 400 does not improve the success
count over 100 or 200. The 400-cell grid takes about 96 times the all-run mean
time of resolution 50. A paired, two-sided exact sign test on the 360 maps
found resolution 400 slower than resolution 50 on all 360 maps
(`p = 8.52 × 10⁻¹⁰⁹`). This supports the runtime-cost hypothesis for this
implementation and dataset; it is not a claim about continuous-space
optimality.

## Existing parameter-selection experiment

The separate tune dataset contains 219 rows from 183 planned invocations:
12 A*, 81 RRT, 81 PRM, and 45 PRM-reuse query rows. It covers three 20%-density
maps (one per map type), with three stochastic seeds per parameter
combination. Outcomes were 82 success, 132 `no_path`, and 5 timeout; successful
routes passed the independent geometry check.

| Setting | Tune outcome | Mean execution time |
|---|---:|---:|
| A* resolution 100 | 3/3 success | 167.99 ms |
| RRT step 50, max 20,000 | 5/9 success | 610.36 ms |
| RRT step 50, max 50,000 | 6/9 success | 2,133.96 ms |
| PRM N=1,000, k=30 | 8/9 success | 222.49 ms |
| PRM N=500, k=20 | 3/9 success | 79.17 ms |

The full evaluation uses RRT step 50/max 20,000 and PRM N=1,000/k=30; these
settings are outlined in the parameter figure. Within the small tuning sample,
the chosen PRM setting has a higher observed success count than the smaller
comparison shown, at a higher runtime. Raising the RRT iteration cap from
20,000 to 50,000 improves this sample's success by one run but costs over three
times the mean runtime. The tuning sample is too small to treat these
differences as broadly generalizable parameter optima.

## PRM roadmap reuse experiment

The supplemental experiment uses `open_20_001`, `narrow_20_001`, and
`maze_20_001`, with the same stored start/goal pair in both conditions.
For each map, ten matched seeds (20,001–20,010) build N=1,000, k=30 roadmaps;
each roadmap receives five identical queries. In the rebuild condition, a
separate process regenerates the same seeded roadmap for every query. In the
reuse condition, it builds once, then queries that roadmap four more times.
Thus each fresh/reused pair has the same map, endpoints, roadmap seed, N, and k.
Query index 0 in the reuse records includes roadmap construction; indices 1–4
are query-only.

| Map type | Fresh build per query, mean ms | Reuse amortized per query, mean ms | First reused query, mean ms | Subsequent reused query, mean ms | Matched successes |
|---|---:|---:|---:|---:|---:|
| Open | 330.56 | 67.18 | 329.92 | 1.49 | 35/50 |
| Narrow passage | 309.74 | 70.01 | 345.09 | 1.24 | 50/50 |
| Maze | 259.02 | 53.82 | 263.62 | 1.38 | 45/50 |
| **All** | **299.77** | **63.67** | — | — | **130/150** |

Across all 150 matched queries, status and successful path length were
identical between conditions, with no timeouts. Amortizing one build over five
queries reduces mean per-query time from 299.77 ms to 63.67 ms (4.71× faster,
78.8% lower). At the roadmap-seed level, average warm-query time was lower than
the matched rebuild time for all 30 map/seed pairs; the two-sided exact sign
test gives `p = 1.86 × 10⁻⁹`. The first reused query remains a cold
build-plus-query and is close to the rebuild cost, as expected.

## Hypothesis summary

1. **Higher obstacle density reduces success:** observed success rates decrease
   monotonically at 10%, 20%, 30%, and 40% for A*, RRT, and PRM. This is
   descriptive; no significance test is claimed across the separately
   generated density groups.
2. **Higher A* resolution costs more runtime:** supported by the paired
   resolution-400 versus resolution-50 sign test (`n=360`, two-sided
   `p = 8.52 × 10⁻¹⁰⁹`) and the increase from 26.07 ms to 2,507.47 ms in
   all-run mean time.
3. **PRM succeeds more often than RRT on the same maps at the selected
   settings:** supported at the map level. Comparing each map's success
   fraction over ten seeds, PRM was higher on 167 maps and RRT on 42; 151 ties
   were excluded (`n=209`, two-sided exact sign test,
   `p = 7.71 × 10⁻¹⁹`).
4. **PRM roadmap reuse reduces repeated-query cost:** supported at the
   independent roadmap-seed level. All 30 paired map/seed units had lower mean
   warm-query time under reuse (`p = 1.86 × 10⁻⁹`).

The exact sign tests are unadjusted and apply to these preselected comparisons.
The full benchmark is broader evidence than the three-map tuning experiment;
neither tuning-only outcomes nor successful-path length alone establish
universal parameter or algorithm superiority.

## Figures

1. ![Execution time by algorithm and map type](figures/01_execution_time_by_algorithm_map.png)
2. ![Success rate by obstacle density](figures/02_success_rate_by_density.png)
3. ![Successful path length](figures/03_successful_path_length.png)
4. ![Search nodes and collision checks](figures/04_search_nodes_and_collision_checks.png)
5. ![Additional algorithm memory](figures/05_additional_memory.png)
6. ![A* resolution trade-off](figures/06_astar_resolution_tradeoff.png)
7. ![Same-map successful routes](figures/07_same_map_route_comparison.png)
8. ![Existing parameter-selection results](figures/08_parameter_selection_comparison.png)
9. ![PRM roadmap reuse versus rebuilding](figures/09_prm_reuse_vs_rebuild.png)
