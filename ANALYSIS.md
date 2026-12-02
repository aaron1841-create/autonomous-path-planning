# Benchmark Analysis

## Scope and reproducibility

This analysis uses the existing 8,640-run dataset in
[`benchmark-results/full-recommended-20261130-0502/`](benchmark-results/full-recommended-20261130-0502/),
the existing parameter sweep in
[`benchmark-results/tune-parameter-comparison-followup/`](benchmark-results/tune-parameter-comparison-followup/),
the historical 300-query PRM reuse comparison in
[`benchmark-results/prm-reuse-20261130-0739/`](benchmark-results/prm-reuse-20261130-0739/),
and the new multi-query PRM experiment in
[`benchmark-results/final-report-20261202/`](benchmark-results/final-report-20261202/).
The original benchmark data and algorithms were not rerun or modified.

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
  --output-dir benchmark-results/prm-reuse-repeat \
  --legacy-same-endpoints
python3 scripts/plot_results.py \
  --reuse-dir benchmark-results/prm-reuse-repeat
```

The existing `plot_results.py` figures are PNGs saved at 300 dpi; supplemental
analysis figures are PNGs saved at 200 dpi. Axes and plot labels are English.
Error bars show sample standard deviation (`ddof=1`). For all-run timing summaries,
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

## Final-report supplemental analysis (2026-12-02)

The original 8,640-run dataset and the earlier 300-query PRM experiment remain
unchanged. Supplemental CSV, JSON, endpoint inputs, visualization JSON, and
PNG figures are stored under
`benchmark-results/final-report-20261202/`.

Reproduce the supplemental PRM experiment and analysis with:

```sh
make src/benchmark.out
python3 scripts/benchmark_prm_reuse.py \
  --full-results benchmark-results/full-recommended-20261130-0502 \
  --output-dir benchmark-results/final-report-20261202/prm-reuse-reproduction \
  --maps-per-kind 10 \
  --queries 5 \
  --seed-first 20001 \
  --seed-count 10
python3 -m pip install -r requirements-analysis.txt
python3 scripts/analyze_final_report.py \
  --full-dir benchmark-results/full-recommended-20261130-0502 \
  --reuse-dir benchmark-results/final-report-20261202/prm-reuse-reproduction \
  --output-dir benchmark-results/final-report-20261202/analysis-reproduction
```

Both runners refuse to overwrite an existing output directory. To repeat the
measurement, change the reuse and analysis output paths to fresh directories.
`--time-limit-ms` is fixed at 5,000 ms in the experiment runner. Each fresh PRM
run has a 5-second combined build-and-query budget; a reused roadmap build and
each separate query each have a 5-second limit, matching the supplemental
experiment definition in `SPEC.md`.

### Methods

The connectivity oracle coordinate-compresses all rectangle x/y boundaries
and map boundaries, marks covered atomic open rectangles using a 2D
difference array, and labels free cells by four-neighbor connectivity. Shared
edges between two free atomic cells are traversable; closed obstacle
boundaries remain blocked. Since the cell boundaries include every rectangle
edge, this is an exact connectivity test for the declared static point-robot
model, not a raster approximation. It does not model vehicle dimensions,
clearance margins, steering, or dynamics. Its worst-case coordinate grid is
quadratic in the number of unique edge coordinates, though the stored maps
use a small coordinate-aligned decomposition.

`run_outcomes.csv` joins the independent map-level result to every original
run. A `no_path` result on a geometrically disconnected map is classified as
confirmed path absence. If geometry says a path exists, the exhausted A*
resolution graph, RRT iteration budget, or finite PRM roadmap is recorded as
the known termination mechanism while its deeper cause remains unresolved.
Timeouts remain separate, with root cause marked unresolved; execution errors
and contradictory outcomes are not re-labeled as path absence.

`complexity_by_configuration.csv` reports observed time and work counters for
all baseline configurations. The implementation-based worst-case summaries
are:

- A*: `O(R^2 log R + C*M)` time and `O(R^2)` memory, for grid resolution `R`,
  collision-function calls `C`, and rectangle count `M`.
- RRT: `O(I^2 + I*M)` time and `O(I)` memory for at most `I` iterations,
  because the nearest tree node is found by a full linear scan each iteration.
- PRM: `O(N^2*k + N*k log(N*k) + N*k*M + N*k log N)` time and `O(N*k)`
  memory for `N` roadmap samples and `k` neighbors, including exhaustive
  nearest-neighbor scans, candidate sorting, collision checks, and Dijkstra.

These are upper-bound descriptions of this implementation. Actual runtime is
also affected by how much of the search is reached, collision-function early
exits, map geometry, allocation and heap work, and the 5-second time limit.
`selected_run_workload.csv` and `runtime_workload_correlations.csv` compare
measured runtime with explored nodes and collision-function call counts for
A* resolution 100, the selected RRT setup, and the selected PRM setup.
Collision calls are not rectangle-test counts; multiplying them by rectangle
count is retained only as an explicitly labeled upper-bound proxy. Correlation
is descriptive and does not establish causality. Timeouts are reported as
actual measured time and separately as a 5,000 ms capped statistic.

`common_success_paths_by_map.csv` and `common_success_path_summary.csv` use
only maps where A* at resolution 100 and at least one of the ten RRT and PRM
seeds each return a validated path. RRT and PRM are first averaged over
successful seeds within each included map; the primary comparison then gives
each map equal weight. The summary also retains pooled successful-run
statistics and the number of successful runs, without substituting a value
for failed paths.

The new PRM experiment uses ten existing 20%-density maps per map type. Five
distinct endpoint pairs per map are deterministically sampled from free cells
in the same largest geometric component. Ten roadmap seeds (20,001–20,010)
are shared between conditions. Each of the 1,500 map/seed/query combinations
is run once with a newly built roadmap and once against the roadmap reused for
five distinct queries. Query pairs are saved in `query_pairs.csv` and
`query-pairs/`; the paired results and run configuration are saved in
`results.csv` and `experiment.json`. First-query reuse time includes the
roadmap build; later reuse times are query-only, so the five-query mean
amortizes one build. The experiment is confined to 20% density and connected
query pairs; it does not establish reuse performance for every density or
component.

### Supplemental measured results

The following tables are computed from the saved run records. No runtime,
success, or path-length value is estimated or imputed.

#### Complexity, measured runtime, and work

The theoretical bounds describe the actual C implementation; `M` is the
rectangle count, `C` is the number of collision-function calls, `R` is the
A* grid resolution, `I` is the RRT iteration cap, and `N,k` are PRM sample
and neighbor counts.

| Algorithm/configuration | Implementation-based time bound | Runs / successes | Measured time, ms (mean ± SD) | Explored nodes (mean) | Collision calls (mean) |
|---|---|---:|---:|---:|---:|
| A*, R=100 | `O(R² log R + C·M)` | 360 / 310 | 180.32 ± 147.50 | 3,644.5 | 17,489.4 |
| RRT, I=20,000 | `O(I² + I·M)` | 3,600 / 1,339 | 321.03 ± 318.28 | 2,645.7 | 25,145.7 |
| PRM, N=1,000, k=30 | `O(N²k + Nk log(Nk) + NkM + Nk log N)` | 3,600 / 2,131 | 223.96 ± 73.21 | 1,587.6 | 18,138.5 |

The A* grid-size and measured-time scaling shows the cost of increasing
resolution. The node-count ratio is the observed expanded-node count relative
to R=50; the grid ratio is exactly `R² / 50²`.

| A* resolution | Grid nodes | Grid ratio | Expanded nodes (mean) | Expanded-node ratio | Runtime (mean), ms | Runtime ratio | Timeouts / 360 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 50 | 2,500 | 1× | 558.0 | 1× | 26.07 | 1× | 0 |
| 100 | 10,000 | 4× | 3,644.5 | 6.53× | 180.32 | 6.92× | 0 |
| 200 | 40,000 | 16× | 13,671.2 | 24.50× | 698.28 | 26.78× | 0 |
| 400 | 160,000 | 64× | 50,443.3 | 90.40× | 2,507.53 | 96.18× | 64 |

The A* asymptotic bound includes heap ordering and per-edge collision work; the
observed growth is consistent with increasing search work but is not a direct
measurement of asymptotic complexity. The 5-second budget affected only the
64 A* resolution-400 runs. RRT and PRM had no timeouts in the baseline; their
finite iteration/roadmap searches can still end without finding a path.

Pearson correlations across each selected configuration provide a descriptive
check of measured time against operation counters:

| Algorithm | Time vs explored nodes | Time vs collision calls | Time vs collision calls × rectangle count |
|---|---:|---:|---:|
| A* (R=100, n=360) | 0.607 | 0.685 | 0.938 |
| RRT (n=3,600) | 0.933 | 0.574 | 0.034 |
| PRM (n=3,600) | -0.411 | 0.527 | 0.701 |

The product in the last column is an upper-bound work proxy, not a count of
rectangle tests. Collision checks are function calls and can return early.
RRT time tracks tree growth more closely than collision-call volume here;
PRM's explored-node counter is nearly configuration-defined and is not a
useful predictor by itself. These correlations do not prove causation.

#### Fair path-length comparison on common maps

Only the 152 maps where A* at R=100 and at least one RRT and PRM seed each
produced a validated route are included. RRT and PRM path lengths are first
averaged across their successful seeds within each map, then the map means
receive equal weight. The SD below is across those 152 map means.

| Algorithm | Common maps | Successful runs on those maps | Equal-map mean, map units (mean ± SD across map means) |
|---|---:|---:|---:|
| A* (R=100) | 152 | 152 | 1,500.37 ± 1,127.83 |
| RRT | 152 | 1,334 | 2,284.49 ± 1,314.21 |
| PRM | 152 | 1,330 | 1,762.99 ± 1,154.42 |

For context, pooling successful stochastic runs instead gives RRT
1,962.33 ± 646.25 and PRM 1,743.48 ± 1,228.06 map units; those pooled means
weight maps according to their number of successful seeds and are not the
primary fair comparison. Failed runs have no path length and are excluded,
not assigned a synthetic value.

#### Geometry oracle and failure classification

The independent connectivity check found a path for 310 maps and no path for
50. Across the 8,640 original runs, the outcome classification is:

| Category | Runs | Interpretation |
|---|---:|---|
| Valid success | 4,602 | Returned path independently passed geometry validation |
| Confirmed geometric path absence | 1,187 | Oracle says disconnected and planner returned `no_path` |
| A* resolution graph exhausted | 57 | Geometric path exists, but this finite grid search exhausted |
| RRT iteration limit exhausted | 1,761 | Geometric path exists, but the configured iteration budget ended |
| PRM sampled roadmap exhausted | 969 | Geometric path exists, but the finite sampled graph had no route |
| Timeout | 64 | 5-second limit reached; root cause remains undetermined |

The 13 runs on disconnected maps that timed out remain in the timeout category;
they are not counted as confirmed absence. For connected maps, the table names
the observed termination mechanism, not a proven deeper cause.

#### PRM multi-query reuse

The new experiment covers 30 existing maps (10 per type), five distinct,
oracle-connected query pairs per map, and ten matched roadmap seeds. This gives
1,500 paired queries / 3,000 recorded runs. Statuses were identical between
conditions: 1,322 successes and 178 finite-roadmap `no_path` outcomes, with no
timeouts.

| Map type | Rebuild per query, mean ms | Reuse amortized per query, mean ms | Cold build + query, mean ms | Warm query only, mean ms | Speedup |
|---|---:|---:|---:|---:|---:|
| Open | 243.82 | 50.26 | 246.96 | 1.079 | 4.85× |
| Narrow passage | 222.54 | 45.84 | 226.10 | 0.776 | 4.85× |
| Maze | 161.76 | 33.04 | 162.74 | 0.619 | 4.90× |
| **All** | **209.37** | **43.05** | **211.93** | **0.825** | **4.86×** |

Across all paired queries, reuse reduced mean per-query time by 79.44%.
Rebuild and reuse returned exactly matching statuses and successful path
lengths for each matched query. The cold reuse query includes construction;
the amortized time divides that one construction cost across five queries.
This result is limited to 20%-density maps and the tested connected query
pairs, sample count, and seeds.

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
4. **PRM roadmap reuse reduces repeated-query cost:** the historical
   three-map experiment found lower mean warm-query time for all 30 map/seed
   units (`p = 1.86 × 10⁻⁹`). The new 30-map multi-query experiment measured a
   4.86× lower amortized per-query mean; this is reported descriptively, without
   a new significance test.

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

The supplemental analysis generates six additional PNGs:

- ![A* resolution runtime](benchmark-results/final-report-20261202/analysis/figures/01_astar_resolution_runtime.png)
- ![A* theoretical and measured scaling](benchmark-results/final-report-20261202/analysis/figures/02_astar_theory_vs_measured_scaling.png)
- ![Runtime versus collision calls](benchmark-results/final-report-20261202/analysis/figures/02_runtime_vs_collision_calls.png)
- ![Common-map path lengths](benchmark-results/final-report-20261202/analysis/figures/03_common_success_path_lengths.png)
- ![Geometry and failure categories](benchmark-results/final-report-20261202/analysis/figures/04_geometry_and_failure_categories.png)
- ![PRM multi-query reuse](benchmark-results/final-report-20261202/analysis/figures/06_prm_multiquery_reuse.png)
