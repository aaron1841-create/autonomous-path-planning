# 최종 보고서용 실험 결과 및 제출 전 검증

## 1. 데이터 보존 및 검증 상태

기존 전체 벤치마크는 [원본 데이터 디렉터리](benchmark-results/full-recommended-20261130-0502/)에 보존되어 있다. 저장소에 추적된 해당 디렉터리의 파일 9,003개를 `HEAD`와 비교했을 때 변경 사항이 없었고, 분석에서도 기존 결과 8,640행과 지도 360개를 읽었다. 기존 데이터는 재실행하거나 덮어쓰지 않았다.

추가 PRM 실험의 계획된 실행 수는 다음과 같다.

```text
지도 30개(유형별 10개) × 도로망 시드 10개 × 지도별 질의 5개 × 조건 2개
= 3,000회
```

실제 [결과 CSV](benchmark-results/final-report-20261202/prm-reuse-multiquery/results.csv)는 헤더 제외 3,000행이며, 재구축 1,500행과 재사용 1,500행으로 구성된다. 지도 30개, 시드 10개, 질의 인덱스 5개, 조건 2개 조합의 고유 키는 3,000개로 중복과 누락이 없었다. [질의쌍 매니페스트](benchmark-results/final-report-20261202/prm-reuse-multiquery/query_pairs.csv)는 지도별 5개, 총 150개이며, 지도/질의 중복과 endpoint 쌍 중복은 없었다. 150개 모두 독립 기하 검사에서 연결된 것으로 확인했다. 유형별 지도 수는 open 10, narrow 10, maze 10이다.

## 2. 복잡도와 실제 측정 비교

아래 복잡도는 현재 구현의 최악 경우를 설명하며, 측정 시간은 원본 8,640회 데이터의 선택 설정을 사용한다. 평균은 성공과 실패를 모두 포함하고, 표준편차는 표본 표준편차다. `M`은 직사각형 장애물 수, `C`는 충돌 함수 호출 수, `R`은 A* 격자 해상도, `I`는 RRT 반복 상한, `N`은 PRM 표본 수, `k`는 이웃 수다.

| 알고리즘 및 설정 | 구현 기반 시간복잡도 | 실행 / 성공 | 실행 시간 평균 ± SD (ms) | 탐색 노드 평균 | 충돌 함수 호출 평균 |
|---|---|---:|---:|---:|---:|
| A*, R=100 | `O(R² log R + C·M)` | 360 / 310 | 180.32 ± 147.50 | 3,644.5 | 17,489.4 |
| RRT, I=20,000 | `O(I² + I·M)` | 3,600 / 1,339 | 321.03 ± 318.28 | 2,645.7 | 25,145.7 |
| PRM, N=1,000, k=30 | `O(N²k + Nk log(Nk) + NkM + Nk log N)` | 3,600 / 2,131 | 223.96 ± 73.21 | 1,587.6 | 18,138.5 |

| A* 해상도 | 격자 노드 수 | 격자 크기 비율 | 확장 노드 평균 | 실행 시간 평균 (ms) | 시간 비율 | timeout / 360 |
|---:|---:|---:|---:|---:|---:|---:|
| 50 | 2,500 | 1× | 558.0 | 26.07 | 1× | 0 |
| 100 | 10,000 | 4× | 3,644.5 | 180.32 | 6.92× | 0 |
| 200 | 40,000 | 16× | 13,671.2 | 698.28 | 26.78× | 0 |
| 400 | 160,000 | 64× | 50,443.3 | 2,507.53 | 96.18× | 64 |

A*의 격자 크기와 실제 탐색량·실행 시간은 해상도가 높아질수록 증가했다. 해상도 400 실행의 64회 timeout은 모두 5초 시간 제한 조건에서 발생했다. 기준 데이터에서 RRT와 PRM은 timeout이 없었지만, 각각 반복 상한과 유한 도로망으로 인해 연결 가능한 지도에서도 경로를 찾지 못한 실행이 있었다. 세 알고리즘의 노드·충돌 카운터는 내부 동작이 달라 직접 동등한 연산 단위로 보기는 어렵다. 특히 충돌 카운터는 장애물별 교차 검사 횟수가 아니라 충돌 함수 호출 횟수다.

## 3. 공통 성공 지도 경로 길이

세 알고리즘이 모두 검증된 경로를 반환한 동일 지도는 **152개**였다. A*는 해당 지도마다 한 번 실행됐다. RRT와 PRM은 각 지도의 성공 시드 경로를 먼저 평균하고, 그 지도별 평균에 동일한 가중치를 부여했다. 표준편차는 152개 지도별 평균값 사이의 표본 표준편차다.

| 알고리즘 | 공통 지도 수 | 해당 지도에서 성공한 실행 수 | 지도별 평균 경로 길이 ± SD (지도 단위) |
|---|---:|---:|---:|
| A* (R=100) | 152 | 152 | 1,500.37 ± 1,127.83 |
| RRT | 152 | 1,334 | 2,284.49 ± 1,314.21 |
| PRM | 152 | 1,330 | 1,762.99 ± 1,154.42 |

실패 실행에는 경로 길이를 부여하지 않았다. 따라서 이 결과는 공통 성공 지도에서의 경로 길이를 비교하며, 성공률이나 실패 비용을 포함한 종합적인 알고리즘 순위는 아니다. 지도별 집계와 pooled 통계는 [경로 요약 CSV](benchmark-results/final-report-20261202/analysis/common_success_path_summary.csv)에 있다.

## 4. 독립 연결성 판정과 실패 분류

좌표 압축으로 직사각형 경계와 지도 경계에 따른 자유 공간 셀을 만들고, 자유 셀의 연결 요소로 출발점과 목적점의 연결성을 판정했다. 이 방식은 현재 명시된 **정적 점 로봇 및 닫힌 직사각형 장애물 모델**에서 정확한 연결성 검사다. 차량 크기, 안전 여유 폭, 조향 제약, 동역학은 포함하지 않는다.

| 기하학 판정 또는 실행 결과 | 지도 / 실행 수 | 해석 |
|---|---:|---|
| 기하학적 경로 존재 | 지도 310개 | 출발점과 목적점이 같은 자유 공간 연결 요소 |
| 기하학적 경로 부재 | 지도 50개 | 자유 공간 연결 요소가 다르거나 endpoint가 유효하지 않음 |
| 유효한 성공 | 4,602회 | 반환 경로가 독립 경로 검증을 통과 |
| 확인된 기하학적 경로 부재 | 1,187회 | 연결성 오라클이 단절을 판정했고 실행은 `no_path` |
| A* 해상도 그래프 소진 | 57회 | 연속 기하 경로는 있으나 유한 격자 탐색이 종료 |
| RRT 반복 제한 소진 | 1,761회 | 연속 기하 경로는 있으나 설정된 반복 한도까지 미발견 |
| PRM 표본 도로망 소진 | 969회 | 연속 기하 경로는 있으나 유한 도로망에서 미발견 |
| Timeout | 64회 | 5초 제한 도달, 근본 원인 미확정 |

경로가 없는 50개 지도에 해당하는 1,200회 알고리즘 실행 중 13회는 timeout이어서 `확인된 기하학적 경로 부재`에 포함하지 않고 timeout으로 남겼다. 연결된 지도에서 분류한 것은 관측된 종료 메커니즘이지 더 깊은 원인의 확증은 아니다. 실행별 분류는 [실행 결과 CSV](benchmark-results/final-report-20261202/analysis/run_outcomes.csv), 지도별 판정은 [연결성 CSV](benchmark-results/final-report-20261202/analysis/map_connectivity.csv)에 기록했다.

## 5. PRM 다중 질의 도로망 재사용

재사용과 재구축은 동일한 지도·질의 endpoint·PRM 설정(N=1,000, k=30)·시드에서 짝지었다. 두 조건 모두 5초 제한을 사용했다. 재구축은 각 실행의 도로망 구축과 질의를 합해 5초, 재사용은 도로망 구축과 각 질의에 각각 5초 제한을 적용했다.

성공은 양쪽 조건 모두 **1,322/1,500회(88.13%)**, `no_path`는 각각 178회, timeout은 0회였다. 모든 질의는 독립 오라클에서 연결 가능하다고 판정됐으므로 `no_path`는 기하학적 경로 부재가 아니라 해당 유한 PRM 도로망에서 경로를 찾지 못한 결과다.

| 측정 항목 | 실제 측정값 |
|---|---:|
| 도로망 구축 시간 평균 (300개 도로망) | 211.148 ms |
| 질의 처리 시간 평균 (1,500개 질의, 구축 시간 제외) | 0.817 ms |
| 재사용의 첫 질의 처리 시간 평균 (구축 시간 제외, 300개) | 0.787 ms |
| 재사용의 후속 질의 처리 시간 평균 (1,200개) | 0.825 ms |
| 첫 구축과 질의를 합친 평균 시간 | 211.935 ms |
| 매번 재구축하는 질의당 평균 시간 | 209.371 ms |
| 구축비용을 5개 질의에 상각한 재사용 평균 | 43.047 ms / 질의 |
| 질의당 평균 시간 감소 | 79.44% (4.86×) |

상각 재사용 시간은 평균 도로망 구축 시간의 1/5과 다섯 질의의 query-only 시간을 반영한다. 상태 및 성공 경로 길이는 짝지은 재구축/재사용 실행에서 일치했다. 유형별 집계는 [PRM 재사용 요약 CSV](benchmark-results/final-report-20261202/analysis/prm_multiquery_reuse_summary.csv), 원시 실행은 [실험 결과 CSV](benchmark-results/final-report-20261202/prm-reuse-multiquery/results.csv)에 저장했다.

## 6. 재현 명령어

저장소 루트에서 아래 명령을 실행한다. 결과 폴더가 이미 있으면 실험 스크립트가 덮어쓰지 않으므로, 재실행 시 두 출력 경로를 새 폴더명으로 바꾼다.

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

지도별 질의 endpoint는 저장된 지도 정보로부터 결정적으로 생성되며 실험 설정과 endpoint manifest가 결과 디렉터리에 기록된다. 기존 데이터의 복잡도·경로·실패 분석만 다시 생성하려면 PRM 실험 명령은 생략하고 분석기 입력으로 기존 [실험 결과 디렉터리](benchmark-results/final-report-20261202/prm-reuse-multiquery/)를 지정한다.

## 7. 제출 전 상태 및 파일 목록

- 현재 브랜치: `feature/final-report-analysis`.
- 기준 데이터: 추적된 9,003개 파일이 `HEAD`와 동일하고, 분석 대상 CSV는 기존 8,640행이다.
- 변경된 기존 파일: [README.md](README.md), [ANALYSIS.md](ANALYSIS.md), [scripts/benchmark.py](scripts/benchmark.py), [scripts/benchmark_prm_reuse.py](scripts/benchmark_prm_reuse.py), [src/benchmark.c](src/benchmark.c), [tests/test_benchmark.py](tests/test_benchmark.py).
- 추가된 구현·테스트 파일: [scripts/analyze_final_report.py](scripts/analyze_final_report.py), [scripts/rectilinear_connectivity.py](scripts/rectilinear_connectivity.py), [tests/test_final_report_analysis.py](tests/test_final_report_analysis.py), [tests/test_rectilinear_connectivity.py](tests/test_rectilinear_connectivity.py).
- 추가 산출물: [PRM 다중 질의 실험 디렉터리](benchmark-results/final-report-20261202/prm-reuse-multiquery/), [분석 CSV·JSON·PNG 디렉터리](benchmark-results/final-report-20261202/analysis/).
- 검증: `make test` 통과(C 94개 검사, Python 28개 테스트), `git diff --check` 통과.
- 이 보고서: [FINAL_REPORT_RESULTS.md](FINAL_REPORT_RESULTS.md).

커밋, push, merge는 수행하지 않았다. 측정 범위와 모델링 가정의 한계는 위 절에 명시했으며, 관측하지 않은 결과는 추가하거나 추정 실측값으로 기록하지 않았다.
