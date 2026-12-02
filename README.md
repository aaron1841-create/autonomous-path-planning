# 자율주행 2D 경로 계획 비교

1000×1000 정적 지도에서 C로 구현한 A*, RRT, PRM을 비교하고, 저장된 실험 경로와 측정값을 정적 웹사이트에서 살펴보는 프로젝트입니다. 차량은 점 질점(point robot)으로 모델링하며 크기·조향·동역학은 다루지 않습니다. 자세한 실험 정의는 [SPEC.md](SPEC.md), 데이터 검증과 결과 해석은 [ANALYSIS.md](ANALYSIS.md)를 참고하세요.

## 알고리즘 개요

- **A\***: 8방향 격자에서 유클리드 이동 비용과 휴리스틱으로 경로를 탐색합니다. 해상도는 지도 한 축의 셀 수이며 기본 비교는 100입니다.
- **RRT**: 자유 공간에서 무작위 표본을 뽑고 가장 가까운 트리 노드를 정해진 간격만큼 확장합니다.
- **PRM**: 자유 공간 표본으로 도로망을 만들고, 가까운 이웃을 충돌 검사로 연결한 뒤 Dijkstra로 질의 경로를 찾습니다.

모든 알고리즘은 같은 지도·출발점·목적지에서 실행되고, 직사각형 장애물에 대한 공통 충돌 모델을 사용합니다. 주요 기본 비교 설정은 A* 해상도 100, RRT step size 50 / 최대 20,000회, PRM N=1,000 / k=30입니다.

## 실행 및 테스트

Codespaces에서는 저장소를 열고 터미널에서 실행합니다. 로컬에서는 Git과 Docker가 필요합니다.

```sh
docker compose up -d
docker compose exec lab bash
make test
```

벤치마크 실행 파일은 `make src/benchmark.out`로 빌드합니다. 이미 저장된 실험을 다시 실행할 필요 없이 아래 분석·웹사이트 생성 명령으로 결과를 확인할 수 있습니다.

## 실험 데이터와 재현

전체 평가 데이터는 `benchmark-results/full-recommended-20261130-0502/`에 있습니다. 총 8,640회(360개 지도 × 지도당 24회)를 실행했으며, 이 프로젝트의 웹사이트 생성은 기존 CSV/JSON을 사용하고 전체 벤치마크를 재실행하지 않습니다.

분석 그래프를 다시 만들려면 선택 의존성을 설치하고 실행합니다.

```sh
python3 -m pip install -r requirements-analysis.txt
python3 scripts/plot_results.py
```

사이트에서 쓰는 압축 JSON과 그래프 사본은 다음 명령으로 생성합니다. A* 해상도 100 및 RRT/PRM의 10개 시드 경로를 원본 실행 JSON에서 읽고, 각 지도는 선택 시에만 브라우저가 가져옵니다.

```sh
python3 scripts/build_site_data.py
```

튜닝 데이터와 PRM 재사용 보조 실험도 저장소에 포함되어 있습니다. 재사용 실험을 같은 지도·시드 조건으로 반복하려면 별도 출력 디렉터리를 사용합니다.

```sh
make src/benchmark.out
python3 scripts/benchmark_prm_reuse.py \
  --output-dir benchmark-results/prm-reuse-repeat \
  --legacy-same-endpoints
python3 scripts/plot_results.py \
  --reuse-dir benchmark-results/prm-reuse-repeat
```

최종 보고서용 추가 분석은 기준 8,640회 데이터를 읽기만 하며, 신규 PRM 재사용 실험과 산출물은 별도 디렉터리에 저장합니다. 20% 밀도의 지도 유형별 10개 지도에서 지도마다 기하학적으로 연결된 서로 다른 질의 5개를 사용하고, 10개 도로망 시드마다 재구축과 재사용 조건을 짝지어 비교합니다.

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

이미 결과 디렉터리가 있으면 덮어쓰지 않습니다. 재현 실행은 두 명령의 출력 경로를 새 이름으로 함께 변경하세요. 분석 디렉터리에는 연결성 판정·실패 분류·복잡도와 실제 작업량 비교·공통 성공 지도 경로 통계의 CSV/JSON 및 PNG가 생성됩니다. 방법과 한계는 [ANALYSIS.md](ANALYSIS.md)에 있습니다.

전체 벤치마크를 새로 실행하는 명령은 아래와 같습니다. 5초 제한 기준 계산 시간만 최대 약 12시간이므로, 저장된 데이터가 있는 경우 실행하지 마세요.

```sh
python3 scripts/benchmark.py \
  --mode full \
  --output-dir benchmark-results/full-new-run
```

## 주요 결과

전체 데이터에서 성공 4,602회(53.26%), `no_path` 3,974회, timeout 64회였습니다. A*의 기본 비교는 해상도 100이며, 아래 시간 평균은 성공과 실패를 모두 포함합니다. 경로 길이는 성공한 실행만 집계합니다.

| 알고리즘 | 성공률 | 전체 실행 시간 평균 | 성공 경로 길이 평균 |
|---|---:|---:|---:|
| A* (resolution 100) | 86.1% | 180.32 ms | 3,309.66 |
| RRT | 37.2% | 321.03 ms | 1,962.26 |
| PRM | 59.2% | 223.96 ms | 3,384.95 |

RRT의 성공 경로 평균은 성공한 실행만의 값이므로 성공률과 함께 해석해야 합니다. 세 알고리즘이 모두 성공한 동일 지도 152개에서 확률적 알고리즘의 성공 실행을 지도별로 먼저 평균하고, 지도마다 같은 가중치를 주면 다음과 같습니다.

| 알고리즘 | 공통 성공 지도 | 성공 경로 수 | 지도별 평균 경로 길이 (평균 ± 표준편차) |
|---|---:|---:|---:|
| A* (resolution 100) | 152 | 152 | 1,500.37 ± 1,127.83 |
| RRT | 152 | 1,334 | 2,284.49 ± 1,314.21 |
| PRM | 152 | 1,330 | 1,762.99 ± 1,154.42 |

선택 설정의 구현 기반 시간복잡도는 A* `O(R² log R + C·M)`, RRT `O(I² + I·M)`, PRM `O(N²k + Nk log(Nk) + NkM + Nk log N)`입니다. A* 격자 해상도 50에서 400으로 높일 때 측정 평균 시간은 26.07 ms에서 2,507.53 ms(96.18배)로 증가했고, 400 해상도 360회 중 64회는 5초 제한에 도달했습니다. `C`는 충돌 함수 호출 수이며, 실제 직사각형 교차 검사의 수가 아닙니다.

기존 단일 시작·목표 재사용 실험 데이터는 그대로 보존했습니다. 새로 추가한 30개 지도·1,500개 짝비교 질의에서는 매번 재구축이 평균 209.37 ms, 도로망 재사용이 질의당 상각 43.05 ms(4.86×)였습니다. 결과 해석과 한계는 [ANALYSIS.md](ANALYSIS.md)에 있습니다.

별도 튜닝 표본에서는 RRT 반복 상한 20,000회가 5/9 성공(평균 610.36 ms), 50,000회가 6/9 성공(2,133.96 ms)이었고, PRM N=1,000/k=30은 8/9 성공(222.49 ms)이었습니다. 표본이 작으므로 보편적인 최적 매개변수라는 뜻은 아닙니다.

## 정적 웹사이트

브라우저에서 직접 `docs/index.html`을 열지 말고 로컬 HTTP 서버를 실행합니다.

```sh
python3 -m http.server 8000 --directory docs
```

Codespaces에서는 **Ports** 탭에서 8000 포트를 열고 **Open in Browser**를 선택합니다. 로컬에서는 `http://localhost:8000`에 접속합니다. 실행 중지 시 터미널에서 `Ctrl+C`를 누릅니다.

사이트는 지도 유형·밀도·번호와 RRT/PRM 시드를 선택하고, 같은 지도에서 세 경로와 실제 측정 지표를 비교합니다. 재생·일시정지·초기화 및 배속을 지원하고 성공 경로만 저장된 좌표를 따라 움직입니다. 실패는 상태로 표시하며 가짜 경로나 성공 측정값을 만들지 않습니다. 성능 그래프와 PRM 재사용 실험 결과도 포함됩니다.

GitHub Pages로 게시하려면 저장소 **Settings → Pages**에서 배포 원본을 `Deploy from a branch`로 선택하고, 게시 브랜치의 폴더를 `/docs`로 지정합니다. 사이트는 외부 런타임 라이브러리 없이 정적으로 동작합니다. 경로 재생은 저장된 결과의 시각화이며 브라우저에서 알고리즘을 다시 실행하지 않습니다.
