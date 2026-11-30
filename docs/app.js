"use strict";

const ALGORITHMS = [
  { id: "astar", label: "A*", subtitle: "GRID SEARCH", color: "#45b7f4" },
  { id: "rrt", label: "RRT", subtitle: "RANDOM TREE", color: "#f5a65b" },
  { id: "prm", label: "PRM", subtitle: "ROADMAP", color: "#64d9a1" },
];
const KIND_LABELS = { open: "개방형", narrow: "좁은 통로", maze: "미로형" };
const STATUS_LABELS = {
  success: "성공",
  no_path: "경로 없음",
  timeout: "시간 초과",
  invalid_path: "잘못된 경로",
  execution_error: "실행 오류",
};
const BASE_SPEED = 500;
const state = {
  index: null,
  map: null,
  runs: null,
  animations: null,
  elapsedSeconds: 0,
  speed: 1,
  playing: false,
  frameId: null,
  previousFrame: null,
  loadToken: 0,
  canvases: new Map(),
};

const elements = {
  kind: document.querySelector("#map-kind"),
  density: document.querySelector("#map-density"),
  number: document.querySelector("#map-number"),
  seed: document.querySelector("#run-seed"),
  speed: document.querySelector("#playback-speed"),
  play: document.querySelector("#play-button"),
  reset: document.querySelector("#reset-button"),
  meta: document.querySelector("#map-meta"),
  error: document.querySelector("#site-error"),
  grid: document.querySelector("#comparison-grid"),
  reuseMetrics: document.querySelector("#reuse-metrics"),
  reuseNote: document.querySelector("#reuse-sample-note"),
};

function formatNumber(value, digits = 2) {
  if (value === null || value === undefined || !Number.isFinite(Number(value))) return "—";
  return new Intl.NumberFormat("en-US", { maximumFractionDigits: digits }).format(Number(value));
}

function statusLabel(status) {
  return STATUS_LABELS[status] || `실행 상태: ${status}`;
}

function selectedMapEntry() {
  return state.index.maps.find((entry) =>
    entry.kind === elements.kind.value
      && String(entry.target_density_percent) === elements.density.value
      && String(entry.number) === elements.number.value
  );
}

function populateMapNumbers() {
  const entries = state.index.maps.filter((entry) =>
    entry.kind === elements.kind.value
      && String(entry.target_density_percent) === elements.density.value
  );
  elements.number.replaceChildren(...entries.map((entry) => {
    const option = document.createElement("option");
    option.value = String(entry.number);
    option.textContent = String(entry.number).padStart(3, "0");
    return option;
  }));
}

function createPanel(algorithm, run) {
  const article = document.createElement("article");
  article.className = "planner-card";
  article.dataset.algorithm = algorithm.id;

  const head = document.createElement("div");
  head.className = "planner-head";
  const title = document.createElement("div");
  title.className = "planner-title";
  const name = document.createElement("strong");
  name.textContent = algorithm.label;
  const subtitle = document.createElement("span");
  subtitle.textContent = algorithm.subtitle;
  title.append(name, subtitle);

  const status = document.createElement("span");
  status.className = `status-pill${run.status === "success" ? "" : " failure"}`;
  status.textContent = statusLabel(run.status);
  head.append(title, status);

  const canvasWrap = document.createElement("div");
  canvasWrap.className = "planner-canvas-wrap";
  const canvas = document.createElement("canvas");
  canvas.className = "planner-canvas";
  canvas.setAttribute("role", "img");
  canvas.setAttribute("aria-label", `${algorithm.label}가 탐색한 경로와 지도 장애물`);
  const overlay = document.createElement("div");
  overlay.className = "failure-overlay";
  overlay.hidden = run.status === "success";
  const failureTitle = document.createElement("strong");
  failureTitle.textContent = statusLabel(run.status);
  const failureText = document.createElement("span");
  failureText.textContent = "유효한 성공 경로가 없어 경로선과 차량 애니메이션을 표시하지 않습니다.";
  overlay.append(failureTitle, failureText);
  canvasWrap.append(canvas, overlay);

  const metrics = document.createElement("div");
  metrics.className = "metric-grid";
  const memoryMiB = run.additional_memory_bytes === null
    ? null
    : run.additional_memory_bytes / (1024 * 1024);
  const values = [
    ["실행 시간", `${formatNumber(run.execution_time_ms)} ms`],
    ["경로 길이", run.status === "success" ? formatNumber(run.path_length) : "—"],
    ["탐색 노드", formatNumber(run.explored_nodes, 0)],
    ["충돌 검사", formatNumber(run.collision_checks, 0)],
    ["추가 메모리", memoryMiB === null ? "—" : `${formatNumber(memoryMiB, 3)} MiB`],
    ["실행 설정", algorithm.id === "astar" ? "해상도 100" : `seed ${run.seed}`],
  ];
  for (const [label, value] of values) {
    const cell = document.createElement("div");
    cell.className = "run-metric";
    const caption = document.createElement("span");
    caption.textContent = label;
    const result = document.createElement("strong");
    result.textContent = value;
    cell.append(caption, result);
    metrics.append(cell);
  }

  article.append(head, canvasWrap, metrics);
  state.canvases.set(algorithm.id, canvas);
  return article;
}

function mapPoint(point, transform) {
  return [transform.x + point[0] * transform.scale, transform.y + (transform.height - point[1]) * transform.scale];
}

function routePosition(animation, distance) {
  const { points, cumulative, total } = animation;
  if (points.length === 0) return null;
  if (distance >= total) {
    const [x, y] = points[points.length - 1];
    const [px, py] = points[Math.max(0, points.length - 2)];
    return { point: [x, y], direction: [x - px, py - y] };
  }
  let segment = 1;
  while (segment < cumulative.length && cumulative[segment] < distance) segment += 1;
  const startDistance = cumulative[segment - 1];
  const segmentDistance = cumulative[segment] - startDistance;
  const fraction = segmentDistance === 0 ? 0 : (distance - startDistance) / segmentDistance;
  const start = points[segment - 1];
  const end = points[segment];
  return {
    point: [start[0] + (end[0] - start[0]) * fraction, start[1] + (end[1] - start[1]) * fraction],
    direction: [end[0] - start[0], start[1] - end[1]],
  };
}

function buildAnimation(path) {
  if (!Array.isArray(path) || path.length < 2) return null;
  const cumulative = [0];
  for (let index = 1; index < path.length; index += 1) {
    const dx = path[index][0] - path[index - 1][0];
    const dy = path[index][1] - path[index - 1][1];
    cumulative.push(cumulative[index - 1] + Math.hypot(dx, dy));
  }
  return { points: path, cumulative, total: cumulative[cumulative.length - 1] };
}

function drawVehicle(context, position, transform, color) {
  if (!position) return;
  const [x, y] = mapPoint(position.point, transform);
  const [dx, dy] = position.direction;
  const angle = Math.atan2(dy, dx);
  context.save();
  context.translate(x, y);
  context.rotate(angle);
  context.fillStyle = "rgba(0, 0, 0, 0.52)";
  context.beginPath();
  context.ellipse(1, 2, 8, 5, 0, 0, Math.PI * 2);
  context.fill();
  context.fillStyle = color;
  context.strokeStyle = "#e8f0f8";
  context.lineWidth = 1;
  context.beginPath();
  context.moveTo(9, 0);
  context.lineTo(-5.5, -5);
  context.lineTo(-3.5, 0);
  context.lineTo(-5.5, 5);
  context.closePath();
  context.fill();
  context.stroke();
  context.restore();
}

function drawMap(canvas, algorithm, run) {
  if (!state.map) return;
  const rect = canvas.getBoundingClientRect();
  if (!rect.width || !rect.height) return;
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = Math.round(rect.width * ratio);
  canvas.height = Math.round(rect.height * ratio);
  const context = canvas.getContext("2d");
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, rect.width, rect.height);
  context.fillStyle = "#08131f";
  context.fillRect(0, 0, rect.width, rect.height);

  const padding = 13;
  const scale = Math.min((rect.width - padding * 2) / state.map.width, (rect.height - padding * 2) / state.map.height);
  const mapWidth = state.map.width * scale;
  const mapHeight = state.map.height * scale;
  const transform = {
    x: (rect.width - mapWidth) / 2,
    y: (rect.height - mapHeight) / 2,
    width: state.map.width,
    height: state.map.height,
    scale,
  };

  context.strokeStyle = "rgba(87, 118, 145, 0.13)";
  context.lineWidth = 0.7;
  for (let value = 0; value <= 1000; value += 100) {
    const [gridX] = mapPoint([value, 0], transform);
    const [, gridY] = mapPoint([0, value], transform);
    context.beginPath();
    context.moveTo(gridX, transform.y);
    context.lineTo(gridX, transform.y + mapHeight);
    context.stroke();
    context.beginPath();
    context.moveTo(transform.x, gridY);
    context.lineTo(transform.x + mapWidth, gridY);
    context.stroke();
  }

  context.fillStyle = "#263747";
  context.strokeStyle = "rgba(148, 174, 197, 0.16)";
  for (const [minX, minY, maxX, maxY] of state.map.obstacles) {
    const [x, y] = mapPoint([minX, maxY], transform);
    context.fillRect(x, y, (maxX - minX) * scale, (maxY - minY) * scale);
    context.strokeRect(x, y, (maxX - minX) * scale, (maxY - minY) * scale);
  }

  if (run.status === "success" && Array.isArray(run.path) && run.path.length > 1) {
    context.beginPath();
    run.path.forEach((point, index) => {
      const [x, y] = mapPoint(point, transform);
      if (index === 0) context.moveTo(x, y);
      else context.lineTo(x, y);
    });
    context.strokeStyle = algorithm.color;
    context.globalAlpha = 0.9;
    context.lineWidth = 2.2;
    context.lineJoin = "round";
    context.lineCap = "round";
    context.stroke();
    context.globalAlpha = 1;
  }

  const [startX, startY] = mapPoint(state.map.start, transform);
  const [goalX, goalY] = mapPoint(state.map.goal, transform);
  context.fillStyle = "#64d9a1";
  context.beginPath();
  context.arc(startX, startY, 5, 0, Math.PI * 2);
  context.fill();
  context.strokeStyle = "#e5fff2";
  context.lineWidth = 1;
  context.stroke();
  context.fillStyle = "#ff6e79";
  context.beginPath();
  context.arc(goalX, goalY, 5, 0, Math.PI * 2);
  context.fill();
  context.strokeStyle = "#fff0f1";
  context.stroke();

  const animation = state.animations?.[algorithm.id];
  if (run.status === "success" && animation) {
    const position = routePosition(animation, state.elapsedSeconds * BASE_SPEED * state.speed);
    drawVehicle(context, position, transform, algorithm.color);
  }
}

function drawAll() {
  for (const algorithm of ALGORITHMS) {
    const canvas = state.canvases.get(algorithm.id);
    const run = state.runs?.[algorithm.id];
    if (canvas && run) drawMap(canvas, algorithm, run);
  }
}

function updatePlaybackControls() {
  const hasRoute = ALGORITHMS.some((algorithm) =>
    state.runs?.[algorithm.id]?.status === "success"
      && state.runs[algorithm.id].path.length > 1
  );
  elements.play.disabled = !hasRoute;
  elements.reset.disabled = !state.runs;
  elements.play.innerHTML = state.playing
    ? '<span class="button-icon" aria-hidden="true">Ⅱ</span><span>일시정지</span>'
    : '<span class="button-icon" aria-hidden="true">▶</span><span>재생</span>';
}

function maximumAnimationSeconds() {
  const lengths = ALGORITHMS.map((algorithm) => state.animations?.[algorithm.id]?.total || 0);
  return Math.max(0, ...lengths) / (BASE_SPEED * state.speed);
}

function stopAnimation() {
  state.playing = false;
  state.previousFrame = null;
  if (state.frameId !== null) cancelAnimationFrame(state.frameId);
  state.frameId = null;
  updatePlaybackControls();
  drawAll();
}

function animate(timestamp) {
  if (!state.playing) return;
  if (state.previousFrame !== null) {
    state.elapsedSeconds += (timestamp - state.previousFrame) / 1000;
  }
  state.previousFrame = timestamp;
  const duration = maximumAnimationSeconds();
  if (state.elapsedSeconds >= duration) {
    state.elapsedSeconds = duration;
    stopAnimation();
    return;
  }
  drawAll();
  state.frameId = requestAnimationFrame(animate);
}

function startAnimation() {
  if (!ALGORITHMS.some((algorithm) => state.runs?.[algorithm.id]?.status === "success" && state.runs[algorithm.id].path.length > 1)) return;
  if (state.elapsedSeconds >= maximumAnimationSeconds()) state.elapsedSeconds = 0;
  state.playing = true;
  state.previousFrame = null;
  updatePlaybackControls();
  state.frameId = requestAnimationFrame(animate);
}

function updateMeta(entry) {
  elements.meta.replaceChildren();
  const marker = document.createElement("span");
  marker.className = "live-dot";
  marker.setAttribute("aria-hidden", "true");
  const description = document.createElement("span");
  description.textContent = `${entry.map_id}  /  ${KIND_LABELS[entry.kind]}  /  목표 ${entry.target_density_percent}% · 실제 ${formatNumber(entry.actual_density_percent, 2)}%  /  1000 × 1000`;
  elements.meta.append(marker, description);
}

async function loadSelectedMap() {
  if (!state.index) return;
  const token = ++state.loadToken;
  state.runs = null;
  state.animations = null;
  stopAnimation();
  state.canvases.clear();
  elements.grid.replaceChildren();
  elements.error.hidden = true;
  const entry = selectedMapEntry();
  if (!entry) {
    elements.error.textContent = "선택한 지도 조건의 데이터가 없습니다.";
    elements.error.hidden = false;
    return;
  }
  updateMeta(entry);
  try {
    const response = await fetch(`data/${entry.file}`);
    if (!response.ok) throw new Error(`지도 파일을 불러오지 못했습니다 (HTTP ${response.status}): ${entry.file}`);
    const payload = await response.json();
    if (token !== state.loadToken) return;
    state.map = payload.map;
    const seed = elements.seed.value;
    state.runs = {
      astar: payload.runs.astar["100"],
      rrt: payload.runs.rrt[seed],
      prm: payload.runs.prm[seed],
    };
    if (Object.values(state.runs).some((run) => !run)) {
      throw new Error("선택한 지도 또는 난수 시드에 필요한 실행 결과가 없습니다.");
    }
    state.animations = Object.fromEntries(
      ALGORITHMS.map((algorithm) => [
        algorithm.id,
        buildAnimation(state.runs[algorithm.id].path),
      ])
    );
    state.elapsedSeconds = 0;
    for (const algorithm of ALGORITHMS) {
      elements.grid.append(createPanel(algorithm, state.runs[algorithm.id]));
    }
    updatePlaybackControls();
    drawAll();
  } catch (error) {
    if (token !== state.loadToken) return;
    elements.error.textContent = `데이터 로딩 오류: ${error.message}`;
    elements.error.hidden = false;
    updatePlaybackControls();
  }
}

function renderReuseSummary(summary) {
  elements.reuseMetrics.replaceChildren();
  const metrics = [
    ["매 질의 새로 생성", `${formatNumber(summary.rebuild_mean_ms)} ms`, "평균 / query"],
    ["도로망 재사용", `${formatNumber(summary.reuse_amortized_mean_ms)} ms`, "상각 평균 / query"],
    ["재사용 이득", `${formatNumber(summary.speedup)}×`, "시간 기준 speedup"],
  ];
  for (const [label, value, note] of metrics) {
    const card = document.createElement("div");
    card.className = "metric-card";
    const title = document.createElement("span");
    title.textContent = label;
    const result = document.createElement("strong");
    result.textContent = value;
    const detail = document.createElement("small");
    detail.textContent = note;
    card.append(title, result, detail);
    elements.reuseMetrics.append(card);
  }
  elements.reuseNote.textContent =
    `총 ${summary.rows}회 기록 · 지도/시드 ${summary.matched_map_seed_pairs}쌍 · ` +
    `새 생성 ${summary.rebuild_successes}/${summary.runs_per_condition} 성공 · ` +
    `재사용 ${summary.reuse_successes}/${summary.runs_per_condition} 성공 · ` +
    `재사용 후속 질의 평균 ${formatNumber(summary.reuse_warm_query_mean_ms)} ms`;
}

async function initialize() {
  try {
    const [indexResponse, reuseResponse] = await Promise.all([
      fetch("data/index.json"),
      fetch("data/prm-reuse-summary.json"),
    ]);
    if (!indexResponse.ok) throw new Error(`지도 목록을 불러오지 못했습니다 (HTTP ${indexResponse.status}).`);
    if (!reuseResponse.ok) throw new Error(`PRM 재사용 결과를 불러오지 못했습니다 (HTTP ${reuseResponse.status}).`);
    state.index = await indexResponse.json();
    renderReuseSummary(await reuseResponse.json());
    populateMapNumbers();
    for (let seed = 1; seed <= 10; seed += 1) {
      const option = document.createElement("option");
      option.value = String(seed);
      option.textContent = String(seed);
      elements.seed.append(option);
    }
    await loadSelectedMap();
  } catch (error) {
    elements.error.textContent = `초기 데이터 로딩 오류: ${error.message}`;
    elements.error.hidden = false;
    elements.meta.textContent = "데이터를 불러오지 못했습니다.";
  }
}

elements.kind.addEventListener("change", () => {
  if (!state.index) return;
  populateMapNumbers();
  loadSelectedMap();
});
elements.density.addEventListener("change", () => {
  if (!state.index) return;
  populateMapNumbers();
  loadSelectedMap();
});
elements.number.addEventListener("change", loadSelectedMap);
elements.seed.addEventListener("change", loadSelectedMap);
elements.speed.addEventListener("change", () => {
  state.speed = Number(elements.speed.value);
  drawAll();
});
elements.play.addEventListener("click", () => {
  if (state.playing) stopAnimation();
  else startAnimation();
});
elements.reset.addEventListener("click", () => {
  stopAnimation();
  state.elapsedSeconds = 0;
  drawAll();
});
window.addEventListener("resize", drawAll);
initialize();
