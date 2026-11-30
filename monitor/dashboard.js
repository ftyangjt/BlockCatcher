"use strict";

const byId = id => document.getElementById(id);
const text = (id, value) => {
  const element = byId(id);
  const next = String(value);
  if (element.textContent !== next) element.textContent = next;
};
const numeric = (value, digits = 2) => Number.isFinite(value) ? value.toFixed(digits) : "—";
const vector = value => Array.isArray(value) && value.length === 3 ? value.map(item => numeric(item)).join(" / ") : "—";
const stamp = report => report?.stamp ? report.stamp.sec + report.stamp.nanosec / 1e9 : null;

let snapshot = null;
let receivedAt = 0;
let runId = null;
let view = "overlay";
let previousPose = null;
let poseKey = null;
let trail = [];
let segment = 0;
let follow = true;
let zoom = 54;
let center = { x: 0, y: 0 };
let drag = null;
let currentOdomCubes = [];
let renderedTable = "";

const canvas = byId("plot");
const ctx = canvas.getContext("2d");

function isFresh(key) {
  const age = snapshot?.status[key]?.age_s;
  return age != null && age + (performance.now() - receivedAt) / 1000 < 2;
}

function indicator(id, value, state = "") {
  text(id, value);
  byId(id).dataset.state = state;
}

function updateStatuses(connected) {
  const connection = byId("connection");
  connection.dataset.state = connected ? "live" : "off";
  const connectionLabel = connected ? "Connected" : "Reconnecting";
  if (connection.lastElementChild.textContent !== connectionLabel) connection.lastElementChild.textContent = connectionLabel;
  const rgb = isFresh("rgb");
  const depth = isFresh("depth");
  indicator("camera-status", rgb && depth ? "Live" : rgb ? "RGB only" : "Waiting", rgb && depth ? "live" : rgb ? "off" : "");
  text("camera-detail", rgb ? (depth ? "Color and registered depth" : "Waiting for aligned depth") : "Waiting for D455 frames");

  const detection = snapshot?.reports.camera_cubes;
  const modelReady = isFresh("camera_cubes");
  indicator("model-status", modelReady ? "Running" : detection ? "Stale" : "Waiting", modelReady ? "live" : detection ? "off" : "");
  text("model-detail", modelReady ? `${numeric(detection.inference_ms, 0)} ms inference` : "YOLO26");
  const odomReady = isFresh("odom_pose");
  const mapReady = isFresh("pose");
  indicator("glim-status", odomReady || mapReady ? "Live" : previousPose ? "Stale" : "Waiting", odomReady || mapReady ? "live" : previousPose ? "off" : "");
  text("glim-detail", odomReady ? "Odometry frame" : mapReady ? "Corrected map frame" : "Waiting for GLIM pose");

  const fusion = isFresh("odom_cubes") ? snapshot.reports.odom_cubes : null;
  const status = fusion?.transform_status;
  if (status === "transformed") {
    indicator("transform-status", "Transformed", "live");
    text("transform-detail", `Target frame · ${fusion.frame_id}`);
  } else if (status === "tf_unavailable") {
    indicator("transform-status", "TF unavailable", "off");
    text("transform-detail", `Waiting for ${fusion.source_frame_id} to ${fusion.frame_id}`);
  } else {
    indicator("transform-status", fusion ? "No 3D detections" : "Waiting");
    text("transform-detail", fusion ? "No camera-space result to transform" : "Waiting for odom reports");
  }

  for (const key of ["lidar", "imu"]) {
    const state = snapshot?.status[key];
    const live = isFresh(key);
    indicator(key, live ? `${numeric(state.hz, 1)} Hz` : state?.age_s != null ? "Stale" : "Waiting", live ? "live" : "");
  }
}

function updateFeed(kind, imageId, emptyId, metaId, waiting) {
  const image = byId(imageId);
  const empty = byId(emptyId);
  const data = snapshot?.images[kind];
  const live = data && isFresh(kind);
  if (live) {
    const url = `/api/image/${kind}?run=${snapshot.run_id}&frame=${data.seq}`;
    if (image.getAttribute("src") !== url) image.src = url;
    image.hidden = false;
    empty.hidden = true;
    text(metaId, `${data.width} × ${data.height}`);
  } else {
    image.hidden = true;
    empty.hidden = false;
    empty.textContent = data ? "Stream paused" : waiting;
    text(metaId, "—");
  }
}

function updateFeeds() {
  const raw = view === "rgb";
  text("color-caption", raw ? "Raw RGB" : "Segmentation overlay");
  updateFeed(view, "color-image", "color-empty", "color-meta", raw ? "Waiting for RGB" : "Waiting for segmentation");
  updateFeed("depth", "depth-image", "depth-empty", "depth-meta", "Waiting for depth");
  text("depth-limit", snapshot?.depth_max_m ?? 6);
}

function selectReport() {
  const camera = isFresh("camera_cubes") ? snapshot.reports.camera_cubes : null;
  const odom = isFresh("odom_cubes") ? snapshot.reports.odom_cubes : null;
  if (!camera) return odom;
  if (odom?.transform_status === "transformed" &&
      stamp(camera) != null && stamp(odom) != null && Math.abs(stamp(camera) - stamp(odom)) < 1 &&
      camera.instances.length > 0) return odom;
  return camera;
}

function cell(value, detail) {
  const element = document.createElement("td");
  element.textContent = value;
  if (detail) {
    const small = document.createElement("small");
    small.textContent = detail;
    element.append(small);
  }
  return element;
}

function updateDetections() {
  const report = selectReport();
  const instances = report?.instances ?? [];
  const reportTime = stamp(report);
  const source = report?.source_frame_id ?? report?.frame_id;
  currentOdomCubes = report?.transform_status === "transformed" ? instances.map(item => item.position_odom_m).filter(Boolean) : [];
  text("cube-count", instances.length);
  const time = reportTime != null && Number.isFinite(reportTime) ? new Date(reportTime * 1000).toLocaleTimeString() : "";
  text("detection-detail", report ? [source, time, `${numeric(report.inference_ms, 0)} ms inference`].filter(Boolean).join(" · ") : "Waiting for detections");
  const signature = JSON.stringify(report);
  if (renderedTable === signature) return;
  renderedTable = signature;

  const rows = [];
  instances.forEach((instance, index) => {
    const row = document.createElement("tr");
    const surface = instance.surface;
    const odomNormal = instance.surface_normal_odom;
    const cameraNormal = surface?.surface_normal_camera;
    const confidence = Number.isFinite(instance.confidence) ? `${numeric(100 * instance.confidence, 1)}%` : "—";
    const area = Number.isFinite(instance.area_ratio) ? `${numeric(100 * instance.area_ratio, 1)}% image mask` : "";
    const depthPixels = Number.isFinite(surface?.depth_pixel_count) ? `${surface.depth_pixel_count} depth pixels` : "";
    const normalFrame = odomNormal ? report.frame_id : cameraNormal ? "Camera optical" : "";
    const agreement = Number.isFinite(surface?.normal_inlier_fraction) ? ` · ${numeric(100 * surface.normal_inlier_fraction, 0)}% plane support` : "";
    row.append(cell(`Cube ${index + 1}`), cell(confidence, area), cell(vector(surface?.position_camera_m), depthPixels),
      cell(vector(instance.position_odom_m)), cell(vector(odomNormal ?? cameraNormal), normalFrame && normalFrame + agreement));
    rows.push(row);
  });
  if (!rows.length) {
    const row = document.createElement("tr");
    const empty = cell(report ? "No cubes detected in this frame." : "Waiting for the segmentation node.");
    empty.colSpan = 5;
    empty.className = "table-empty";
    row.append(empty);
    rows.push(row);
  }
  byId("cube-rows").replaceChildren(...rows);
}

function rememberPose() {
  const odomRecent = isFresh("odom_pose");
  const mapRecent = isFresh("pose");
  const pose = odomRecent || (!mapRecent && snapshot?.odom_pose) ? snapshot.odom_pose : snapshot?.pose;
  const seq = pose === snapshot?.odom_pose ? snapshot?.odom_seq : snapshot?.seq;
  if (!pose) return;
  const key = `${pose.frame}:${seq}`;
  if (key === poseKey) return;
  poseKey = key;
  if (previousPose?.frame !== pose.frame || pose.stamp - previousPose.stamp > 2) segment++;
  if (previousPose && (previousPose.frame !== pose.frame || previousPose.stamp > pose.stamp)) trail = [];
  previousPose = pose;
  trail.push({ ...pose, segment });
  if (trail.length > 20000) trail.shift();
}

function updatePose() {
  for (const axis of ["x", "y", "z", "roll", "pitch", "yaw"]) text(`pose-${axis}`, numeric(previousPose?.[axis]));
  const frame = previousPose?.frame;
  text("pose-frame", frame ? `${frame} frame${isFresh("odom_pose") || isFresh("pose") ? "" : " · last received"}` : "Waiting for localization");
  byId("export").disabled = trail.length === 0;
}

function drawPlot() {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const dpr = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  if (follow && previousPose) center = { x: previousPose.x, y: previousPose.y };
  const px = x => width / 2 + (x - center.x) * zoom;
  const py = y => height / 2 - (y - center.y) * zoom;
  const order = 10 ** Math.floor(Math.log10(52 / zoom));
  const step = [1, 2, 5, 10].map(value => value * order).find(value => value * zoom >= 50) ?? order * 10;
  const grid = (middle, size, project, draw) => {
    const low = Math.ceil((middle - size / (2 * zoom)) / step);
    const high = Math.floor((middle + size / (2 * zoom)) / step);
    for (let tick = low; tick <= high; tick++) {
      ctx.strokeStyle = tick === 0 ? "#4a5664" : "#252d38";
      ctx.beginPath();
      draw(project(tick * step));
      ctx.stroke();
    }
  };
  ctx.lineWidth = 1;
  grid(center.x, width, px, x => { ctx.moveTo(x, 0); ctx.lineTo(x, height); });
  grid(center.y, height, py, y => { ctx.moveTo(0, y); ctx.lineTo(width, y); });
  text("grid-label", `${Number(step.toPrecision(3))} m / grid`);

  ctx.strokeStyle = "#a9ef73";
  ctx.lineWidth = 2;
  ctx.beginPath();
  let prior = null;
  for (const point of trail) {
    if (prior === point.segment) ctx.lineTo(px(point.x), py(point.y));
    else ctx.moveTo(px(point.x), py(point.y));
    prior = point.segment;
  }
  ctx.stroke();

  if (!previousPose) return;
  if (previousPose.frame === snapshot?.reports.odom_cubes?.frame_id) {
    ctx.fillStyle = "#6abaff";
    for (const point of currentOdomCubes) {
      ctx.beginPath();
      ctx.arc(px(point[0]), py(point[1]), 4, 0, 2 * Math.PI);
      ctx.fill();
    }
  }
  ctx.save();
  ctx.translate(px(previousPose.x), py(previousPose.y));
  ctx.rotate(-previousPose.yaw * Math.PI / 180);
  ctx.fillStyle = isFresh("odom_pose") || isFresh("pose") ? "#a9ef73" : "#ffc881";
  ctx.beginPath();
  ctx.moveTo(11, 0);
  ctx.lineTo(-7, 6);
  ctx.lineTo(-4, 0);
  ctx.lineTo(-7, -6);
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

function render() {
  updateStatuses(snapshot != null && performance.now() - receivedAt < 2000);
  updateFeeds();
  updateDetections();
  updatePose();
  drawPlot();
}

function connect() {
  const scheme = location.protocol === "https:" ? "wss:" : "ws:";
  const socket = new WebSocket(`${scheme}//${location.host}/ws`);
  socket.onmessage = event => {
    const message = JSON.parse(event.data);
    if (runId !== message.run_id) {
      runId = message.run_id;
      poseKey = null;
      previousPose = null;
      trail = [];
      segment++;
    }
    snapshot = message;
    receivedAt = performance.now();
    rememberPose();
    render();
  };
  socket.onerror = () => socket.close();
  socket.onclose = () => {
    receivedAt = -Infinity;
    segment++;
    render();
    setTimeout(connect, 1500);
  };
}

for (const mode of ["rgb", "overlay"]) {
  byId(`show-${mode}`).onclick = () => {
    view = mode;
    for (const key of ["rgb", "overlay"]) byId(`show-${key}`).setAttribute("aria-pressed", String(key === mode));
    updateFeeds();
  };
}

function setFollow(value) {
  follow = value;
  byId("follow").setAttribute("aria-pressed", String(follow));
}

byId("follow").onclick = () => { setFollow(!follow); drawPlot(); };
byId("reset").onclick = () => {
  center = { x: 0, y: 0 };
  zoom = 54;
  setFollow(true);
  drawPlot();
};
byId("clear").onclick = () => {
  trail = [];
  segment++;
  updatePose();
  drawPlot();
};
byId("export").onclick = () => {
  if (!trail.length) return;
  const escapeCsv = value => `"${String(value).replaceAll('"', '""')}"`;
  const rows = trail.map(point => [point.stamp, point.x, point.y, point.z, point.yaw, escapeCsv(point.frame), point.segment].join(","));
  const data = ["timestamp_s,x_m,y_m,z_m,yaw_deg,frame,segment", ...rows].join("\n");
  const url = URL.createObjectURL(new Blob([data], { type: "text/csv;charset=utf-8" }));
  const link = document.createElement("a");
  link.href = url;
  link.download = "blockcatcher-trajectory.csv";
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
};

canvas.addEventListener("wheel", event => {
  event.preventDefault();
  zoom = Math.max(.2, Math.min(8000, zoom * Math.exp(-event.deltaY * .001)));
  drawPlot();
}, { passive: false });
canvas.onpointerdown = event => {
  drag = { x: event.clientX, y: event.clientY, center: { ...center } };
  canvas.setPointerCapture(event.pointerId);
  setFollow(false);
};
canvas.onpointermove = event => {
  if (!drag) return;
  center = { x: drag.center.x - (event.clientX - drag.x) / zoom, y: drag.center.y + (event.clientY - drag.y) / zoom };
  drawPlot();
};
canvas.onpointerup = canvas.onpointercancel = () => { drag = null; };
canvas.onkeydown = event => {
  if (event.key === "+" || event.key === "-") {
    event.preventDefault();
    zoom = Math.max(.2, Math.min(8000, zoom * (event.key === "+" ? 1.2 : 1 / 1.2)));
    drawPlot();
  }
};

new ResizeObserver(drawPlot).observe(canvas);
connect();
setInterval(() => { if (performance.now() - receivedAt > 600) render(); }, 500);
