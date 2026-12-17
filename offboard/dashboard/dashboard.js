"use strict";

const $ = (id) => document.getElementById(id);
const colors = {red: ["红块", "#f78476"], green: ["绿块", "#83df9d"], blue: ["蓝块", "#8ebcfc"]};
const colorCards = {};
let telemetry = {};
let activity = {};
let mapImage;
let cameraRevision;
let taskSignature;
let pending = false;
let cancelRequested = null;
let notice = "";
let online = false;

for (const [color, [name]] of Object.entries(colors)) {
  const card = $("target-template").content.firstElementChild.cloneNode(true);
  card.dataset.color = color;
  card.querySelector("h3").textContent = name;
  const button = card.querySelector("button");
  button.textContent = "找" + name;
  button.addEventListener("click", () => requestTask("/api/tasks", {target: color}));
  colorCards[color] = card;
  $("targets").append(card);
}

const date = new Intl.DateTimeFormat("zh-CN", {timeZone: "Asia/Shanghai", month: "2-digit",
  day: "2-digit", hour: "2-digit", minute: "2-digit", second: "2-digit", hourCycle: "h23"});
function displayTime(stamp) {
  return stamp ? date.format(new Date(stamp * 1000)) : "—";
}
function status(id, label, tone) {
  const node = $(id);
  if (node.dataset.tone !== tone) node.dataset.tone = tone;
  if (node.lastElementChild.textContent !== label) node.lastElementChild.textContent = label;
}
function renderTelemetry() {
  const {camera, map, pose, gate} = telemetry;
  const livePose = online && pose;
  const cameraLive = online && camera?.live;
  status("connection", online ? "电脑端已连接" : "电脑端离线", online ? "live" : "warn");
  status("camera-status", cameraLive ? "实时" : camera?.stamp ? "画面已暂停" : "等待画面",
    cameraLive ? "live" : camera?.stamp ? "warn" : "muted");
  if (camera?.revision && cameraRevision !== camera.revision) {
    cameraRevision = camera.revision;
    $("camera").src = "/api/camera.jpg?v=" + camera.revision;
  }
  $("camera").classList.toggle("stale", !cameraLive);
  $("camera-time").textContent = displayTime(camera?.stamp);
  status("pose-status", livePose ? "定位更新中" : map ? "位置待确认" : "等待定位",
    livePose ? "live" : map ? "warn" : "muted");
  status("gate", online && gate ? (gate.armed ? "底盘已使能" : "底盘未使能") : "等待车端状态",
    online && gate ? (gate.armed ? "warn" : "live") : "muted");
  $("map-source").textContent = map ? "地图 " + (map.version || map.revision).slice(0, 8) : "/map";
  $("pose-value").textContent = livePose ?
    `x ${pose.x.toFixed(2)} m · y ${pose.y.toFixed(2)} m · ${Math.round(pose.yaw * 180 / Math.PI)}°` : "—";
  if (map && mapImage?.revision !== map.revision) {
    const image = new Image();
    mapImage = {revision: map.revision, image, loaded: false};
    image.onload = () => {
      if (mapImage.image === image) {
        mapImage.loaded = true;
        drawMap();
      }
    };
    image.onerror = () => { if (mapImage?.image === image) mapImage = undefined; };
    image.src = "/api/map.png?v=" + map.revision;
  }
  drawMap();
}
$("camera").addEventListener("load", () => {
  $("camera").hidden = false;
  $("camera-placeholder").hidden = true;
});
$("camera").addEventListener("error", () => {
  cameraRevision = null;
  $("camera").hidden = true;
  $("camera-placeholder").hidden = false;
});

function drawMap() {
  const canvas = $("map");
  const map = telemetry.map;
  const ready = mapImage?.loaded && mapImage.revision === map?.revision;
  canvas.hidden = !ready;
  $("map-placeholder").hidden = !!ready;
  $("map-key").hidden = !ready;
  if (!ready) return;
  const {clientWidth: width, clientHeight: height} = canvas;
  if (!width || !height) return;
  const ratio = window.devicePixelRatio || 1;
  const fullWidth = Math.round(width * ratio);
  const fullHeight = Math.round(height * ratio);
  if (canvas.width !== fullWidth || canvas.height !== fullHeight) {
    canvas.width = fullWidth;
    canvas.height = fullHeight;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const [bx, by, bw, bh] = map.known_bounds;
  const pad = 7;
  const sx = Math.max(0, bx - pad);
  const sy = Math.max(0, by - pad);
  const sw = Math.min(map.width, bx + bw + pad) - sx;
  const sh = Math.min(map.height, by + bh + pad) - sy;
  const scale = Math.min((width - 22) / sw, (height - 22) / sh);
  const dx = (width - sw * scale) / 2;
  const dy = (height - sh * scale) / 2;
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(mapImage.image, sx, sy, sw, sh, dx, dy, sw * scale, sh * scale);

  const [ox, oy, yaw] = map.origin;
  const cos = Math.cos(yaw);
  const sin = Math.sin(yaw);
  function project(x, y) {
    const gx = ((x - ox) * cos + (y - oy) * sin) / map.resolution;
    const gy = (-(x - ox) * sin + (y - oy) * cos) / map.resolution;
    return [dx + (gx - sx) * scale, dy + (map.height - gy - sy) * scale];
  }

  ctx.save();
  ctx.beginPath();
  ctx.rect(dx, dy, sw * scale, sh * scale);
  ctx.clip();
  for (const [color, memory] of Object.entries(activity.memories || {})) {
    if (!map.version || memory?.map_version !== map.version) continue;
    const hue = colors[color][1];
    const region = activity.regions?.[memory.region_id];
    if (Array.isArray(region?.polygon) && region.polygon.length >= 3) {
      ctx.beginPath();
      for (const [i, point] of region.polygon.entries()) {
        const p = project(...point);
        if (!i) ctx.moveTo(...p);
        else ctx.lineTo(...p);
      }
      ctx.closePath();
      ctx.fillStyle = hue + "55";
      ctx.strokeStyle = hue;
      ctx.lineWidth = 2;
      ctx.fill();
      ctx.stroke();
    }
    const target = memory.object_xy || region?.center;
    if (target) {
      const [x, y] = project(...target);
      ctx.beginPath();
      ctx.arc(x, y, memory.object_xy ? 5 : 9, 0, 2 * Math.PI);
      ctx.strokeStyle = hue;
      ctx.fillStyle = hue;
      ctx.lineWidth = 2;
      if (memory.object_xy) ctx.fill();
      ctx.stroke();
      ctx.font = "12px Microsoft YaHei UI, sans-serif";
      ctx.strokeStyle = "#14201a";
      ctx.lineWidth = 4;
      ctx.strokeText(colors[color][0], x + 13, y - 8);
      ctx.fillText(colors[color][0], x + 13, y - 8);
    }
    if (memory.robot_pose) {
      const [x, y] = project(...memory.robot_pose);
      ctx.strokeStyle = hue;
      ctx.lineWidth = 2;
      ctx.setLineDash([2, 2]);
      ctx.strokeRect(x - 5, y - 5, 10, 10);
      ctx.setLineDash([]);
    }
  }
  const pose = online && telemetry.pose;
  if (pose) {
    const [x, y] = project(pose.x, pose.y);
    ctx.translate(x, y);
    ctx.rotate(-(pose.yaw - yaw));
    ctx.fillStyle = "#8aeec1";
    ctx.strokeStyle = "#10251b";
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(12, 0);
    ctx.lineTo(-8, -8);
    ctx.lineTo(-5, 0);
    ctx.lineTo(-8, 8);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
  }
  ctx.restore();
}
new ResizeObserver(drawMap).observe($("map").parentElement);

const stages = {LOAD_MEMORY: "读取历史记忆", PLAN_VISITS: "安排观察点", NAVIGATE: "前往观察点",
  SETTLE_AND_CAPTURE: "停车并采集新图", ASSESS_VISIBILITY: "判断是否看清", CONFIRM_OR_REVISIT: "评估是否换点",
  UPDATE_MEMORY: "保存新图与记忆"};
const results = {found: "本次找到", not_found: "在已检查区域内未找到", unconfirmed: "未确认目标",
  navigation_failed: "导航失败", timeout: "任务超时", cancelled: "任务已取消", failed: "任务失败", interrupted: "任务中断"};
const observations = {VISIBLE_TARGET: "目标可见", CLEAR_NO_TARGET: "清晰无目标",
  UNOBSERVABLE: "视野不可判定", NAVIGATION_FAILED: "到点失败", cancelled: "已取消", timeout: "超时"};
const observationReasons = {closer_surface_blocks_target_region: "目标区域被遮挡",
  no_fresh_synchronized_rgbd: "未收到同步的新图", stale_or_unsynchronized_image: "图像过期或不同步",
  reference_view_not_confirmed: "当前视野与参考图不符", view_pose_outside_calibration: "车姿超出标定范围"};

function renderActivity() {
  const task = activity.task;
  for (const [color, card] of Object.entries(colorCards)) {
    const memory = activity.memories?.[color];
    const matches = memory && memory.map_version === telemetry.map?.version;
    card.querySelector(".target-region").textContent = memory ?
      `${memory.region_id || memory.point_id}${matches ? "" : " · 历史地图"}` :
      online && activity.memories ? "暂无确认记录" : "记忆暂不可用";
    const time = card.querySelector("time");
    time.textContent = memory ? displayTime(memory.stamp) : "";
    const link = card.querySelector("a");
    if (memory) {
      const url = "/api/evidence/" + memory.id;
      if (link.getAttribute("href") !== url) {
        link.href = url;
        link.querySelector("img").src = url;
      }
      link.title = "查看" + colors[color][0] + "最后一次确认照片";
    }
    link.hidden = !memory;
    const reason = online ? (activity.reasons?.[color] ?? "") : "电脑端离线";
    card.querySelector("button").disabled = pending || Boolean(reason) || !activity.reasons;
    card.querySelector(".target-reason").textContent = reason;
  }
  const running = task?.status === "running";
  $("cancel").hidden = !running;
  $("cancel").disabled = !online || pending || cancelRequested === task?.id;
  $("cancel").textContent = cancelRequested && cancelRequested === task?.id ? "正在取消" : "取消任务";
  const signature = JSON.stringify([task, notice]);
  if (signature === taskSignature) return;
  taskSignature = signature;
  const body = $("task-body");
  body.replaceChildren();
  if (!task) {
    body.textContent = notice || "暂无搜索任务";
    return;
  }
  const current = document.createElement("div");
  current.className = "task-current";
  const label = document.createElement("strong");
  label.textContent = colors[task.target][0] + " · " + (running ? stages[task.stage] : results[task.status]);
  current.append(label);
  if (running && task.point) current.append((task.backup ? "备用观察点 " : "观察点 ") + task.point);
  if (!running && task.unknown_regions?.length && task.status !== "found") {
    current.append("未解决区域 " + task.unknown_regions.join("、"));
  }
  if (task.evidence_id) {
    const evidence = document.createElement("a");
    evidence.href = "/api/evidence/" + task.evidence_id;
    evidence.target = "_blank";
    evidence.rel = "noopener";
    evidence.textContent = "查看本次确认照片";
    current.append(evidence);
  }
  if (notice) current.append(notice);
  body.append(current);
  if (task.visits.length) {
    const visits = document.createElement("ol");
    visits.className = "task-visits";
    for (const visit of task.visits) {
      const row = document.createElement("li");
      const detail = observationReasons[visit.reason] || observations[visit.state] || visit.state;
      row.textContent = `${visit.point}${visit.backup ? "（备用）" : ""} · ${detail}`;
      row.title = visit.reason || "";
      visits.append(row);
    }
    body.append(visits);
  }
}

async function get(url) {
  const response = await fetch(url, {signal: AbortSignal.timeout(2000)});
  if (!response.ok) throw Error(response.status);
  return response.json();
}

async function poll() {
  try {
    telemetry = await get("/api/telemetry");
    if (!online) {
      online = true;
      renderActivity();
    }
  } catch {
    online = false;
    renderActivity();
  }
  renderTelemetry();
  setTimeout(poll, 450);
}
async function pollActivity() {
  try {
    await refreshActivity();
  } catch {
    if (online) {
      activity = {};
      renderActivity();
      drawMap();
    }
  }
  setTimeout(pollActivity, 850);
}
let activityRequest = 0;
async function refreshActivity() {
  const issued = ++activityRequest;
  const next = await get("/api/activity");
  if (issued !== activityRequest) return;
  activity = next;
  if (activity.task?.status !== "running") cancelRequested = null;
  renderActivity();
  drawMap();
}
async function requestTask(url, body) {
  if (pending) return;
  pending = true;
  notice = "";
  renderActivity();
  try {
    const response = await fetch(url, {method: "POST", signal: AbortSignal.timeout(4500),
      headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)});
    const result = await response.json();
    if (!response.ok) throw Error(result.error);
    if (url.endsWith("/cancel")) cancelRequested = body.id;
    await refreshActivity();
  } catch (error) {
    notice = error.message;
  } finally {
    pending = false;
    renderActivity();
  }
}
$("cancel").addEventListener("click", () => requestTask("/api/tasks/cancel", {id: activity.task.id}));
poll();
pollActivity();
