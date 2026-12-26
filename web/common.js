/* Shared helpers + canvas map renderer for both pages. */

const $ = (sel, root = document) => root.querySelector(sel);

async function postJSON(url, body) {
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body || {}),
  });
  let data = {};
  try { data = await res.json(); } catch (e) { /* ignore */ }
  if (!res.ok || data.ok === false) {
    throw new Error(data.error || `请求失败 (${res.status})`);
  }
  return data;
}

let toastTimer = null;
function toast(msg, isError = false) {
  const el = $("#toast");
  if (!el) return;
  el.textContent = msg;
  el.classList.toggle("error", !!isError);
  el.classList.add("show");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove("show"), 2600);
}

const COLORS = {
  robot: "#2563eb",
  path: "#2563eb",
  fovFill: "rgba(14, 165, 233, 0.16)",
  fovStroke: "rgba(14, 165, 233, 0.75)",
  obstacle: "#dc2626",
  start: "#15803d",
  waypoint: "#c2410c",
  target: "#15803d",
  candidate: "#7c3aed",
  text: "#1c2430",
  muted: "#5b6675",
};

function worldBounds(meta) {
  const w = meta.width * meta.resolution;
  const h = meta.height * meta.resolution;
  return { xmin: meta.origin[0], ymin: meta.origin[1], xmax: meta.origin[0] + w, ymax: meta.origin[1] + h };
}

class PatrolMap {
  constructor(canvas, meta, img) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.meta = meta;
    this.img = img;
    this.bounds = worldBounds(meta);
    this.scale = 1; this.x0 = 0; this.y0 = 0; this.cw = 0; this.ch = 0;
    this.resize();
    if (window.ResizeObserver) {
      this._ro = new ResizeObserver(() => this.resize());
      this._ro.observe(this.canvas.parentElement || this.canvas);
    }
  }

  resize() {
    const dpr = window.devicePixelRatio || 1;
    const host = this.canvas.parentElement || this.canvas;
    const cw = Math.max(240, host.clientWidth || 600);
    const ch = Math.max(240, host.clientHeight || 480);
    this.canvas.width = Math.round(cw * dpr);
    this.canvas.height = Math.round(ch * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.cw = cw; this.ch = ch;
    const pad = 14;
    const mw = this.bounds.xmax - this.bounds.xmin;
    const mh = this.bounds.ymax - this.bounds.ymin;
    this.scale = Math.min((cw - 2 * pad) / mw, (ch - 2 * pad) / mh);
    this.x0 = (cw - mw * this.scale) / 2;
    this.y0 = (ch - mh * this.scale) / 2;
  }

  w2c(x, y) {
    const b = this.bounds;
    return [this.x0 + (x - b.xmin) * this.scale, this.y0 + (b.ymax - y) * this.scale];
  }

  c2w(px, py) {
    const b = this.bounds;
    return [b.xmin + (px - this.x0) / this.scale, b.ymax - (py - this.y0) / this.scale];
  }

  drawBase() {
    const ctx = this.ctx, b = this.bounds;
    ctx.clearRect(0, 0, this.cw, this.ch);
    ctx.fillStyle = "#dfe5ec";
    ctx.fillRect(0, 0, this.cw, this.ch);
    const [mx, my] = this.w2c(b.xmin, b.ymax);
    const mw = (b.xmax - b.xmin) * this.scale;
    const mh = (b.ymax - b.ymin) * this.scale;
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(this.img, mx, my, mw, mh);
    ctx.strokeStyle = "#8d99a8";
    ctx.lineWidth = 1;
    ctx.strokeRect(mx + 0.5, my + 0.5, mw - 1, mh - 1);
    // axis ticks (metres)
    ctx.fillStyle = "#5b6675";
    ctx.font = '11px ui-monospace, Consolas, monospace';
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let gx = Math.ceil(b.xmin); gx <= b.xmax; gx++) {
      const [px] = this.w2c(gx, b.ymax);
      ctx.fillText(`${gx}`, px, my + mh + 2);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let gy = Math.ceil(b.ymin); gy <= b.ymax; gy++) {
      const [, py] = this.w2c(b.xmin, gy);
      ctx.fillText(`${gy}`, mx - 3, py);
    }
  }

  _polyline(points, color, width, dash = []) {
    if (!points || points.length < 2) return;
    const ctx = this.ctx;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.setLineDash(dash);
    ctx.beginPath();
    points.forEach((p, i) => {
      const [px, py] = this.w2c(p[0], p[1]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
    ctx.restore();
  }

  drawPath(points) {
    this._polyline(points, COLORS.path, 2.2, [7, 5]);
  }

  drawFov(fov) {
    if (!fov) return;
    const ctx = this.ctx;
    const half = (fov.hfov_deg * Math.PI / 180) / 2;
    const n = 28;
    ctx.save();
    ctx.beginPath();
    const [ox, oy] = this.w2c(fov.x, fov.y);
    ctx.moveTo(ox, oy);
    for (let i = 0; i <= n; i++) {
      const a = fov.yaw - half + (2 * half * i) / n;
      const wx = fov.x + Math.cos(a) * fov.range_m;
      const wy = fov.y + Math.sin(a) * fov.range_m;
      const [px, py] = this.w2c(wx, wy);
      ctx.lineTo(px, py);
    }
    ctx.closePath();
    ctx.fillStyle = COLORS.fovFill;
    ctx.fill();
    ctx.strokeStyle = COLORS.fovStroke;
    ctx.lineWidth = 1.2;
    ctx.setLineDash([4, 4]);
    ctx.stroke();
    ctx.restore();
  }

  drawWaypoints(waypoints, opts = {}) {
    if (!waypoints) return;
    const ctx = this.ctx;
    ctx.save();
    ctx.font = '600 12px "Segoe UI", "Microsoft YaHei", sans-serif';
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    for (const wp of waypoints) {
      const [px, py] = this.w2c(wp.x, wp.y);
      const isStart = wp.kind === "start";
      const selected = opts.selected === wp.name;
      ctx.beginPath();
      ctx.arc(px, py, selected ? 7.5 : 5.5, 0, Math.PI * 2);
      ctx.fillStyle = isStart ? COLORS.start : COLORS.waypoint;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = "#fff";
      ctx.stroke();
      if (selected) {
        ctx.beginPath();
        ctx.arc(px, py, 11, 0, Math.PI * 2);
        ctx.strokeStyle = COLORS.candidate;
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
      const text = wp.label && wp.label !== wp.name ? `${wp.name} ${wp.label}` : wp.name;
      ctx.lineWidth = 3;
      ctx.strokeStyle = "rgba(255,255,255,0.9)";
      ctx.strokeText(text, px + 8, py - 6);
      ctx.fillStyle = COLORS.text;
      ctx.fillText(text, px + 8, py - 6);
    }
    ctx.restore();
  }

  drawObstacles(obstacles, memoryS = 0.8) {
    if (!obstacles) return;
    const ctx = this.ctx;
    ctx.save();
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    ctx.font = '600 11px ui-monospace, Consolas, monospace';
    for (const ob of obstacles) {
      const age = Math.max(0, ob.age || 0);
      const alpha = Math.max(0.18, 1 - age / Math.max(memoryS, 0.1));
      const [px, py] = this.w2c(ob.x, ob.y);
      const r = Math.max(5.5, 0.20 * this.scale);
      ctx.beginPath();
      ctx.arc(px, py, r * 2.1, 0, Math.PI * 2);
      ctx.fillStyle = `rgba(220, 38, 38, ${alpha * 0.16})`;
      ctx.fill();
      ctx.beginPath();
      ctx.arc(px, py, r, 0, Math.PI * 2);
      ctx.fillStyle = `rgba(220, 38, 38, ${alpha})`;
      ctx.fill();
      ctx.lineWidth = 1.5;
      ctx.strokeStyle = `rgba(255, 255, 255, ${alpha})`;
      ctx.stroke();
      if (age > 0.12) {
        ctx.beginPath();
        ctx.arc(px, py, r + 3, 0, Math.PI * 2);
        ctx.strokeStyle = `rgba(220, 38, 38, ${alpha * 0.8})`;
        ctx.setLineDash([3, 3]);
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.setLineDash([]);
      }
      ctx.strokeStyle = "rgba(255,255,255,0.9)";
      ctx.lineWidth = 3;
      ctx.strokeText(`#${ob.id}`, px, py - r - 3);
      ctx.fillStyle = "#991b1b";
      ctx.fillText(`#${ob.id}`, px, py - r - 3);
    }
    ctx.restore();
  }

  drawRobot(pose) {
    if (!pose) return;
    const ctx = this.ctx;
    const [px, py] = this.w2c(pose.x, pose.y);
    // arrow dimensions in metres (world space); w2c applies the pixel scale
    const len = 0.46;
    const wid = 0.30;
    const yaw = pose.yaw || 0;
    const fwd = [Math.cos(yaw), Math.sin(yaw)];
    const left = [-Math.sin(yaw), Math.cos(yaw)];
    const toC = (f, l) => {
      const wx = pose.x + fwd[0] * f + left[0] * l;
      const wy = pose.y + fwd[1] * f + left[1] * l;
      return this.w2c(wx, wy);
    };
    const tip = toC(len * 0.65, 0);
    const bl = toC(-len * 0.35, wid * 0.55);
    const br = toC(-len * 0.35, -wid * 0.55);
    const back = toC(-len * 0.2, 0);
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(tip[0], tip[1]);
    ctx.lineTo(bl[0], bl[1]);
    ctx.lineTo(back[0], back[1]);
    ctx.lineTo(br[0], br[1]);
    ctx.closePath();
    ctx.fillStyle = COLORS.robot;
    ctx.fill();
    ctx.lineWidth = 1.5;
    ctx.strokeStyle = "#fff";
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(px, py, 2.2, 0, Math.PI * 2);
    ctx.fillStyle = "#fff";
    ctx.fill();
    ctx.restore();
  }

  drawTarget(target) {
    if (!target) return;
    const ctx = this.ctx;
    const [px, py] = this.w2c(target.x, target.y);
    ctx.save();
    ctx.strokeStyle = COLORS.target;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(px, py, 9, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(px - 13, py); ctx.lineTo(px + 13, py);
    ctx.moveTo(px, py - 13); ctx.lineTo(px, py + 13);
    ctx.stroke();
    ctx.restore();
  }

  drawCandidate(pt) {
    if (!pt) return;
    const ctx = this.ctx;
    const [px, py] = this.w2c(pt.x, pt.y);
    ctx.save();
    ctx.strokeStyle = COLORS.candidate;
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.arc(px, py, 8, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(px - 11, py); ctx.lineTo(px + 11, py);
    ctx.moveTo(px, py - 11); ctx.lineTo(px, py + 11);
    ctx.stroke();
    ctx.restore();
  }
}

async function loadMapInto(canvas) {
  const meta = await (await fetch("/api/map")).json();
  const img = new Image();
  img.src = "/api/map.png";
  await img.decode();
  return new PatrolMap(canvas, meta, img);
}
