/* Lightweight Three.js 3D view for the patrol page:
 * height-coloured point cloud + height-map surface + path / waypoints / robot / obstacles.
 * World frame: x east, y north, z up. Three.js uses Y-up, so world (x, y, z) -> (x-cx, z, -(y-cy)).
 */
(function () {
  const HEIGHT_STOPS = [
    [0.00, [74, 111, 165]],
    [0.20, [45, 138, 176]],
    [0.45, [56, 168, 115]],
    [0.70, [147, 190, 68]],
    [0.95, [232, 188, 61]],
    [1.20, [231, 126, 58]],
    [1.50, [214, 62, 62]],
  ];

  function heightColor(z) {
    if (!isFinite(z)) return [120, 130, 145];
    if (z <= HEIGHT_STOPS[0][0]) return HEIGHT_STOPS[0][1];
    for (let i = 0; i < HEIGHT_STOPS.length - 1; i++) {
      const [z0, c0] = HEIGHT_STOPS[i], [z1, c1] = HEIGHT_STOPS[i + 1];
      if (z <= z1) {
        const t = (z - z0) / (z1 - z0);
        return [
          Math.round(c0[0] + (c1[0] - c0[0]) * t),
          Math.round(c0[1] + (c1[1] - c0[1]) * t),
          Math.round(c0[2] + (c1[2] - c0[2]) * t),
        ];
      }
    }
    return HEIGHT_STOPS[HEIGHT_STOPS.length - 1][1];
  }

  function b64ToFloat32(b64) {
    if (!b64) return new Float32Array(0);
    const bin = atob(b64);
    const bytes = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
    const n = Math.floor(bytes.length / 4);
    // copy to an aligned buffer (byteOffset must be a multiple of 4)
    const buf = new ArrayBuffer(n * 4);
    new Uint8Array(buf).set(bytes.subarray(0, n * 4));
    return new Float32Array(buf);
  }

  function b64ToUint8(b64) {
    if (!b64) return new Uint8Array(0);
    const bin = atob(b64);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }

  function makeLabelSprite(text, color) {
    const c = document.createElement("canvas");
    c.width = 128; c.height = 48;
    const ctx = c.getContext("2d");
    ctx.font = "bold 24px system-ui, sans-serif";
    const w = Math.min(120, ctx.measureText(text).width + 16);
    ctx.fillStyle = "rgba(15, 23, 42, 0.78)";
    ctx.beginPath();
    ctx.roundRect((128 - w) / 2, 8, w, 32, 8);
    ctx.fill();
    ctx.fillStyle = color || "#ffffff";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(text, 64, 25);
    const tex = new THREE.CanvasTexture(c);
    tex.minFilter = THREE.LinearFilter;
    const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
    const sp = new THREE.Sprite(mat);
    sp.scale.set(0.72, 0.27, 1);
    return sp;
  }

  class Viewer3D {
    constructor(canvas) {
      this.canvas = canvas;
      this.ready = false;
      this.meta = null;
      this.heightData = null;   // Float32Array width*height (z_min, NaN unknown)
      this.heightCls = null;
      this.cx = 0; this.cy = 0;
      this.cloudGroup = null;
      this.heightGroup = null;
      this.pathGroup = null;
      this.wpGroup = null;
      this.robotGroup = null;
      this.obsGroup = null;
      this.robot = null;
      this.lastState = null;
      this.dirty = true;
      this.visible = false;
      try {
        this._init();
        this.ready = true;
      } catch (e) {
        console.warn("Viewer3D init failed", e);
      }
    }

    _init() {
      const renderer = new THREE.WebGLRenderer({ canvas: this.canvas, antialias: true });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setClearColor(0x101923, 1);
      this.renderer = renderer;

      const scene = new THREE.Scene();
      scene.fog = new THREE.Fog(0x101923, 14, 30);
      this.scene = scene;

      const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 80);
      camera.position.set(5.2, 5.6, 6.2);
      camera.up.set(0, 1, 0);
      this.camera = camera;

      if (THREE.OrbitControls) {
        const controls = new THREE.OrbitControls(camera, this.canvas);
        controls.enableDamping = true;
        controls.dampingFactor = 0.08;
        controls.target.set(0, 0.2, 0);
        controls.maxPolarAngle = Math.PI * 0.495;
        controls.minDistance = 1.2;
        controls.maxDistance = 26;
        controls.addEventListener("change", () => { this.dirty = true; });
        this.controls = controls;
      }

      scene.add(new THREE.HemisphereLight(0xdfefff, 0x1b2533, 1.15));
      const dir = new THREE.DirectionalLight(0xffffff, 0.85);
      dir.position.set(6, 10, 4);
      scene.add(dir);
      const grid = new THREE.GridHelper(12, 12, 0x3a4a5e, 0x24313f);
      grid.position.y = -0.005;
      scene.add(grid);
      this.grid = grid;

      this.cloudGroup = new THREE.Group();
      this.heightGroup = new THREE.Group();
      this.pathGroup = new THREE.Group();
      this.wpGroup = new THREE.Group();
      this.robotGroup = new THREE.Group();
      this.obsGroup = new THREE.Group();
      scene.add(this.heightGroup, this.cloudGroup, this.pathGroup, this.obsGroup, this.wpGroup, this.robotGroup);

      this._anim = this._frame.bind(this);
      requestAnimationFrame(this._anim);
    }

    setVisible(v) {
      this.visible = !!v;
      if (this.visible) {
        this.resize();
        this.dirty = true;
      }
    }

    resize() {
      if (!this.ready) return;
      const host = this.canvas.parentElement || this.canvas;
      const cw = Math.max(200, host.clientWidth || 600);
      const ch = Math.max(200, host.clientHeight || 480);
      this.renderer.setSize(cw, ch, false);
      this.camera.aspect = cw / ch;
      this.camera.updateProjectionMatrix();
      this.dirty = true;
    }

    _toV(x, y, z) {
      return new THREE.Vector3(x - this.cx, z, -(y - this.cy));
    }

    groundZ(x, y) {
      if (!this.meta || !this.heightData) return 0;
      const col = Math.floor((x - this.meta.origin[0]) / this.meta.resolution);
      const row = this.meta.height - 1 - Math.floor((y - this.meta.origin[1]) / this.meta.resolution);
      if (row < 0 || row >= this.meta.height || col < 0 || col >= this.meta.width) return 0;
      const z = this.heightData[row * this.meta.width + col];
      return isFinite(z) ? z : 0;
    }

    _clearGroup(g) {
      while (g.children.length) {
        const c = g.children.pop();
        if (c.geometry) c.geometry.dispose();
        if (c.material) {
          if (c.material.map) c.material.map.dispose();
          c.material.dispose();
        }
      }
    }

    setMap(payload) {
      if (!this.ready || !payload) return;
      this.meta = payload;
      const w = payload.width * payload.resolution;
      this.cx = payload.origin[0] + w / 2;
      this.cy = payload.origin[1] + w / 2;
      this.heightData = b64ToFloat32(payload.height_b64);
      this.heightCls = b64ToUint8(payload.class_b64);
      this._clearGroup(this.cloudGroup);
      this._clearGroup(this.heightGroup);

      // ---- point cloud (height-coloured) ----
      const cloud = b64ToFloat32(payload.cloud_b64);
      const n = Math.floor(cloud.length / 3);
      if (n > 0) {
        const pos = new Float32Array(n * 3);
        const col = new Float32Array(n * 3);
        for (let i = 0; i < n; i++) {
          const x = cloud[i * 3], y = cloud[i * 3 + 1], z = cloud[i * 3 + 2];
          const v = this._toV(x, y, z);
          pos[i * 3] = v.x; pos[i * 3 + 1] = v.y; pos[i * 3 + 2] = v.z;
          const c = heightColor(z);
          col[i * 3] = c[0] / 255; col[i * 3 + 1] = c[1] / 255; col[i * 3 + 2] = c[2] / 255;
        }
        const geo = new THREE.BufferGeometry();
        geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
        geo.setAttribute("color", new THREE.BufferAttribute(col, 3));
        const mat = new THREE.PointsMaterial({
          size: 0.055, vertexColors: true, sizeAttenuation: true,
          transparent: true, opacity: 0.95, depthWrite: false,
        });
        this.cloudGroup.add(new THREE.Points(geo, mat));
      }

      // ---- height-map surface (2-cell stride, coloured by terrain class) ----
      if (payload.height_b64 && this.heightData.length === payload.width * payload.height) {
        const W = payload.width, H = payload.height, res = payload.resolution;
        const stride = 2;
        const verts = [];
        const cols = [];
        const clsColor = {
          1: [0.65, 0.74, 0.85],
          2: [0.96, 0.62, 0.18],
          3: [0.90, 0.27, 0.27],
          4: [0.66, 0.45, 0.96],
        };
        const pushV = (r, c) => {
          const wx = payload.origin[0] + (c + 0.5) * res;
          const wy = payload.origin[1] + (H - 1 - r + 0.5) * res;
          let z = this.heightData[r * W + c];
          if (!isFinite(z)) z = 0;
          const v = this._toV(wx, wy, z - 0.012);
          verts.push(v.x, v.y, v.z);
        };
        for (let r = 0; r + stride < H; r += stride) {
          for (let c = 0; c + stride < W; c += stride) {
            const idx = r * W + c;
            let cls = this.heightCls && idx < this.heightCls.length ? this.heightCls[idx] : 0;
            if (!cls) {
              // check the other 3 corners so a partially known quad still appears
              cls = Math.max(
                this.heightCls ? this.heightCls[(r + stride) * W + c] || 0 : 0,
                this.heightCls ? this.heightCls[r * W + c + stride] || 0 : 0,
                this.heightCls ? this.heightCls[(r + stride) * W + c + stride] || 0 : 0,
              );
            }
            if (!cls) continue;
            const cc = clsColor[cls] || clsColor[1];
            pushV(r, c); pushV(r + stride, c); pushV(r + stride, c + stride);
            pushV(r, c); pushV(r + stride, c + stride); pushV(r, c + stride);
            for (let k = 0; k < 6; k++) cols.push(cc[0], cc[1], cc[2]);
          }
        }
        if (verts.length) {
          const geo = new THREE.BufferGeometry();
          geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(verts), 3));
          geo.setAttribute("color", new THREE.BufferAttribute(new Float32Array(cols), 3));
          geo.computeVertexNormals();
          const mat = new THREE.MeshBasicMaterial({
            vertexColors: true, transparent: true, opacity: 0.45,
            side: THREE.DoubleSide, depthWrite: false,
          });
          this.heightGroup.add(new THREE.Mesh(geo, mat));
        }
      }
      this.dirty = true;
    }

    updateState(state) {
      if (!this.ready || !state) return;
      this.lastState = state;
      this._updateRobot(state);
      this._updatePath(state);
      this._updateWaypoints(state);
      this._updateObstacles(state);
      this.dirty = true;
    }

    _updateRobot(state) {
      const p = state.pose;
      if (!p) return;
      if (!this.robot) {
        const g = new THREE.Group();
        const body = new THREE.Mesh(
          new THREE.SphereGeometry(0.11, 14, 10),
          new THREE.MeshStandardMaterial({ color: 0x3b82f6, roughness: 0.45, metalness: 0.1 })
        );
        body.position.y = 0.08;
        g.add(body);
        const nose = new THREE.Mesh(
          new THREE.ConeGeometry(0.075, 0.26, 12),
          new THREE.MeshStandardMaterial({ color: 0x93c5fd })
        );
        nose.rotation.z = -Math.PI / 2;   // cone +Y -> +X (group forward)
        nose.position.set(0.16, 0.08, 0);
        g.add(nose);
        this.robot = g;
        this.robotGroup.add(g);
      }
      const gz = this.groundZ(p.x, p.y);
      const v = this._toV(p.x, p.y, gz + 0.04);
      this.robot.position.copy(v);
      this.robot.rotation.y = p.yaw || 0;
    }

    _updatePath(state) {
      this._clearGroup(this.pathGroup);
      const nav = state.nav || {};
      const path = nav.path || [];
      const path3 = nav.path3d && nav.path3d.length === path.length ? nav.path3d : null;
      if (path.length >= 2) {
        const pts = path.map((pt, i) => {
          const z = path3 ? path3[i][2] : this.groundZ(pt[0], pt[1]);
          return this._toV(pt[0], pt[1], z + 0.045);
        });
        const geo = new THREE.BufferGeometry().setFromPoints(pts);
        const mat = new THREE.LineBasicMaterial({ color: 0x60a5fa });
        this.pathGroup.add(new THREE.Line(geo, mat));
      }
      const target = nav.target;
      if (target) {
        const gz = this.groundZ(target.x, target.y);
        const ring = new THREE.Mesh(
          new THREE.TorusGeometry(0.14, 0.025, 8, 24),
          new THREE.MeshBasicMaterial({ color: 0x22c55e })
        );
        ring.rotation.x = Math.PI / 2;
        ring.position.copy(this._toV(target.x, target.y, gz + 0.05));
        this.pathGroup.add(ring);
      }
    }

    _updateWaypoints(state) {
      this._clearGroup(this.wpGroup);
      const wps = state.waypoints || [];
      const colors = { start: 0x22c55e, turn: 0xf59e0b, pass: 0x3b82f6 };
      for (const wp of wps) {
        const gz = isFinite(wp.z) ? wp.z : this.groundZ(wp.x, wp.y);
        const col = colors[wp.kind] || 0x3b82f6;
        const pos = this._toV(wp.x, wp.y, gz + 0.16);
        const g = new THREE.Group();
        const pin = new THREE.Mesh(
          new THREE.SphereGeometry(0.075, 12, 10),
          new THREE.MeshStandardMaterial({ color: col })
        );
        g.add(pin);
        // yaw direction tick
        const yaw = wp.yaw || 0;
        const tip = this._toV(wp.x + Math.cos(yaw) * 0.38, wp.y + Math.sin(yaw) * 0.38, gz + 0.10);
        const geo = new THREE.BufferGeometry().setFromPoints([pos.clone(), tip]);
        g.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: col })));
        const label = makeLabelSprite(wp.name || "", "#ffffff");
        label.position.set(pos.x, pos.y + 0.28, pos.z);
        g.add(label);
        g.position.set(0, 0, 0);
        g.add(new THREE.Object3D()); // keep group non-empty
        this.wpGroup.add(g);
        // marker itself must be at pos: instead create marker mesh directly at pos
        pin.position.copy(pos);
        // line points are in world coords already; group is at origin
      }
    }

    _updateObstacles(state) {
      this._clearGroup(this.obsGroup);
      const obs = state.obstacles || [];
      for (const ob of obs) {
        const gz = this.groundZ(ob.x, ob.y);
        const m = new THREE.Mesh(
          new THREE.SphereGeometry(0.15, 12, 10),
          new THREE.MeshStandardMaterial({
            color: 0xef4444, emissive: 0x991b1b, emissiveIntensity: 0.5,
            transparent: true, opacity: Math.max(0.35, 1 - (ob.age || 0) * 0.8),
          })
        );
        m.position.copy(this._toV(ob.x, ob.y, gz + 0.3));
        this.obsGroup.add(m);
      }
    }

    _frame() {
      requestAnimationFrame(this._anim);
      if (!this.ready || !this.visible) return;
      if (this.controls) this.controls.update();
      if (this.dirty) {
        this.dirty = false;
        this.renderer.render(this.scene, this.camera);
      }
    }
  }

  window.Viewer3D = Viewer3D;
  window.Viewer3D_heightColor = heightColor;
})();
