// The 3D chart. World coordinates are the swarm's own: x east, y north, z up, in metres from the pads.
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

const INK = 0x16283c, BLUE = 0x1d5fa8, MAGENTA = 0xb4236f, AMBER = 0xb86a00, RED = 0xb3261e;
const COLOR = { idle: INK, work: BLUE, relay: MAGENTA, home: AMBER, bad: RED, off: 0x9aa79b };
const Z = new THREE.Vector3(0, 0, 1);

/** Which of the few visual classes a drone belongs to. */
export function kind(d) {
  if (!d.known) return 'off';
  if (d.lost || d.mode === 'fault' || d.mode === 'lost_link') return 'bad';
  if (d.mode === 'relay') return 'relay';
  if (d.mode === 'task' || (d.mode === 'transit' && d.task !== null)) return 'work';
  if (d.mode === 'return' || d.mode === 'landing') return 'home';
  return 'idle';
}

function merged(parts) {
  const list = parts.map(g => (g.index ? g.toNonIndexed() : g).attributes.position.array);
  const out = new Float32Array(list.reduce((n, a) => n + a.length, 0));
  let o = 0;
  for (const a of list) { out.set(a, o); o += a.length; }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(out, 3));
  return g;
}

/** Quadcopter seen from above, nose to the north, about one unit across. */
function droneShape(fat = 0) {
  const parts = [];
  for (const [x, y] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) {
    parts.push(new THREE.CircleGeometry(0.2 + fat, 14).translate(x * 0.33, y * 0.33, 0));
    parts.push(new THREE.PlaneGeometry(0.1 + fat, 0.47 + fat).rotateZ(-x * y * Math.PI / 4).translate(x * 0.17, y * 0.17, 0));
  }
  const nose = new THREE.Shape([new THREE.Vector2(-0.17 - fat, 0.04), new THREE.Vector2(0.17 + fat, 0.04), new THREE.Vector2(0, 0.62 + fat * 1.6)]);
  parts.push(new THREE.ShapeGeometry(nose));
  return merged(parts);
}

function crossShape(fat = 0) {
  return merged([1, -1].map(s => new THREE.PlaneGeometry(0.2 + fat, 1.1 + fat).rotateZ(s * Math.PI / 4)));
}

class Lines {
  constructor(max, color, opacity, scene, order = 2, depth = true) {
    this.pos = new Float32Array(max * 6);
    this.geo = new THREE.BufferGeometry();
    this.geo.setAttribute('position', new THREE.BufferAttribute(this.pos, 3).setUsage(THREE.DynamicDrawUsage));
    this.mesh = new THREE.LineSegments(this.geo, new THREE.LineBasicMaterial({ color, opacity, transparent: true, depthTest: depth, depthWrite: false }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = order;
    this.max = max; this.n = 0;
    scene.add(this.mesh);
  }
  begin() { this.n = 0; }
  add(a, b) {
    if (this.n >= this.max) return;
    this.pos.set([a.x, a.y, a.z, b.x, b.y, b.z], this.n * 6);
    this.n++;
  }
  end() { this.geo.setDrawRange(0, this.n * 2); this.geo.attributes.position.needsUpdate = true; }
}

export class SwarmMap {
  constructor(box, world, on) {
    this.box = box; this.world = world; this.on = on;
    this.show = { names: false, links: false, truth: false, follow: false };
    this.selected = new Set(); this.drones = new Map(); this.state = null; this.tool = null; this.labels = new Map();
    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
    this.renderer.setClearColor(0xeaf0e5);
    box.prepend(this.renderer.domElement);
    this.camera = new THREE.PerspectiveCamera(38, 1, 2, 5000);
    this.camera.up.copy(Z);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    Object.assign(this.controls, { maxPolarAngle: 1.45, minDistance: 40, maxDistance: 2200, zoomToCursor: true, screenSpacePanning: false, enableDamping: false });
    this.controls.mouseButtons = { LEFT: THREE.MOUSE.PAN, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.ROTATE };
    this.controls.touches = { ONE: THREE.TOUCH.PAN, TWO: THREE.TOUCH.DOLLY_ROTATE };
    this.controls.addEventListener('start', () => { if (this.show.follow && !this.tool) this.on.unfollow(); });
    this.scene = new THREE.Scene();
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0xb7c6ae, 2.4));
    const sun = new THREE.DirectionalLight(0xffffff, 1.5);
    sun.position.set(-300, -500, 700);
    this.scene.add(sun);
    this.buildChart();
    this.buildDrones();
    this.view('oblique');
    this.bindPointer();
    new ResizeObserver(() => this.resize()).observe(box);
    this.resize();
    this.last = performance.now();
    const frame = t => { requestAnimationFrame(frame); if (t - this.last >= 31) { const dt = Math.min((t - this.last) / 1000, .2); this.last = t; this.render(dt); } };
    requestAnimationFrame(frame);
  }

  // ---- what never moves ------------------------------------------------------------------
  buildChart() {
    const w = this.world, [x0, y0, x1, y1] = w.bounds;
    const land = new THREE.Mesh(new THREE.PlaneGeometry(x1 - x0, y1 - y0), new THREE.MeshBasicMaterial({ color: 0xdde8d3 }));
    land.position.set((x0 + x1) / 2, (y0 + y1) / 2, -0.4);
    this.scene.add(land);
    const fine = [], bold = [];
    for (let x = Math.ceil(x0 / 50) * 50; x <= x1; x += 50) (x % 100 ? fine : bold).push(x, y0, 0, x, y1, 0);
    for (let y = Math.ceil(y0 / 50) * 50; y <= y1; y += 50) (y % 100 ? fine : bold).push(x0, y, 0, x1, y, 0);
    const lines = (p, color, opacity) => {
      const g = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(p, 3));
      const m = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color, opacity, transparent: true, depthWrite: false }));
      this.scene.add(m);
      return m;
    };
    lines(fine, 0x8fa48c, .28); lines(bold, 0x7b927a, .5);
    lines([x0, y0, 0, x1, y0, 0, x1, y0, 0, x1, y1, 0, x1, y1, 0, x0, y1, 0, x0, y1, 0, x0, y0, 0], INK, .8);
    for (let x = Math.ceil(x0 / 100) * 100; x <= x1; x += 100) this.label('ax' + x, `${x} E`, 'axis', () => [x, y0 - 8, 0]);
    for (let y = Math.ceil(y0 / 100) * 100; y <= y1; y += 100) this.label('ay' + y, `${y} N`, 'axis', () => [x0 - 26, y, 0]);
    const edge = new THREE.LineBasicMaterial({ color: INK, opacity: .55, transparent: true });
    this.hidden = new THREE.Group();
    this.hidden.visible = false;
    this.scene.add(this.hidden);
    for (const o of w.obstacles) (o.known ? this.scene : this.hidden).add(this.solid(o, edge));
    for (const t of w.targets) {
      const m = new THREE.Mesh(new THREE.OctahedronGeometry(3.4), new THREE.MeshLambertMaterial({ color: BLUE, opacity: .6, transparent: true }));
      m.position.set(t.x, t.y, 3);
      this.hidden.add(m);
    }
    const pad = new THREE.InstancedMesh(new THREE.PlaneGeometry(3.2, 3.2), new THREE.MeshBasicMaterial({ color: 0xffffff }), w.pads.length);
    w.pads.forEach(([x, y], i) => pad.setMatrixAt(i, new THREE.Matrix4().makeTranslation(x, y, 0.1)));
    this.scene.add(pad);
    const [gx, gy, gz] = w.gcs;
    lines([gx, gy, 0, gx, gy, gz + 10, gx - 3, gy, gz + 7, gx, gy, gz + 10, gx + 3, gy, gz + 7, gx, gy, gz + 10], INK, 1);
    this.label('gcs', 'Ground station', 'place', () => [gx, gy, gz + 14]);
  }

  solid(o, edge) {
    const tree = o.id.startsWith('T'), hidden = !o.known;
    const geo = o.kind === 'box' ? new THREE.BoxGeometry(o.w, o.d, o.h)
      : (tree ? new THREE.ConeGeometry(o.r * 1.25, o.h, 9) : new THREE.CylinderGeometry(o.r, o.r, o.h, 18)).rotateX(Math.PI / 2);
    const color = hidden ? RED : tree ? 0x8db07e : o.kind === 'box' ? 0xf0dc8c : 0xd9d6c4;
    const m = new THREE.Mesh(geo, new THREE.MeshLambertMaterial({ color, transparent: hidden, opacity: hidden ? .35 : 1 }));
    m.position.set(o.x, o.y, o.h / 2);
    m.rotation.z = THREE.MathUtils.degToRad(o.rot || 0);
    if (!tree) m.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo, 30), edge));
    return m;
  }

  // ---- what does ---------------------------------------------------------------------------
  buildDrones() {
    const n = this.world.n + 1;
    const layer = (geo, order, color) => {
      const m = new THREE.InstancedMesh(geo, new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, depthTest: false, transparent: true }), n);
      m.frustumCulled = false; m.renderOrder = order; m.count = 0;
      this.scene.add(m);
      return m;
    };
    this.halo = layer(droneShape(.09), 8, 0xf8faf6); this.body = layer(droneShape(), 9, 0xffffff);
    this.lostHalo = layer(crossShape(.16), 8, 0xf8faf6); this.lost = layer(crossShape(), 9, RED);
    this.ring = layer(new THREE.RingGeometry(.86, .98, 32), 9, INK);
    this.ghost = layer(new THREE.RingGeometry(.3, .4, 18), 10, RED);
    this.stems = new Lines(n, INK, .32, this.scene);
    this.routes = new Lines(n * 8, INK, .75, this.scene, 6, false);
    this.mine = new Lines(n * 8, MAGENTA, 1, this.scene, 7, false);
    this.links = new Lines(2200, BLUE, .1, this.scene, 5, false);
    this.path = new Lines(80, BLUE, .95, this.scene, 7, false);
    this.dyn = new THREE.Group();
    this.scene.add(this.dyn);
    this.preview = new THREE.Group();
    this.scene.add(this.preview);
    this.found = new THREE.InstancedMesh(new THREE.BoxGeometry(5, 5, 1).translate(0, 0, .5), new THREE.MeshLambertMaterial({ color: 0x8c5a2b, transparent: true, opacity: .55 }), 600);
    this.found.count = 0; this.found.frustumCulled = false;
    this.scene.add(this.found);
  }

  setState(s) {
    this.state = s;
    this.tState = performance.now();
    for (const d of s.drones) {
      let p = this.drones.get(d.id);
      if (!p) { p = { pos: new THREE.Vector3(d.x, d.y, d.z), aim: new THREE.Vector3() }; this.drones.set(d.id, p); }
      p.d = d; p.kind = kind(d);
      if (p.pos.distanceToSquared(p.aim.set(d.x, d.y, d.z)) > 2500) p.pos.copy(p.aim);
      const important = p.kind === 'bad' || p.kind === 'relay' || d.id === s.leader || this.selected.has(d.id);
      const id = 'd' + d.id;
      if (d.known && (this.show.names || important)) {
        this.label(id, 'D' + String(d.id).padStart(2, '0') + (d.id === s.leader ? ' leader' : ''), p.kind === 'bad' ? 'bad' : d.id === s.leader ? 'lead' : '', () => p.pos, 11);
      } else this.unlabel(id);
    }
    this.drawMission(s.mission);
    this.drawZones(s);
    this.found.count = Math.min(s.cells.length, 600);
    const m = new THREE.Matrix4();
    s.cells.slice(0, 600).forEach(([x, y, z], i) => this.found.setMatrixAt(i, m.makeScale(1, 1, Math.max(z, 2)).setPosition(x, y, 0)));
    this.found.instanceMatrix.needsUpdate = true;
  }

  drawMission(m) {
    const key = m ? m.id + ':' + m.area.join() : '';
    if (key !== this.missionKey) {
      this.missionKey = key;
      if (this.cells) { this.scene.remove(this.cells); this.cells.dispose(); this.cells = null; }
      this.taskMarks?.removeFromParent(); this.taskMarks = null;
      for (const k of [...this.labels.keys()]) if (k.startsWith('task')) this.unlabel(k);
      if (!m) return;
      const cells = m.tasks.filter(t => t[1] === 'survey');
      const size = i => { const v = [...new Set(cells.map(t => t[i]))].sort((a, b) => a - b); const span = i === 2 ? Math.abs(m.area[2] - m.area[0]) : Math.abs(m.area[3] - m.area[1]); return span / v.length; };
      this.cells = new THREE.InstancedMesh(new THREE.PlaneGeometry(size(2) - 1.4, size(3) - 1.4), new THREE.MeshBasicMaterial({ transparent: true, opacity: .62, depthWrite: false }), Math.max(cells.length, 1));
      cells.forEach((t, i) => this.cells.setMatrixAt(i, new THREE.Matrix4().makeTranslation(t[2], t[3], .3)));
      this.cells.renderOrder = 1;
      this.scene.add(this.cells);
    }
    if (!m) return;
    const c = new THREE.Color();
    m.tasks.filter(t => t[1] === 'survey').forEach((t, i) => this.cells.setColorAt(i, c.set(t[5] ? 0x5d92c6 : t[4] ? 0xb9d2ea : 0xf8faf6)));
    if (this.cells.instanceColor) this.cells.instanceColor.needsUpdate = true;
    this.taskMarks?.removeFromParent();
    this.taskMarks = new THREE.Group();
    this.scene.add(this.taskMarks);
    for (const t of m.tasks) {
      if (t[1] === 'survey') continue;
      const relay = t[1] === 'relay';
      const mark = new THREE.Mesh(relay ? new THREE.RingGeometry(6.4, 8, 28) : new THREE.CircleGeometry(4.4, 4),
        new THREE.MeshBasicMaterial({ color: relay ? MAGENTA : BLUE, transparent: true, opacity: relay ? .75 : t[5] ? 1 : .5, depthTest: relay }));
      mark.position.set(t[2], t[3], .6);
      this.taskMarks.add(mark);
      if (!relay) this.label('task' + t[0], t[1] === 'inspect' ? (t[5] ? 'target confirmed' : 'target found') : (t[5] ? 'point visited' : 'point to visit'), '', () => [t[2], t[3], 1], 12);
    }
  }

  drawZones(s) {
    const w = s.world || {}, key = JSON.stringify([s.zones, w.jammers, w.rogue, w.extra, this.show.truth]);
    if (key === this.zoneKey) return;
    this.zoneKey = key;
    this.dyn.clear();
    for (const k of [...this.labels.keys()]) if (k.startsWith('z')) this.unlabel(k);
    const wall = (x0, y0, x1, y1, h) => {
      const g = new THREE.Group(), geo = new THREE.BoxGeometry(x1 - x0, y1 - y0, h);
      const m = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: RED, transparent: true, opacity: .13, depthWrite: false, side: THREE.DoubleSide }));
      m.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: RED })));
      m.position.set((x0 + x1) / 2, (y0 + y1) / 2, h / 2);
      const hatch = [];
      for (let k = x0 - (y1 - y0); k < x1; k += 9) {
        const a = Math.max(k, x0), b = Math.min(k + (y1 - y0), x1);
        if (b > a) hatch.push(a, y0 + (a - k), .5, b, y0 + (b - k), .5);
      }
      g.add(m, new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(hatch, 3)), new THREE.LineBasicMaterial({ color: RED, transparent: true, opacity: .55 })));
      return g;
    };
    for (const [id, x0, y0, x1, y1] of s.zones) {
      this.dyn.add(wall(x0, y0, x1, y1, 60));
      this.label('z' + id, 'no-fly zone', 'bad', () => [(x0 + x1) / 2, (y0 + y1) / 2, 60]);
    }
    const beacon = (x, y, text, radii, k) => {
      for (const r of radii) {
        const m = new THREE.Mesh(new THREE.RingGeometry(r - .8, r, 48), new THREE.MeshBasicMaterial({ color: RED, transparent: true, opacity: .7, depthWrite: false }));
        m.position.set(x, y, .7);
        this.dyn.add(m);
      }
      this.label('z' + k, text, 'bad', () => [x, y, 1], 0);
    };
    (w.jammers || []).forEach((j, i) => beacon(j.x, j.y, 'jammer', [8, 18, 30], 'j' + i));
    if (w.rogue) beacon(w.rogue.x, w.rogue.y, 'intruder', [6, 12], 'r');
    if (this.show.truth) for (const o of w.extra || []) this.dyn.add(this.solid(o, new THREE.LineBasicMaterial({ color: RED })));
  }

  // ---- labels in HTML, so they stay crisp ----------------------------------------------------
  label(id, text, cls, at, lift = 0) {
    let l = this.labels.get(id);
    if (!l) { l = { el: document.createElement('span') }; this.box.querySelector('#labels').append(l.el); this.labels.set(id, l); }
    if (l.text !== text) l.el.textContent = l.text = text;
    if (l.cls !== cls) l.el.className = l.cls = cls;
    l.at = at; l.lift = lift;
  }
  unlabel(id) { const l = this.labels.get(id); if (l) { l.el.remove(); this.labels.delete(id); } }

  screen(p, v = new THREE.Vector3()) {
    if (Array.isArray(p)) v.set(...p); else v.copy(p);
    v.project(this.camera);
    return { x: (v.x + 1) / 2 * this.w, y: (1 - v.y) / 2 * this.h, ok: v.z < 1 && Math.abs(v.x) < 1.1 && Math.abs(v.y) < 1.1 };
  }

  // ---- frame -------------------------------------------------------------------------------
  resize() {
    this.w = this.box.clientWidth; this.h = this.box.clientHeight;
    if (!this.w || !this.h) return;
    this.renderer.setSize(this.w, this.h);
    this.camera.aspect = this.w / this.h;
    this.camera.updateProjectionMatrix();
  }

  render(dt) {
    if (document.hidden || !this.w) return;
    if (this.state) this.moveDrones(dt);
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    for (const l of this.labels.values()) {
      const s = this.screen(l.at());
      l.el.style.display = s.ok ? '' : 'none';
      if (s.ok) l.el.style.transform = `translate(${(s.x + (l.lift ? l.lift : 0)).toFixed(1)}px, ${(s.y - 7 - l.lift * .6).toFixed(1)}px)` + (l.lift ? '' : ' translateX(-50%)');
    }
  }

  moveDrones(dt) {
    const since = (performance.now() - this.tState) / 1000, ease = 1 - Math.exp(-dt * 7), mid = new THREE.Vector3();
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), s = new THREE.Vector3(), c = new THREE.Color(), up = new THREE.Vector3();
    const px = 2 * Math.tan(THREE.MathUtils.degToRad(this.camera.fov / 2)) / this.h;
    let live = 0, dead = 0, rings = 0, flying = 0;
    this.stems.begin();
    for (const [id, p] of this.drones) {
      const d = p.d;
      if (!d.known) continue;
      const age = d.lost ? 0 : Math.min(since + d.age, 1.2);
      p.aim.set(d.x + d.vx * age, d.y + d.vy * age, d.z + d.vz * age);
      p.pos.lerp(p.aim, ease);
      const size = this.camera.position.distanceTo(p.pos) * px;
      if (p.kind === 'bad' && d.lost) {
        m.compose(p.pos, q.identity(), s.setScalar(size * 17));
        this.lost.setMatrixAt(dead, m); this.lostHalo.setMatrixAt(dead++, m);
      } else {
        m.compose(p.pos, q.setFromAxisAngle(Z, -THREE.MathUtils.degToRad(d.hdg)), s.setScalar(size * (d.air ? 19 : 14)));
        this.halo.setMatrixAt(live, m); this.body.setMatrixAt(live, m); this.body.setColorAt(live++, c.set(COLOR[p.kind]));
      }
      if (this.selected.has(id)) this.ring.setMatrixAt(rings++, m.compose(p.pos, q.identity(), s.setScalar(size * 18)));
      if (d.air) { this.stems.add(p.pos, up.set(p.pos.x, p.pos.y, 0)); mid.add(p.pos); flying++; }
    }
    this.stems.end();
    for (const [mesh, n] of [[this.halo, live], [this.body, live], [this.lost, dead], [this.lostHalo, dead], [this.ring, rings]]) {
      mesh.count = n; mesh.instanceMatrix.needsUpdate = true;
      if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
    }
    this.drawNet();
    this.hidden.visible = this.show.truth;
    this.ghost.count = 0;
    if (this.show.truth) {
      this.state.truth.forEach(([x, y, z], i) => { if (i) { up.set(x, y, z); this.ghost.setMatrixAt(this.ghost.count++, m.compose(up, q.identity(), s.setScalar(this.camera.position.distanceTo(up) * px * 22))); } });
      this.ghost.instanceMatrix.needsUpdate = true;
    }
    if (this.show.follow && flying) {
      mid.divideScalar(flying);
      const step = mid.sub(this.controls.target).multiplyScalar(1 - Math.exp(-dt * 1.2));
      step.z *= .3;
      this.controls.target.add(step); this.camera.position.add(step);
    }
  }

  drawNet() {
    const g = this.world.gcs, gcs = new THREE.Vector3(g[0], g[1], g[2] + 8);
    const at = i => i === 0 ? gcs : this.drones.get(i)?.pos, seen = new Set();
    this.routes.begin(); this.mine.begin();
    for (const d of this.state.drones) {
      if (!d.via || d.lost || d.hops === null) continue;
      for (let i = 0; i + 1 < d.via.length; i++) {
        const k = d.via[i] * 64 + d.via[i + 1], a = at(d.via[i]), b = at(d.via[i + 1]);
        if (!a || !b) continue;
        if (this.selected.has(d.id)) this.mine.add(a, b);
        if (!seen.has(k)) { seen.add(k); this.routes.add(a, b); }
      }
    }
    this.routes.end(); this.mine.end();
    // with everybody one hop away the routes are a fan of parallel lines that says little: keep it in the background
    this.routes.mesh.material.opacity = seen.size > 12 && this.state.drones.every(d => (d.hops ?? 1) < 2) ? .13 : .5;
    this.links.begin();
    if (this.show.links) for (const [a, b] of this.state.links) { const p = at(a), r = at(b); if (p && r) this.links.add(p, r); }
    this.links.end();
    this.path.begin();
    for (const id of this.selected) {
      const p = this.drones.get(id);
      if (!p?.d.path || !p.d.air) continue;
      let a = p.pos;
      for (const [x, y] of p.d.path) { const b = new THREE.Vector3(x, y, p.pos.z); this.path.add(a, b); a = b; }
    }
    this.path.end();
  }

  // ---- camera ------------------------------------------------------------------------------
  view(name) {
    const t = name === 'top' ? [185, 120, 0] : [165, 95, 0];
    this.controls.target.set(...t);
    this.camera.position.set(...(name === 'top' ? [185, 119, 900] : [-55, -400, 330]));
    this.controls.update();
  }
  select(ids) { this.selected = new Set(ids); if (this.state) this.setState(this.state); }

  // ---- pointer: pick drones, draw areas, place things ----------------------------------------
  ground(e) {
    const r = this.renderer.domElement.getBoundingClientRect();
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2), this.camera);
    const hit = ray.ray.intersectPlane(new THREE.Plane(Z, 0), new THREE.Vector3());
    if (!hit) return null;
    const [x0, y0, x1, y1] = this.world.bounds, clamp = (v, a, b) => Math.min(Math.max(v, a), b);
    return [clamp(hit.x, x0 + 15, x1 - 15), clamp(hit.y, y0 + 15, y1 - 15)];
  }
  pick(e) {
    const r = this.renderer.domElement.getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top;
    let best = null, near = 17;
    for (const [id, p] of this.drones) {
      if (!p.d.known) continue;
      const s = this.screen(p.pos), d = Math.hypot(s.x - x, s.y - y);
      if (d < near) { near = d; best = id; }
    }
    return best;
  }

  /** kind: 'rect' (drag), 'point' (one click), 'route' (clicks until finish()) */
  setTool(kindOf, done) {
    this.tool = kindOf ? { kind: kindOf, done, pts: [] } : null;
    this.controls.enabled = kindOf !== 'rect';
    this.box.classList.toggle('tool', !!kindOf);
    if (kindOf !== null) this.preview.clear();
  }
  clearPreview() { this.preview.clear(); }
  finish() { const t = this.tool; this.setTool(null); if (t?.pts.length) t.done(t.pts); this.preview.clear(); }

  drawRect(a, b, color = BLUE) {
    this.preview.clear();
    const w = Math.max(Math.abs(b[0] - a[0]), .1), h = Math.max(Math.abs(b[1] - a[1]), .1), geo = new THREE.PlaneGeometry(w, h);
    const m = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color, transparent: true, opacity: .2, depthTest: false }));
    m.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color, depthTest: false })));
    m.position.set((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, .8);
    this.preview.add(m);
  }
  drawRoute(pts, cursor) {
    this.preview.clear();
    const all = cursor ? [...pts, cursor] : pts;
    for (const p of pts) { const m = new THREE.Mesh(new THREE.CircleGeometry(4, 20), new THREE.MeshBasicMaterial({ color: BLUE, depthTest: false, transparent: true })); m.position.set(p[0], p[1], .8); this.preview.add(m); }
    this.preview.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(all.map(p => new THREE.Vector3(p[0], p[1], .8))), new THREE.LineBasicMaterial({ color: BLUE, depthTest: false, transparent: true })));
  }

  bindPointer() {
    const el = this.renderer.domElement;
    let down = null;
    el.addEventListener('pointerdown', e => {
      if (e.button) return;
      down = { x: e.clientX, y: e.clientY, at: this.ground(e) };
      if (this.tool?.kind === 'rect') el.setPointerCapture(e.pointerId);
    });
    el.addEventListener('pointermove', e => {
      const t = this.tool;
      if (t?.kind === 'rect' && down?.at) {
        const b = this.ground(e);
        if (b) { this.drawRect(down.at, b, t.color); this.on.hint(`${Math.abs(b[0] - down.at[0]).toFixed(0)} × ${Math.abs(b[1] - down.at[1]).toFixed(0)} m`); }
      } else if (t?.kind === 'route' && t.pts.length) { const b = this.ground(e); if (b) this.drawRoute(t.pts, b); }
      else if (!t && !e.buttons) this.on.hover(this.pick(e), e);
    });
    el.addEventListener('pointerleave', () => this.on.hover(null));
    el.addEventListener('pointerup', e => {
      if (!down || e.button) return;
      const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y) > 5, t = this.tool, at = this.ground(e), from = down.at;
      down = null;
      if (t?.kind === 'rect') {
        if (at && from && Math.abs(at[0] - from[0]) > 10 && Math.abs(at[1] - from[1]) > 10) {
          this.setTool(null);
          this.controls.enabled = true;
          t.done([Math.min(from[0], at[0]), Math.min(from[1], at[1]), Math.max(from[0], at[0]), Math.max(from[1], at[1])]);
        }
      } else if (moved || !at) return;
      else if (t?.kind === 'point') { this.setTool(null); t.done(at); }
      else if (t?.kind === 'route') { t.pts.push(at); this.drawRoute(t.pts); this.on.routePoint(t.pts.length); }
      else this.on.pick(this.pick(e), e.shiftKey || e.ctrlKey);
    });
  }
}
