// Browser side of the GTBOT web view. Frame is os_lidar: origin at the lidar, z up, metres.
// Wire format is documented at the top of scripts/web_server.py.
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { STLLoader } from './vendor/STLLoader.js';

const $ = (id) => document.getElementById(id);
const KIND = { 1: 'tape', 2: 'lower', 3: 'upper', 4: 'edges', 5: 'overview' };
const TARGET_COLOR = { tape: 0xffd23f, lower: 0x3fd0ff, upper: 0xff5fb7, edges: 0xffffff };
const POSE_STALE_MS = 500;      // no pose for this long: the model is drawn faded
const YAW_WINDOW_S = 30;
const TRAIL_POINTS = 600;       // one minute at 10 Hz

// ---------- scene ----------
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const canvas = $('scene');
// Without WebGL (old browser, remote desktop) the numbers panel still works; only the 3D view is off.
let renderer = null;
try {
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setClearColor(0x0d1117);
} catch (e) {
  $('no-gl').hidden = false;
}
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 500);
camera.position.set(-3.5, -3.5, 3.5);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.12;
controls.maxPolarAngle = Math.PI * 0.499;     // stay above the lidar plane
scene.add(new THREE.AmbientLight(0xffffff, 0.9));
const sun = new THREE.DirectionalLight(0xffffff, 0.9);
sun.position.set(2, -3, 6);
scene.add(sun);

// Everything measured relative to the lidar (points, rings, targets) hangs under `body`. While the
// robot's own position is known (lidar-inertial odometry) `body` is placed at that pose, so the
// scene is drawn in the fixed frame where the odometry started; otherwise it stays at the origin.
const body = new THREE.Group();
scene.add(body);
// Where the robot has been, in the fixed frame.
const robotTrail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x3fb950 }));
robotTrail.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6000 * 3), 3));
robotTrail.geometry.setDrawRange(0, 0);
robotTrail.frustumCulled = false;
scene.add(robotTrail);
// The start point of the odometry.
const startMark = new THREE.AxesHelper(0.3);
startMark.visible = false;
scene.add(startMark);

// Range rings every metre (brighter every 5 m) on the lidar's horizontal plane.
function ringGrid(maxR) {
  const g = new THREE.Group();
  for (let r = 1; r <= maxR; r++) {
    const pts = [];
    for (let i = 0; i <= 96; i++) pts.push(new THREE.Vector3(r * Math.cos(i / 96 * 2 * Math.PI), r * Math.sin(i / 96 * 2 * Math.PI), 0));
    const major = r % 5 === 0;
    g.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: major ? 0x4a5666 : 0x242c37 })));
  }
  const cross = [[-maxR, 0, 0], [maxR, 0, 0], [0, -maxR, 0], [0, maxR, 0]].map((p) => new THREE.Vector3(...p));
  g.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(cross), new THREE.LineBasicMaterial({ color: 0x2f3946 })));
  return g;
}
body.add(ringGrid(30));

// The lidar: a small puck with its axes (x red, y green, z blue).
const lidar = new THREE.Group();
const puck = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.07, 24), new THREE.MeshStandardMaterial({ color: 0x9aa7b5 }));
puck.rotation.x = Math.PI / 2;
lidar.add(puck, new THREE.AxesHelper(0.5));
body.add(lidar);

function pointLayer(capacity, size, color) {
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(capacity * 3), 3));
  const mat = new THREE.PointsMaterial({ size, sizeAttenuation: false, color: color ?? 0xffffff, vertexColors: color === undefined });
  if (color === undefined) geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(capacity * 3), 3));
  geo.setDrawRange(0, 0);
  const pts = new THREE.Points(geo, mat);
  pts.frustumCulled = false;      // positions change every frame; skip stale bounding spheres
  pts.userData.capacity = capacity;
  body.add(pts);
  return pts;
}
const overview = pointLayer(20000, 2.2);
// Points seen so far in the odometry's fixed frame, one per 10 cm cell: a rough map. Kept in the
// browser only (a reload starts over).
// Clearing: the lidar saw each live point along a straight line from the robot, so every map cell
// that line passes through is empty now. Each cell keeps a score: +MAP_HIT (up to MAP_SCORE_MAX)
// for a scan that sees it occupied, -1 for a scan that sees through it, removed at 0. People
// walking by, robots and things that were moved disappear within a second or two once the lidar
// sees past where they were; a floor or a wall seen at a shallow angle, which is seen through by
// some rays and hit by others, keeps a positive score and stays.
const MAP_CELL = 0.10, MAP_CAPACITY = 300000, MAP_HIT = 3, MAP_SCORE_MAX = 12;
const mapLayer = pointLayer(MAP_CAPACITY, 1.6);
scene.add(mapLayer);
const mapIndex = new Map();                          // cell -> index of its point
const mapKeys = new Float64Array(MAP_CAPACITY);      // index -> cell
const mapScore = new Int8Array(MAP_CAPACITY);        // index -> score
const mapStat = { ms: 0, removed: 0 };
let mapCount = 0;
// +-400 m at 10 cm is 8000 cells per axis: pack the three cell indices into one number.
const mapKey = (x, y, z) => (Math.floor(x / MAP_CELL) + 4096) * 67108864 + (Math.floor(y / MAP_CELL) + 4096) * 8192 + (Math.floor(z / MAP_CELL) + 4096);
function clearMap() { mapIndex.clear(); mapCount = 0; mapStat.removed = 0; mapLayer.geometry.setDrawRange(0, 0); }
function removeFromMap(key) {
  const i = mapIndex.get(key), last = mapCount - 1;
  const pos = mapLayer.geometry.attributes.position.array, col = mapLayer.geometry.attributes.color.array;
  if (i !== last) {                                  // move the last point into the gap
    for (let c = 0; c < 3; c++) { pos[i * 3 + c] = pos[last * 3 + c]; col[i * 3 + c] = col[last * 3 + c]; }
    mapKeys[i] = mapKeys[last]; mapScore[i] = mapScore[last]; mapIndex.set(mapKeys[i], i);
  }
  mapIndex.delete(key); mapCount--; mapStat.removed++;
}
function addToMap(xyz, n, scale) {
  if (!$('show-map').checked) return;
  const t0 = performance.now();
  const pos = mapLayer.geometry.attributes.position, col = mapLayer.geometry.attributes.color;
  const hit = new Set();                             // cells occupied in this scan
  for (let i = 0; i < n; i++) {
    const x = xyz[i * 3] * scale, y = xyz[i * 3 + 1] * scale, z = xyz[i * 3 + 2] * scale;
    const key = mapKey(x, y, z);
    if (hit.has(key)) continue;
    hit.add(key);
    const at = mapIndex.get(key);
    if (at !== undefined) { mapScore[at] = Math.min(mapScore[at] + MAP_HIT, MAP_SCORE_MAX); continue; }
    if (mapCount >= MAP_CAPACITY) continue;
    mapIndex.set(key, mapCount); mapKeys[mapCount] = key; mapScore[mapCount] = MAP_HIT;
    pos.setXYZ(mapCount, x, y, z);
    ramp((z - Z_LO) / (Z_HI - Z_LO), col.array, mapCount * 3);
    for (let c = 0; c < 3; c++) col.array[mapCount * 3 + c] *= 0.55;       // dimmer than the live cloud
    mapCount++;
  }
  if ($('map-carve').checked) {
    // From 0.5 m in front of the robot to 0.3 m short of the point (range noise, slanted surfaces).
    const ox = body.position.x, oy = body.position.y, oz = body.position.z, seen = new Set();
    for (let i = 0; i < n; i++) {
      const dx = xyz[i * 3] * scale - ox, dy = xyz[i * 3 + 1] * scale - oy, dz = xyz[i * 3 + 2] * scale - oz;
      const len = Math.hypot(dx, dy, dz);
      for (let s = 0.5; s < len - 0.3; s += MAP_CELL) {
        const f = s / len, key = mapKey(ox + dx * f, oy + dy * f, oz + dz * f);
        const at = mapIndex.get(key);
        if (at === undefined || hit.has(key) || seen.has(key)) continue;
        seen.add(key);                               // once per scan
        if (--mapScore[at] <= 0) removeFromMap(key);
      }
    }
  }
  pos.needsUpdate = true; col.needsUpdate = true; mapLayer.geometry.setDrawRange(0, mapCount);
  mapStat.ms += 0.1 * (performance.now() - t0 - mapStat.ms);
  // Buffers are allocated once (10 MB); each cell costs roughly 77 bytes of table on top (measured).
  set('map-stat', '지도 ' + mapCount.toLocaleString() + '점 · 지움 ' + mapStat.removed.toLocaleString() + ' · 처리 ' + mapStat.ms.toFixed(1) + ' ms/회 · 약 ' + (10 + mapCount * 77 / 1e6).toFixed(0) + ' MB');
}
const targetLayers = {};
for (const [name, color] of Object.entries(TARGET_COLOR)) targetLayers[name] = pointLayer(4000, name === 'edges' ? 3 : 5, color);

// One model per tracked target (slot), at its KF pose, in the slot's colour. Plain boxes (h70 print:
// 115x115x70 and 60x60x70 mm) until the STL that the detector actually fits has loaded.
const SLOT_COLOR = [0x35e07f, 0xff9f43, 0xb78cff, 0x4dd0e1, 0xff6b81, 0xf9e45b, 0x7ee787, 0xa5b4fc];
const slotColor = (slot) => SLOT_COLOR[slot % SLOT_COLOR.length];
const slotCss = (slot) => '#' + slotColor(slot).toString(16).padStart(6, '0');
let modelGeometries = [
  new THREE.BoxGeometry(0.115, 0.115, 0.07).translate(0, 0, 0.035),
  new THREE.BoxGeometry(0.06, 0.06, 0.07).translate(0, 0, 0.105),
];
const targets = new Map();      // slot -> everything drawn and known about that target

function setModelGeometry(t) {
  for (const c of [...t.model.children]) if (c.userData.body) t.model.remove(c);
  for (const geo of modelGeometries) {
    const mesh = new THREE.Mesh(geo, t.modelMat);
    const wire = new THREE.LineSegments(new THREE.EdgesGeometry(geo, 20), t.wireMat);
    mesh.userData.body = wire.userData.body = true;
    t.model.add(mesh, wire);
  }
}
new STLLoader().load('model.stl', (geo) => {
  geo.scale(0.001, 0.001, 0.001); modelGeometries = [geo];
  for (const t of targets.values()) setModelGeometry(t);
}, undefined, () => {});

function label(text, css, k = 1) {     // small "T0" tag floating above the target; k scales it
  const cv = document.createElement('canvas'), font = 'bold 44px system-ui, sans-serif';
  let g = cv.getContext('2d');
  g.font = font;
  cv.width = Math.max(128, Math.ceil(g.measureText(text).width) + 24); cv.height = 64;     // resizing clears the context
  g = cv.getContext('2d');
  g.font = font; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.lineWidth = 8; g.strokeStyle = '#0d1117'; g.strokeText(text, cv.width / 2, 34); g.fillStyle = css; g.fillText(text, cv.width / 2, 34);
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(cv), depthTest: false, sizeAttenuation: false }));
  sprite.scale.set(0.07 * k * cv.width / 128, 0.035 * k, 1); sprite.position.set(0, 0, 0.24); sprite.renderOrder = 10;
  return sprite;
}

function target(slot) {
  let t = targets.get(slot);
  if (t) return t;
  const color = slotColor(slot);
  t = { slot, pose: null, poseAt: 0, twist: null, yaw: [], trailPts: [] };
  t.model = new THREE.Group(); t.model.visible = false;
  t.modelMat = new THREE.MeshStandardMaterial({ color, transparent: true, opacity: 0.45, depthWrite: false });
  t.wireMat = new THREE.LineBasicMaterial({ color });
  setModelGeometry(t);
  t.model.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.07), 0.3, 0xffd23f, 0.08, 0.05));
  t.model.add(label('A' + (slot + 1), slotCss(slot)));       // agents are numbered from 1
  // Line of sight from the lidar to the target, and where the target has been.
  t.sight = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
    new THREE.LineDashedMaterial({ color, dashSize: 0.08, gapSize: 0.05, transparent: true, opacity: 0.7 }));
  t.sight.visible = false;
  t.trailGeo = new THREE.BufferGeometry();
  t.trailGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TRAIL_POINTS * 3), 3));
  t.trailGeo.setDrawRange(0, 0);
  t.trail = new THREE.Line(t.trailGeo, new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.6 }));
  t.trail.frustumCulled = false;
  // All in the fixed frame: a target must not move along with the robot.
  scene.add(t.model, t.sight, t.trail);
  targets.set(slot, t);
  return t;
}
const isFresh = (t) => !!t.pose && performance.now() - t.poseAt < POSE_STALE_MS;

// Where the formation controller wants each agent: an X on the lidar's plane, moving with the robot.
const slotMarks = new THREE.Group();
body.add(slotMarks);
let slotsAt = 0;
function onSlots(m) {
  slotsAt = performance.now();
  while (slotMarks.children.length < m.xy.length) {
    const i = slotMarks.children.length, x = new THREE.Group();
    const mat = new THREE.MeshBasicMaterial({ color: slotColor(i) });
    for (const a of [Math.PI / 4, -Math.PI / 4]) {
      const bar = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.03, 0.01), mat);
      bar.rotation.z = a;
      x.add(bar);
    }
    x.add(label('target' + (i + 1), slotCss(i), 0.5));
    slotMarks.add(x);
  }
  slotMarks.children.forEach((x, i) => { x.visible = i < m.xy.length; if (x.visible) x.position.set(m.xy[i][0], m.xy[i][1], 0); });
}

function resize() {
  if (!renderer) return;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * renderer.getPixelRatio()) || canvas.height !== Math.round(h * renderer.getPixelRatio())) {
    renderer.setSize(w, h, false);
    camera.aspect = w / Math.max(h, 1);
    camera.updateProjectionMatrix();
  }
}

// Where the formation controller sees each agent (state_est): a ring, with a line to its target X.
const estMarks = new THREE.Group();
body.add(estMarks);
let estsAt = 0;
function onEsts(m) {
  estsAt = performance.now();
  while (estMarks.children.length < m.list.length) {
    const i = estMarks.children.length, e = new THREE.Group();
    e.add(new THREE.Mesh(new THREE.RingGeometry(0.08, 0.11, 32), new THREE.MeshBasicMaterial({ color: slotColor(i), side: THREE.DoubleSide })));
    e.add(label('est' + (i + 1), slotCss(i), 0.5));
    e.userData.toSlot = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: slotColor(i) }));
    e.add(e.userData.toSlot);
    estMarks.add(e);
  }
  estMarks.children.forEach((e, i) => {
    const v = m.list[i], slot = slotMarks.children[i];
    e.visible = !!v && v[2];        // not valid: the controller is not seeing this agent
    if (!e.visible) return;
    e.position.set(v[0], v[1], 0);
    e.userData.toSlot.visible = !!slot && slot.visible;
    if (slot) e.userData.toSlot.geometry.setFromPoints([new THREE.Vector3(), new THREE.Vector3(slot.position.x - v[0], slot.position.y - v[1], 0)]);
  });
}

// Which formation target a tracked model is being driven to: the number of the controller's estimate
// (ring) within 0.5 m of it in plan view, 0 when there is none. Agents keep at least 1 m apart.
function goalOf(t) {
  let best = 0, bestD = 0.5;
  if (!estMarks.visible) return 0;
  const w = new THREE.Vector3();
  estMarks.children.forEach((e, i) => {
    if (!e.visible) return;
    e.getWorldPosition(w);
    const d = Math.hypot(w.x - t.model.position.x, w.y - t.model.position.y);
    if (d < bestD) { bestD = d; best = i + 1; }
  });
  return best;
}

// ---------- state ----------
// state.pose / state.yaw are those of the selected target: the panel and the camera follow that one.
const state = {
  sel: 0, follow: false, seenTarget: false, colorMode: 'height', lastOverview: null,
  get pose() { const t = targets.get(this.sel); return t ? t.pose : null; },
  get yaw() { const t = targets.get(this.sel); return t ? t.yaw : []; },
};

// Height ramp for the overview: dark blue (low) -> teal -> yellow (high), fixed range so colours
// keep their meaning from frame to frame.
const Z_LO = -1.5, Z_HI = 2.5;
const RAMP = [[0.15, 0.20, 0.55], [0.13, 0.55, 0.62], [0.40, 0.78, 0.45], [0.98, 0.86, 0.25]];
function ramp(t, out, o) {
  const x = Math.min(Math.max(t, 0), 1) * (RAMP.length - 1), i = Math.min(Math.floor(x), RAMP.length - 2), f = x - i;
  for (let k = 0; k < 3; k++) out[o + k] = RAMP[i][k] + (RAMP[i + 1][k] - RAMP[i][k]) * f;
}

function drawCloud(layer, xyz, n, scale) {
  const pos = layer.geometry.attributes.position, m = Math.min(n, layer.userData.capacity);
  for (let i = 0; i < m * 3; i++) pos.array[i] = xyz[i] * scale;
  pos.needsUpdate = true;
  layer.geometry.setDrawRange(0, m);
  return m;
}

function colorOverview() {
  const o = state.lastOverview;
  if (!o) return;
  const col = overview.geometry.attributes.color, pos = overview.geometry.attributes.position.array;
  for (let i = 0; i < o.n; i++) {
    if (state.colorMode === 'refl' && o.intensity) {
      const v = 0.25 + 0.75 * Math.min(o.intensity[i] / 120, 1);      // most surfaces sit below ~100
      col.array[i * 3] = v; col.array[i * 3 + 1] = v; col.array[i * 3 + 2] = o.intensity[i] >= 150 ? 0.2 : v;   // tape-bright: yellow
    } else {
      ramp((pos[i * 3 + 2] - Z_LO) / (Z_HI - Z_LO), col.array, i * 3);
    }
  }
  col.needsUpdate = true;
}

function onCloud(buf) {
  const dv = new DataView(buf);
  const flags = dv.getUint8(1), kind = KIND[dv.getUint8(0)], hasI = (flags & 1) === 1, unit = dv.getUint16(2, true), n = dv.getUint32(4, true);
  if (!kind || buf.byteLength < 8 + n * 6) return;
  const xyz = new Int16Array(buf, 8, n * 3);
  if (kind === 'overview') {
    // bit 1: already in the odometry's fixed frame (drawn in the scene), else relative to the lidar.
    const parent = (flags & 2) ? scene : body;
    if (overview.parent !== parent) parent.add(overview);
    if (flags & 2) addToMap(xyz, n, unit / 1000);
    const m = drawCloud(overview, xyz, n, unit / 1000);
    state.lastOverview = { n: m, intensity: hasI ? new Uint8Array(buf, 8 + n * 6, n) : null };
    colorOverview();
  } else {
    const layer = targetLayers[kind], parent = (flags & 2) ? scene : body;
    if (layer.parent !== parent) parent.add(layer);
    drawCloud(layer, xyz, n, unit / 1000);
  }
}

// ---------- panel ----------
const fmt = (v, d) => (v === null || v === undefined || !isFinite(v)) ? '–' : v.toFixed(d);
const signed = (v, d) => (v === null || v === undefined || !isFinite(v)) ? '–' : (v >= 0 ? '+' : '') + v.toFixed(d);
function set(id, text) { const el = $(id); if (el.textContent !== text) el.textContent = text; }

function onPose(p) {
  const t = target(p.slot || 0), now = performance.now();
  // A slot that was empty for a while now holds a different target: its old trail does not belong to it.
  if (!t.pose || now - t.poseAt > 2000) { t.trailPts.length = 0; t.yaw.length = 0; }
  t.pose = p; t.poseAt = now;
  // In the fixed (odometry) frame. p.w / p.wq: computed by the server with the robot pose of the
  // same scan. Without them (odometry off, or its pose missing) the robot's latest pose is used,
  // which is the identity while there is no odometry.
  const w = p.w ? new THREE.Vector3(p.w[0], p.w[1], p.w[2]) : body.localToWorld(new THREE.Vector3(p.x, p.y, p.z));
  t.model.position.copy(w);
  if (p.wq) t.model.quaternion.set(p.wq[0], p.wq[1], p.wq[2], p.wq[3]);
  else t.model.quaternion.copy(body.quaternion).multiply(new THREE.Quaternion(p.q[0], p.q[1], p.q[2], p.q[3]));
  t.sight.geometry.setFromPoints([body.position.clone(), w]);
  t.sight.computeLineDistances();
  t.trailPts.push(w.x, w.y, w.z);
  if (t.trailPts.length > TRAIL_POINTS * 3) t.trailPts.splice(0, 3);
  t.trailGeo.attributes.position.array.set(t.trailPts);
  t.trailGeo.attributes.position.needsUpdate = true;
  t.trailGeo.setDrawRange(0, t.trailPts.length / 3);
  t.yaw.push([now / 1000, p.yaw]);
  while (t.yaw.length && now / 1000 - t.yaw[0][0] > YAW_WINDOW_S) t.yaw.shift();
  const sel = targets.get(state.sel);
  if (!sel || !isFresh(sel)) selectTarget(t.slot);        // nothing (alive) selected: take this one
  if (!state.seenTarget) { state.seenTarget = true; lookAtTarget(); }     // first sighting: frame it once
  if (t.slot === state.sel) showSelected();
}

function onTwist(m) { const t = target(m.slot || 0); t.twist = m; if (t.slot === state.sel) showSelected(); }

// The numbers in the panel are those of the selected target.
function showSelected() {
  const t = targets.get(state.sel), p = t && isFresh(t) ? t.pose : null, w = p && t.twist;
  set('sel-name', p ? '표적 A' + state.sel : '표적');
  $('sel-name').style.color = p ? slotCss(state.sel) : '';
  set('v-range', p ? fmt(p.range, 2) : '–'); set('v-yaw', p ? signed(p.yaw, 1) : '–');
  set('v-x', p ? signed(p.x, 3) : '–'); set('v-y', p ? signed(p.y, 3) : '–'); set('v-z', p ? signed(p.z, 3) : '–');
  set('v-bearing', p ? signed(Math.atan2(p.y, p.x) * 180 / Math.PI, 1) : '–');
  set('v-roll', p ? signed(p.roll, 1) : '–'); set('v-pitch', p ? signed(p.pitch, 1) : '–');
  set('v-sxy', p ? fmt(Math.hypot(p.sx, p.sy) * 1000, 1) : '–'); set('v-syaw', p ? fmt(p.syaw, 2) : '–');
  set('v-speed', w ? fmt(Math.hypot(w.vx, w.vy), 3) : '–'); set('v-omega', w ? signed(w.w, 1) : '–');
}

function selectTarget(slot) {
  state.sel = slot;
  for (const b of document.querySelectorAll('#targets button')) b.setAttribute('aria-pressed', String(Number(b.dataset.slot) === slot));
  showSelected();
}

// One chip per tracked target: colour, name, range. Click to show that target in the panel.
function showChips(list) {
  const box = $('targets'), want = list.map((t) => t.slot).join(',');
  if (box.dataset.slots !== want) {
    box.dataset.slots = want; box.textContent = '';
    for (const t of list) {
      const b = document.createElement('button');
      b.dataset.slot = t.slot; b.innerHTML = '<i></i><b></b><small></small>';
      b.querySelector('i').style.background = slotCss(t.slot);
      b.querySelector('b').textContent = 'A' + (t.slot + 1);
      b.setAttribute('aria-pressed', String(t.slot === state.sel));
      b.onclick = () => { selectTarget(t.slot); if (state.pose) lookAtTarget(); };
      box.appendChild(b);
    }
  }
  for (const t of list) {
    const b = box.querySelector(`button[data-slot="${t.slot}"]`), tt = targets.get(t.slot);
    b.querySelector('small').textContent = (tt && tt.pose ? tt.pose.range.toFixed(2) + ' m' : '') + (t.detected ? '' : ' · KF만');
  }
}

// ---------- robot's own position (lidar-inertial odometry) ----------
const slam = { trail: [], path: 0, last: null, lastT: 0 };
function onSlam(m) {
  // Restarted odometry starts again from zero: after a pause of 2 s or more the old trail and map
  // belong to another frame.
  const paused = slam.lastT && performance.now() - slam.lastT > 2000;
  slam.last = m; slam.lastT = performance.now();
  if (paused) {
    slam.trail = []; slam.path = 0; clearMap();
    for (const t of targets.values()) { t.trailPts.length = 0; t.trailGeo.setDrawRange(0, 0); }
  }
  const n = slam.trail.length, prev = n ? slam.trail[n - 1] : null;
  if (!prev) slam.trail.push([m.x, m.y, m.z]);
  else {
    const d = Math.hypot(m.x - prev[0], m.y - prev[1]);
    if (d > 2) { slam.trail = [[m.x, m.y, m.z]]; slam.path = 0; clearMap(); }       // odometry restarted
    else if (d > 0.02) { slam.trail.push([m.x, m.y, m.z]); slam.path += d; if (slam.trail.length > 6000) slam.trail.splice(0, 1000); }
  }
  // 3D view: put the lidar and everything it sees at this pose. The camera slides along with the
  // robot (its viewing direction is kept), so the robot stays where it was on screen.
  const dx = m.x - body.position.x, dy = m.y - body.position.y, dz = m.z - body.position.z;
  body.position.set(m.x, m.y, m.z);
  body.quaternion.setFromEuler(new THREE.Euler(m.roll * Math.PI / 180, m.pitch * Math.PI / 180, m.yaw * Math.PI / 180, 'ZYX'));
  startMark.visible = true;
  const pos = robotTrail.geometry.attributes.position, k = Math.min(slam.trail.length, 6000);
  for (let i = 0; i < k; i++) pos.setXYZ(i, slam.trail[i][0], slam.trail[i][1], slam.trail[i][2]);
  pos.needsUpdate = true; robotTrail.geometry.setDrawRange(0, k);
  set('m-x', signed(m.x, 3)); set('m-y', signed(m.y, 3)); set('m-z', signed(m.z, 3));
  set('m-yaw', signed(m.yaw, 1)); set('m-roll', signed(m.roll, 1)); set('m-pitch', signed(m.pitch, 1));
  set('m-dist', Math.hypot(m.x, m.y).toFixed(3)); set('m-path', slam.path.toFixed(2));
}
function drawSlam() {
  const cv = $('slam-map'), dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = cv.clientWidth, h = cv.clientHeight;
  if (!w) return;
  if (cv.width !== Math.round(w * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
  const g = cv.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
  g.strokeStyle = '#2a323d'; g.lineWidth = 1; g.strokeRect(0.5, 0.5, w - 1, h - 1);
  const live = slam.last && performance.now() - slam.lastT < 1500;
  set('m-note', live ? '위에서 본 궤적 (위쪽이 +x, 왼쪽이 +y)' : (slam.last ? '위치 추정 출력이 멈췄습니다' : '위치 추정이 꺼져 있습니다'));
  if (!slam.trail.length) return;
  // Equal scale on both axes, start point always in view, at least 1 m across. Screen up = +x, left = +y.
  let x0 = 0, x1 = 0, y0 = 0, y1 = 0;
  for (const [x, y] of slam.trail) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
  const span = Math.max(1, (x1 - x0) * 1.2, (y1 - y0) * 1.2 * h / w), k = h / span;
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  const px = (x, y) => [w / 2 - (y - cy) * k, h / 2 - (x - cx) * k];
  const step = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50].find((s) => s * k >= 40) || 100;       // grid
  g.strokeStyle = '#1c232c'; g.beginPath();
  for (let v = Math.ceil((cx - span) / step) * step; v < cx + span; v += step) { const p = px(v, 0); g.moveTo(0, p[1]); g.lineTo(w, p[1]); }
  for (let v = Math.ceil((cy - span * w / h) / step) * step; v < cy + span * w / h; v += step) { const p = px(0, v); g.moveTo(p[0], 0); g.lineTo(p[0], h); }
  g.stroke();
  g.fillStyle = '#8b98a8'; g.font = '11px system-ui, sans-serif'; g.textBaseline = 'bottom';
  g.fillText('격자 ' + (step < 1 ? step * 100 + ' cm' : step + ' m'), 5, h - 4);
  g.beginPath();
  slam.trail.forEach(([x, y], i) => { const p = px(x, y); i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1]); });
  g.strokeStyle = '#58a6ff'; g.lineWidth = 1.5; g.stroke();
  const o = px(0, 0);                                                                       // start point
  g.strokeStyle = '#d29922'; g.beginPath(); g.moveTo(o[0] - 5, o[1]); g.lineTo(o[0] + 5, o[1]); g.moveTo(o[0], o[1] - 5); g.lineTo(o[0], o[1] + 5); g.stroke();
  if (slam.last) {                                                                          // robot + heading
    const m = slam.last, p = px(m.x, m.y), a = m.yaw * Math.PI / 180;
    const hx = p[0] - Math.sin(a) * 14, hy = p[1] - Math.cos(a) * 14;
    g.strokeStyle = live ? '#3fb950' : '#8b98a8'; g.fillStyle = g.strokeStyle; g.lineWidth = 2;
    g.beginPath(); g.moveTo(p[0], p[1]); g.lineTo(hx, hy); g.stroke();
    g.beginPath(); g.arc(p[0], p[1], 4, 0, 2 * Math.PI); g.fill();
  }
}
setInterval(drawSlam, 200);
$('slam-clear').addEventListener('click', () => { slam.trail = slam.last ? [[slam.last.x, slam.last.y, slam.last.z]] : []; slam.path = 0; });

function onLevel(m) {
  set('l-roll', m.valid ? signed(m.roll, 2) : '–'); set('l-pitch', m.valid ? signed(m.pitch, 2) : '–');
  const el = $('l-valid');
  el.textContent = m.valid ? 'IMU 수평 정렬 사용 중' : 'IMU 수평 정렬 안 됨 (원본 점구름으로 검출)';
  el.className = 'note' + (m.valid ? '' : ' bad');
}

function onStatus(s) {
  set('host', s.host || '');
  const box = $('detect');
  const list = s.targets || [], coasting = list.filter((t) => !t.detected).length;
  showChips(list);
  if (list.length && !list.some((t) => t.slot === state.sel)) selectTarget(list[0].slot);
  if (!list.length) showSelected();
  if (list.length && !coasting) {
    box.className = 'state ok'; set('detect-text', `표적 ${list.length}개 검출 중`); set('detect-sub', '검출기와 KF 모두 유효');
  } else if (list.length) {
    box.className = 'state hold'; set('detect-text', `표적 ${list.length}개 추적 중`);
    set('detect-sub', `${coasting}개는 지금 검출이 안 되어 KF가 값을 유지 중`);
  } else {
    box.className = 'state none'; set('detect-text', '표적 없음');
    set('detect-sub', s.nodes && !s.nodes.step_block_node ? '검출 노드가 꺼져 있음' : '시야에 표적이 없거나 검출 조건 미달');
  }
  for (const li of document.querySelectorAll('#nodes li')) li.className = s.nodes && s.nodes[li.dataset.node] ? 'on' : 'off';
  showAgents(s.agents || []);
  set('s-pose-hz', fmt(s.rate.pose, 1)); set('s-ov-hz', fmt(s.rate.overview, 1));
  set('s-latency', s.tracking ? fmt(s.latency_ms, 0) : '–');
  set('s-ov-pts', s.points && s.points.overview !== undefined ? String(s.points.overview) : '–');
  const c = s.clock || {};
  set('s-clock', c.leap === 'Normal' ? signed(c.offset_ms, 2) : '–');
  set('s-clock-src', c.leap ? (c.leap === 'Normal' ? c.server : '동기 안 됨 (' + c.leap + ')') : 'chrony 없음');
}

// yaw over the last 30 s, unwrapped so a turn through +-180 deg does not draw a spike.
function drawYaw() {
  const cv = $('yaw-chart'), dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== Math.round(w * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
  const g = cv.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  g.strokeStyle = '#2a323d'; g.lineWidth = 1; g.strokeRect(0.5, 0.5, w - 1, h - 1);
  const d = state.yaw;
  if (d.length < 2) return;
  const ys = [d[0][1]];
  for (let i = 1; i < d.length; i++) {
    let dy = d[i][1] - d[i - 1][1];
    dy -= 360 * Math.round(dy / 360);
    ys.push(ys[i - 1] + dy);
  }
  let lo = Math.min(...ys), hi = Math.max(...ys);
  if (hi - lo < 4) { const mid = (hi + lo) / 2; lo = mid - 2; hi = mid + 2; }     // at least +-2 deg so noise is not blown up
  const pad = (hi - lo) * 0.1; lo -= pad; hi += pad;
  const tEnd = performance.now() / 1000;
  g.beginPath();
  d.forEach(([t], i) => {
    const x = w - (tEnd - t) / YAW_WINDOW_S * w, y = h - (ys[i] - lo) / (hi - lo) * h;
    i ? g.lineTo(x, y) : g.moveTo(x, y);
  });
  g.strokeStyle = '#58a6ff'; g.lineWidth = 1.5; g.stroke();
  g.fillStyle = '#8b98a8'; g.font = '11px system-ui, sans-serif';
  g.textBaseline = 'top'; g.fillText(hi.toFixed(1) + '°', 5, 4);
  g.textBaseline = 'bottom'; g.fillText(lo.toFixed(1) + '°', 5, h - 4);
}

// ---------- camera ----------
function targetPoint() { const t = targets.get(state.sel); return t && t.pose ? t.model.position.clone() : body.position.clone(); }
function lookAtTarget() {
  const t = targetPoint(), back = t.clone().setZ(0);
  if (back.lengthSq() < 1e-6) back.set(1, 1, 0);
  back.normalize();
  controls.target.copy(t);
  camera.position.set(t.x + back.x * 1.6 + back.y * 0.9, t.y + back.y * 1.6 - back.x * 0.9, t.z + 1.4);    // from beyond the target, a little to the side
}
$('show-map').onchange = (e) => { mapLayer.visible = e.target.checked; };
$('map-clear').onclick = clearMap;
$('show-overview').onchange = (e) => { overview.visible = e.target.checked; };
$('show-target').onchange = (e) => { for (const l of Object.values(targetLayers)) l.visible = e.target.checked; };
$('color-mode').onchange = (e) => { state.colorMode = e.target.value; colorOverview(); };

// ---------- start / stop ----------
const STATE_TEXT = { running: '실행 중', starting: '켜는 중…', stopping: '끄는 중…', stopped: '꺼짐', external: '터미널에서 실행됨 (여기서 끌 수 없음)' };
let socket = null;
function sendCmd(obj) { if (socket && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(obj)); }
$('start-all').onclick = () => sendCmd({ cmd: 'start_all' });
$('stop-all').onclick = () => sendCmd({ cmd: 'stop_all' });
// One regression case: every topic for the chosen seconds into regression_cases/<date>_<scene> on the robot.
$('rec-start').onclick = () => sendCmd({ cmd: 'record', scene: $('rec-scene').value, seconds: Number($('rec-seconds').value) || 10 });

// IMU topics, alive while they keep arriving at this robot: its own /imu/slam (no roll/pitch/yaw in it),
// then the other robots' /<agent>/imu/data_filtered.
function showAgents(list) {
  const ul = $('agents');
  for (const a of list) {
    let li = ul.querySelector(`li[data-agent="${a.name}"]`);
    if (!li) {
      li = document.createElement('li');
      li.dataset.agent = a.name;
      li.innerHTML = '<i></i><b></b><span></span>';
      li.querySelector('b').textContent = a.name;
      ul.appendChild(li);
    }
    li.className = a.alive ? 'on' : 'off';
    li.querySelector('span').textContent = a.alive
      ? `${fmt(a.rate, 0)} Hz` + (a.roll === undefined ? '' : ` · roll ${fmt(a.roll, 1)}° pitch ${fmt(a.pitch, 1)}° yaw ${fmt(a.yaw, 1)}°`)
      : (a.age_s === null || a.age_s === undefined ? '수신 없음' : `끊김 (${fmt(a.age_s, 0)}초 전 마지막 수신)`);
  }
}

function onProcs(m) {
  const ul = $('procs');
  for (const p of m.list) {
    let li = ul.querySelector(`li[data-name="${p.name}"]`);
    if (!li) {
      li = document.createElement('li');
      li.dataset.name = p.name;
      li.innerHTML = '<i></i><div><b></b><small></small></div><button></button>';
      li.querySelector('b').textContent = p.label;
      li.querySelector('button').onclick = () => sendCmd({ cmd: li.dataset.action, name: p.name });
      ul.appendChild(li);
    }
    const failed = p.failed;
    li.className = failed ? 'failed' : p.state;
    li.querySelector('small').textContent = failed ? `꺼짐 (오류로 종료, 코드 ${p.exit_code}) — 실행 로그 확인` : STATE_TEXT[p.state];
    const btn = li.querySelector('button'), on = p.state === 'running' || p.state === 'starting';
    li.dataset.action = on ? 'stop' : 'start';
    btn.textContent = on ? '끄기' : '켜기';
    btn.disabled = p.state === 'stopping' || p.state === 'external';
  }
  if (!$('run-note').dataset.hold) {
    $('run-note').textContent = m.timeout_s > 0
      ? `이 페이지를 닫으면 ${m.timeout_s.toFixed(0)}초 뒤 웹 서버와 여기서 켠 것들이 모두 꺼집니다.`
      : '서버를 끄면 여기서 켠 것들도 같이 꺼집니다.';
  }
  const rec = m.record;       // missing while the server is still one started before this button existed
  $('rec').hidden = !rec;     // that server ignores the command: no button is better than one that does nothing
  if (rec) {
    const on = rec.state === 'running' || rec.state === 'starting' || rec.state === 'stopping';
    const last = rec.log.filter((line) => line.startsWith('[case] ')).pop();
    $('rec-start').disabled = on;
    $('rec-start').textContent = on ? '녹화 중…' : '녹화';
    $('rec-note').className = 'note' + (rec.failed ? ' bad' : '');
    $('rec-note').textContent = (rec.failed ? `녹화 실패 (코드 ${rec.exit_code}). ` : '') + (last ? last.slice(7) : '');
  }
  const log = m.list.concat(rec || []).filter((p) => p.log.length).map((p) => `── ${p.label} ──\n` + p.log.join('\n')).join('\n\n');
  const pre = $('run-log-text');
  if (pre.textContent !== log) { pre.textContent = log; pre.scrollTop = pre.scrollHeight; }
}

function onNote(m) {
  const el = $('run-note');
  el.textContent = m.text; el.className = 'note bad'; el.dataset.hold = '1';
  clearTimeout(onNote.timer);
  onNote.timer = setTimeout(() => { el.className = 'note'; delete el.dataset.hold; }, 6000);
}

// ---------- connection ----------
function connect() {
  const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws');
  ws.binaryType = 'arraybuffer';
  const conn = $('conn');
  ws.onopen = () => { socket = ws; conn.className = 'pill ok'; conn.textContent = '연결됨'; };
  ws.onclose = () => { conn.className = 'pill bad'; conn.textContent = '연결 끊김'; setTimeout(connect, 1000); };
  ws.onmessage = (ev) => {
    if (typeof ev.data !== 'string') { onCloud(ev.data); return; }
    const m = JSON.parse(ev.data);
    if (m.t === 'pose') onPose(m);
    else if (m.t === 'twist') onTwist(m);
    else if (m.t === 'level') onLevel(m);
    else if (m.t === 'slam') onSlam(m);
    else if (m.t === 'slots') onSlots(m);
    else if (m.t === 'ests') onEsts(m);
    else if (m.t === 'status') onStatus(m);
    else if (m.t === 'procs') onProcs(m);
    else if (m.t === 'note') onNote(m);
  };
}
connect();

function frame() {
  resize();
  const showModel = $('show-model').checked, showTrail = $('show-trail').checked;
  for (const t of targets.values()) {
    // A target without a fresh pose is no longer tracked: its model goes, its trail stays for reference.
    const fresh = isFresh(t);
    t.model.visible = showModel && fresh;
    t.modelMat.opacity = t.slot === state.sel ? 0.55 : 0.35;
    t.sight.visible = t.model.visible;
    const k = goalOf(t);
    if (t.goalK !== k) {        // tag above the "A1" label: which target the controller sends it to
      if (t.goal) t.model.remove(t.goal);
      t.goal = k ? label('→ target' + k, slotCss(k - 1), 0.5) : null;
      if (t.goal) { t.goal.position.z = 0.36; t.model.add(t.goal); }
      t.goalK = k;
    }
    t.trail.visible = showTrail;
  }
  slotMarks.visible = performance.now() - slotsAt < 2000;      // the publisher is gone: no marks
  estMarks.visible = performance.now() - estsAt < 1000;
  controls.update();
  if (renderer) renderer.render(scene, camera);
  drawYaw();
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
