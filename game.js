'use strict';

// ===== 設定 =====
const TOTAL_LAPS = 3;
const ROAD_HALF = 75;          // 道幅の半分(px)
const SAMPLE_SPACING = 10;     // コース中心線のサンプル間隔(px)
const CAR_RADIUS = 15;

// コースの制御点（閉じたループ。Catmull-Rom スプラインで滑らかにつなぐ）
const CONTROL_POINTS = [
  [400, 1150], [400, 700], [600, 400], [1000, 350], [1250, 600], [1200, 900],
  [1500, 1050], [1900, 800], [2000, 450], [2400, 350], [2750, 550], [2800, 1000],
  [2550, 1300], [2700, 1650], [2400, 1900], [1500, 1850], [1100, 1600], [800, 1900],
  [500, 1900], [400, 1650],
];

// ===== コース生成 =====
function catmull(p0, p1, p2, p3, t) {
  const t2 = t * t, t3 = t2 * t;
  const f = (a, b, c, d) => 0.5 * ((2 * b) + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2 + (-a + 3 * b - 3 * c + d) * t3);
  return [f(p0[0], p1[0], p2[0], p3[0]), f(p0[1], p1[1], p2[1], p3[1])];
}

function buildTrack(cp) {
  // 細かく分割
  const dense = [];
  const n = cp.length;
  for (let i = 0; i < n; i++) {
    const p0 = cp[(i - 1 + n) % n], p1 = cp[i], p2 = cp[(i + 1) % n], p3 = cp[(i + 2) % n];
    for (let s = 0; s < 60; s++) dense.push(catmull(p0, p1, p2, p3, s / 60));
  }
  // 弧長で等間隔に再サンプリング
  const pts = [dense[0]];
  let acc = 0;
  for (let i = 1; i <= dense.length; i++) {
    const a = dense[i - 1], b = dense[i % dense.length];
    let seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
    let start = 0;
    while (acc + (seg - start) >= SAMPLE_SPACING) {
      const need = SAMPLE_SPACING - acc;
      start += need;
      const t = start / seg;
      pts.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
      acc = 0;
    }
    acc += seg - start;
  }
  if (Math.hypot(pts[pts.length - 1][0] - pts[0][0], pts[pts.length - 1][1] - pts[0][1]) < SAMPLE_SPACING * 0.5) pts.pop();

  const N = pts.length;
  const tangents = pts.map((p, i) => {
    const a = pts[(i - 1 + N) % N], b = pts[(i + 1) % N];
    return Math.atan2(b[1] - a[1], b[0] - a[0]);
  });
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const [x, y] of pts) { minX = Math.min(minX, x); minY = Math.min(minY, y); maxX = Math.max(maxX, x); maxY = Math.max(maxY, y); }
  return { pts, tangents, N, bounds: { minX, minY, maxX, maxY } };
}

const track = buildTrack(CONTROL_POINTS);

function angleDiff(a, b) {
  let d = a - b;
  while (d > Math.PI) d -= Math.PI * 2;
  while (d < -Math.PI) d += Math.PI * 2;
  return d;
}

function nearestIndex(x, y, hint) {
  const { pts, N } = track;
  let best = -1, bestD = Infinity;
  const scan = (i) => {
    const p = pts[(i + N) % N];
    const d = (p[0] - x) ** 2 + (p[1] - y) ** 2;
    if (d < bestD) { bestD = d; best = (i + N) % N; }
  };
  if (hint == null) for (let i = 0; i < N; i++) scan(i);
  else for (let i = hint - 30; i <= hint + 30; i++) scan(i);
  // 見失った場合は全探索
  if (hint != null && bestD > (ROAD_HALF * 4) ** 2) return nearestIndex(x, y, null);
  return { idx: best, dist: Math.sqrt(bestD) };
}

// ===== 車 =====
const COLORS = ['#e63946', '#1d7cf2', '#2ecc71', '#f39c12', '#9b59b6', '#ecf0f1'];
const NAMES = ['あなた', 'ブルー', 'グリーン', 'オレンジ', 'パープル', 'ホワイト'];

class Car {
  constructor(id, isPlayer, idx, lateral) {
    this.id = id;
    this.isPlayer = isPlayer;
    this.color = COLORS[id];
    this.name = NAMES[id];
    const p = track.pts[idx], a = track.tangents[idx];
    this.x = p[0] - Math.sin(a) * lateral;
    this.y = p[1] + Math.cos(a) * lateral;
    this.angle = a;
    this.vx = 0; this.vy = 0;
    this.idx = idx;
    this.lap = 0;
    this.lapStart = null;
    this.lapTimes = [];
    this.finished = false;
    this.finishTime = 0;
    this.offroad = false;
    this.drifting = false;
    // AI のパラメータ
    this.skill = 0.86 + Math.random() * 0.1;
    this.laneOffset = 0;
    this.lanePhase = Math.random() * 10;
    this.input = { up: false, down: false, left: false, right: false, drift: false, steer: 0 };
  }
  get speed() { return Math.hypot(this.vx, this.vy); }
  get progress() { return this.lap * track.N + this.idx; }
}

const PHYS = {
  accel: 330, brake: 600, reverse: 180, maxSpeed: 560, maxReverse: 160,
  drag: 0.35, turnRate: 2.7, grip: 9, driftGrip: 1.6, offroadMax: 230, offroadDrag: 2.2,
};

function updateCar(car, dt, raceTime) {
  const inp = car.input;
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  const rx = -fy, ry = fx;
  let vf = car.vx * fx + car.vy * fy;
  let vr = car.vx * rx + car.vy * ry;

  const maxSpd = (car.offroad ? PHYS.offroadMax : PHYS.maxSpeed) * (car.isPlayer ? 1 : car.speedMul || 1);

  if (car.finished && car.isPlayer) { inp.up = false; inp.down = false; }
  if (inp.up) {
    if (vf < maxSpd) vf += PHYS.accel * dt * (1 - Math.max(0, vf) / (maxSpd * 1.15));
  } else if (inp.down) {
    if (vf > 0) vf -= PHYS.brake * dt;
    else if (vf > -PHYS.maxReverse) vf -= PHYS.reverse * dt;
  }
  vf -= vf * PHYS.drag * dt;
  if (car.offroad) {
    vf -= vf * PHYS.offroadDrag * dt;
    if (vf > maxSpd) vf -= (vf - maxSpd) * 3 * dt;
  }
  if (!inp.up && !inp.down && Math.abs(vf) < 8) vf = 0;

  // ハンドル
  let steer = inp.steer;
  if (steer === 0) steer = (inp.right ? 1 : 0) - (inp.left ? 1 : 0);
  const spdFactor = Math.max(-1, Math.min(1, vf / 120));
  const highSpeedDamp = 1 - 0.35 * Math.min(1, Math.abs(vf) / PHYS.maxSpeed);
  const driftBoost = inp.drift ? 1.35 : 1;
  car.angle += steer * PHYS.turnRate * spdFactor * highSpeedDamp * driftBoost * dt;

  // 横方向のグリップ
  car.drifting = inp.drift && Math.abs(vf) > 150;
  const grip = car.drifting ? PHYS.driftGrip : PHYS.grip;
  vr *= Math.exp(-grip * dt);
  if (car.drifting) vf -= vf * 0.25 * dt;

  const nfx = Math.cos(car.angle), nfy = Math.sin(car.angle);
  car.vx = nfx * vf + -nfy * vr;
  car.vy = nfy * vf + nfx * vr;
  car.x += car.vx * dt;
  car.y += car.vy * dt;

  // ブレーキ痕
  if (Math.abs(vr) > 70 || (inp.down && vf > 250)) addSkid(car);
  else car.lastSkid = null;

  // コース上の位置と周回判定
  const prevIdx = car.idx;
  const near = nearestIndex(car.x, car.y, car.idx);
  car.idx = near.idx;
  car.offroad = near.dist > ROAD_HALF + 6;
  const d = car.idx - prevIdx;
  if (d < -track.N / 2) {
    car.lap++;
    if (car.lap >= 2 && car.lapStart != null) car.lapTimes.push(raceTime - car.lapStart);
    car.lapStart = raceTime;
    if (car.lap > TOTAL_LAPS && !car.finished) {
      car.finished = true;
      car.finishTime = raceTime;
      car.place = ++game.finishedCount;
    }
  } else if (d > track.N / 2) {
    car.lap--;
  }
}

// ===== AI =====
function updateAI(car, dt, player) {
  const { pts, tangents, N } = track;
  const spd = car.speed;
  car.lanePhase += dt * 0.4;
  car.laneOffset = Math.sin(car.lanePhase) * 25;

  const look = Math.round(7 + spd / 30);
  const ti = (car.idx + look) % N;
  const ta = tangents[ti];
  const tx = pts[ti][0] - Math.sin(ta) * car.laneOffset;
  const ty = pts[ti][1] + Math.cos(ta) * car.laneOffset;
  const desired = Math.atan2(ty - car.y, tx - car.x);
  const diff = angleDiff(desired, car.angle);
  car.input.steer = Math.max(-1, Math.min(1, diff * 2.8));

  // 先のカーブのきつさから目標速度を決める
  let curve = 0;
  for (let k = 5; k <= 45; k += 5) curve = Math.max(curve, Math.abs(angleDiff(tangents[(car.idx + k) % N], tangents[car.idx])));
  // ラバーバンド（離されすぎ・離しすぎを少し補正）
  const gap = (player.progress - car.progress) / N;
  car.speedMul = car.skill * (1 + Math.max(-0.08, Math.min(0.08, gap * 0.12)));
  const target = PHYS.maxSpeed * car.speedMul * (1 - Math.min(0.6, curve * 0.55));

  const reversing = Math.abs(diff) > 2.2 && spd < 60;
  if (reversing) {
    car.input.up = false; car.input.down = true; car.input.steer = -car.input.steer;
  } else if (spd > target + 30) {
    car.input.up = false; car.input.down = true;
  } else {
    car.input.up = spd < target; car.input.down = false;
  }
  car.input.drift = false;
  if (car.finished) { car.input.up = false; car.input.down = car.speed > 20; }
}

// ===== 車同士の衝突 =====
function collideCars(cars) {
  for (let i = 0; i < cars.length; i++) {
    for (let j = i + 1; j < cars.length; j++) {
      const a = cars[i], b = cars[j];
      const dx = b.x - a.x, dy = b.y - a.y;
      const d = Math.hypot(dx, dy);
      const min = CAR_RADIUS * 2;
      if (d > 0 && d < min) {
        const nx = dx / d, ny = dy / d;
        const push = (min - d) / 2;
        a.x -= nx * push; a.y -= ny * push;
        b.x += nx * push; b.y += ny * push;
        const rel = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny;
        if (rel < 0) {
          const imp = -rel * 0.8 / 2;
          a.vx -= nx * imp; a.vy -= ny * imp;
          b.vx += nx * imp; b.vy += ny * imp;
          if (a.isPlayer || b.isPlayer) sound.bump(Math.min(1, -rel / 300));
        }
      }
    }
  }
}

// ===== 障害物（観客席・柱・木）=====
// { type: 'circle', x, y, r } または { type: 'box', x, y, angle, hw, hh }（hw: 前後方向の半分, hh: 横方向の半分）
const obstacles = [];
function collideObstacles(car) {
  for (const o of obstacles) {
    let nx, ny, dist;
    if (o.type === 'circle') {
      const dx = car.x - o.x, dy = car.y - o.y;
      if (Math.abs(dx) > o.r + CAR_RADIUS || Math.abs(dy) > o.r + CAR_RADIUS) continue;
      dist = Math.hypot(dx, dy);
      if (dist >= o.r + CAR_RADIUS || dist === 0) continue;
      nx = dx / dist; ny = dy / dist;
      dist -= o.r;
    } else {
      const c = Math.cos(o.angle), s = Math.sin(o.angle);
      const dx = car.x - o.x, dy = car.y - o.y;
      const lx = dx * c + dy * s, ly = -dx * s + dy * c;
      const qx = Math.max(-o.hw, Math.min(o.hw, lx)), qy = Math.max(-o.hh, Math.min(o.hh, ly));
      let ex = lx - qx, ey = ly - qy;
      dist = Math.hypot(ex, ey);
      if (dist >= CAR_RADIUS) continue;
      if (dist === 0) { // 中に入り込んだ場合は一番近い辺から外へ
        const px = o.hw - Math.abs(lx), py = o.hh - Math.abs(ly);
        if (px < py) { ex = Math.sign(lx) || 1; ey = 0; dist = -px; } else { ex = 0; ey = Math.sign(ly) || 1; dist = -py; }
      } else { ex /= dist; ey /= dist; }
      nx = ex * c - ey * s; ny = ex * s + ey * c;
    }
    const push = CAR_RADIUS - dist;
    car.x += nx * push; car.y += ny * push;
    const vn = car.vx * nx + car.vy * ny;
    if (vn < 0) {
      car.vx -= nx * vn * 1.3; car.vy -= ny * vn * 1.3;
      car.vx *= 0.85; car.vy *= 0.85;
      if (car.isPlayer) sound.bump(Math.min(1, -vn / 300));
    }
  }
}

// ===== ブレーキ痕 =====
function addSkid(car) {
  const back = 13;
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  const cx = car.x - fx * back, cy = car.y - fy * back;
  const w = 11;
  const L = [cx - fy * w, cy + fx * w], R = [cx + fy * w, cy - fx * w];
  if (car.lastSkid) {
    pushSkidQuad(car.lastSkid[0], L);
    pushSkidQuad(car.lastSkid[1], R);
  }
  car.lastSkid = [L, R];
}

// ===== サウンド（WebAudio）=====
const sound = {
  ctx: null, osc: null, gain: null,
  init() {
    try {
      this.ctx = new (window.AudioContext || window.webkitAudioContext)();
      this.osc = this.ctx.createOscillator();
      this.osc.type = 'sawtooth';
      const filter = this.ctx.createBiquadFilter();
      filter.type = 'lowpass'; filter.frequency.value = 900;
      this.gain = this.ctx.createGain();
      this.gain.gain.value = 0;
      this.osc.connect(filter).connect(this.gain).connect(this.ctx.destination);
      this.osc.start();
    } catch (e) { this.ctx = null; }
  },
  engine(speed, throttle) {
    if (!this.ctx) return;
    const t = this.ctx.currentTime;
    this.osc.frequency.setTargetAtTime(45 + speed * 0.28, t, 0.05);
    this.gain.gain.setTargetAtTime(throttle ? 0.06 : 0.035, t, 0.1);
  },
  beep(freq, dur = 0.15) {
    if (!this.ctx) return;
    const o = this.ctx.createOscillator(), g = this.ctx.createGain();
    o.frequency.value = freq; o.type = 'square';
    g.gain.setValueAtTime(0.08, this.ctx.currentTime);
    g.gain.exponentialRampToValueAtTime(0.001, this.ctx.currentTime + dur);
    o.connect(g).connect(this.ctx.destination);
    o.start(); o.stop(this.ctx.currentTime + dur);
  },
  bump(v) { if (v > 0.15) this.beep(90, 0.08 * v + 0.04); },
  mute() { if (this.ctx) this.gain.gain.setTargetAtTime(0, this.ctx.currentTime, 0.1); },
};

// ===== 入力 =====
const keys = { up: false, down: false, left: false, right: false, drift: false };
const KEYMAP = {
  ArrowUp: 'up', KeyW: 'up', ArrowDown: 'down', KeyS: 'down',
  ArrowLeft: 'left', KeyA: 'left', ArrowRight: 'right', KeyD: 'right', Space: 'drift',
};
addEventListener('keydown', (e) => {
  if (KEYMAP[e.code]) { keys[KEYMAP[e.code]] = true; e.preventDefault(); }
  if (e.code === 'KeyR' && game.state !== 'title') startRace();
  if (e.code === 'Enter' && (game.state === 'title' || game.state === 'result')) startRace();
});
addEventListener('keyup', (e) => { if (KEYMAP[e.code]) keys[KEYMAP[e.code]] = false; });
addEventListener('blur', () => { for (const k in keys) keys[k] = false; });

document.querySelectorAll('#touch .btn').forEach((el) => {
  const k = el.dataset.k;
  const on = (e) => { e.preventDefault(); keys[k] = true; el.classList.add('on'); };
  const off = (e) => { e.preventDefault(); keys[k] = false; el.classList.remove('on'); };
  el.addEventListener('pointerdown', on);
  el.addEventListener('pointerup', off);
  el.addEventListener('pointercancel', off);
  el.addEventListener('pointerleave', off);
});

// ===== ゲーム状態 =====
const game = {
  state: 'title', // title | countdown | race | result
  cars: [], player: null, time: 0, countdown: 0, finishedCount: 0,
  camX: 0, camY: 0, zoom: 1,
};

function loadBest() { try { return parseFloat(localStorage.getItem('turbo-best-lap')) || null; } catch (e) { return null; } }
function saveBest(t) { try { localStorage.setItem('turbo-best-lap', String(t)); } catch (e) { /* 保存できない環境では無視 */ } }
let bestLap = loadBest();

function startRace(byUser = true) {
  if (byUser && !sound.ctx) sound.init();
  if (sound.ctx && sound.ctx.state === 'suspended') sound.ctx.resume();
  clearSkids();
  for (const m of carMeshes.values()) m.root.visible = true;
  const N = track.N;
  game.cars = [];
  // スターティンググリッド（プレイヤーは最後尾）
  const slots = [[5, -32], [11, 32], [17, -32], [23, 32], [29, -32], [35, 32]];
  const order = [1, 2, 3, 4, 5, 0];
  order.forEach((id, i) => {
    const [back, lat] = slots[i];
    game.cars.push(new Car(id, id === 0, N - back, lat));
  });
  game.player = game.cars.find((c) => c.isPlayer);
  game.time = 0;
  game.countdown = 3.999;
  game.lastBeep = 4;
  game.finishedCount = 0;
  game.state = 'countdown';
  game.camAngle = game.player.angle;
  document.getElementById('overlay').classList.add('hidden');
}

function finishRace() {
  game.state = 'result';
  sound.mute();
  const p = game.player;
  const best = Math.min(...p.lapTimes);
  let newRecord = false;
  if (!bestLap || best < bestLap) { bestLap = best; saveBest(best); newRecord = true; }
  const ranking = [...game.cars].sort(rankCompare);
  const rows = ranking.map((c, i) => `${i + 1}位　${c.name}${c.finished ? '　' + fmt(c.finishTime) : '　--'}`).join('<br>');
  document.querySelector('#overlay h1').textContent = p.place === 1 ? '優勝！' : `${p.place}位でゴール`;
  document.getElementById('msg').innerHTML =
    `タイム：${fmt(p.finishTime)}<br>ベストラップ：${fmt(best)}${newRecord ? '　<b style="color:#ffd23f">NEW RECORD!</b>' : ''}<br><br>${rows}`;
  document.getElementById('start').textContent = 'もう一度';
  document.getElementById('overlay').classList.remove('hidden');
}

document.getElementById('start').addEventListener('click', () => startRace());

function rankCompare(a, b) {
  if (a.finished && b.finished) return a.place - b.place;
  if (a.finished) return -1;
  if (b.finished) return 1;
  return b.progress - a.progress;
}

function fmt(t) {
  if (t == null || !isFinite(t)) return '--:--.--';
  const m = Math.floor(t / 60), s = t - m * 60;
  return `${m}:${s.toFixed(2).padStart(5, '0')}`;
}

// ===== 更新 =====
function update(dt) {
  if (game.state === 'countdown') {
    game.countdown -= dt;
    const n = Math.ceil(game.countdown);
    if (n < game.lastBeep) { game.lastBeep = n; sound.beep(n > 0 ? 440 : 880, n > 0 ? 0.15 : 0.4); }
    if (game.countdown <= 0) { game.state = 'race'; game.goFlash = 1; }
  }
  const racing = game.state === 'race' || game.state === 'result';
  if (racing) game.time += dt;

  const p = game.player;
  for (const car of game.cars) {
    if (car.isPlayer) {
      Object.assign(car.input, keys, { steer: 0 });
      if (!racing) { car.input.up = false; car.input.down = false; }
    } else {
      if (racing) updateAI(car, dt, p);
      else { car.input.up = false; car.input.down = false; car.input.steer = 0; }
    }
    updateCar(car, dt, game.time);
  }
  collideCars(game.cars);
  for (const car of game.cars) collideObstacles(car);

  if (game.state === 'race' && p.finished) {
    game.resultDelay = (game.resultDelay ?? 1.5) - dt;
    if (game.resultDelay <= 0) { game.resultDelay = null; finishRace(); }
  }
  if (game.goFlash) game.goFlash = Math.max(0, game.goFlash - dt);
  if (game.state === 'race') sound.engine(p.speed, p.input.up);

}

// ===== 3D 描画（Three.js）=====
// 2D の座標 (x, y) を 3D の (x, z) に対応させる。y 軸が上。
const canvas = document.getElementById('c');
const hud = document.getElementById('hud');
const hctx = hud.getContext('2d');
const ctx = hctx; // HUD 描画用
let W = 0, H = 0, DPR = 1;

const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, logarithmicDepthBuffer: true });
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.outputEncoding = THREE.sRGBEncoding;

const SKY = 0x8ec5ea;
const scene = new THREE.Scene();
scene.background = new THREE.Color(SKY);
scene.fog = new THREE.Fog(SKY, 1400, 5200);

const camera = new THREE.PerspectiveCamera(65, 1, 2, 9000);

scene.add(new THREE.HemisphereLight(0xdfefff, 0x4a6b3a, 0.75));
const sun = new THREE.DirectionalLight(0xfff3dd, 0.9);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -450, right: 450, top: 450, bottom: -450, near: 10, far: 2000 });
sun.shadow.bias = -0.0005;
scene.add(sun, sun.target);

function resize() {
  DPR = Math.min(2, window.devicePixelRatio || 1);
  W = innerWidth; H = innerHeight;
  renderer.setPixelRatio(DPR);
  renderer.setSize(W, H, false);
  hud.width = W * DPR; hud.height = H * DPR;
  camera.aspect = W / H;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
resize();

// ---- テクスチャ（Canvas で生成）----
function canvasTexture(w, h, draw, repeat = true) {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  draw(c.getContext('2d'), w, h);
  const t = new THREE.CanvasTexture(c);
  if (repeat) t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.encoding = THREE.sRGBEncoding;
  t.anisotropy = renderer.capabilities.getMaxAnisotropy();
  return t;
}
function noise(g, w, h, base, amount, n) {
  g.fillStyle = base; g.fillRect(0, 0, w, h);
  for (let i = 0; i < n; i++) {
    const v = Math.random() * amount;
    g.fillStyle = Math.random() < 0.5 ? `rgba(255,255,255,${v})` : `rgba(0,0,0,${v})`;
    g.fillRect(Math.random() * w, Math.random() * h, 2, 2);
  }
}
const roadTex = canvasTexture(256, 256, (g, w, h) => {
  noise(g, w, h, '#53575c', 0.12, 6000);
  g.fillStyle = 'rgba(255,255,255,.85)';
  g.fillRect(w / 2 - 3, 0, 6, h / 2);           // センターの破線
  g.fillRect(8, 0, 5, h); g.fillRect(w - 13, 0, 5, h); // 白線
});
const curbTex = canvasTexture(16, 64, (g, w, h) => {
  g.fillStyle = '#e8e8e8'; g.fillRect(0, 0, w, h);
  g.fillStyle = '#d62828'; g.fillRect(0, 0, w, h / 2);
});
const grassTex = canvasTexture(256, 256, (g, w, h) => {
  noise(g, w, h, '#4b8a43', 0.1, 9000);
  g.fillStyle = 'rgba(255,255,255,.04)';
  g.fillRect(0, 0, w / 2, h);
});
grassTex.repeat.set(70, 70);
const checkerTex = canvasTexture(64, 64, (g, w, h) => {
  const s = 8;
  for (let i = 0; i < w / s; i++) for (let j = 0; j < h / s; j++) {
    g.fillStyle = (i + j) % 2 ? '#111' : '#fff'; g.fillRect(i * s, j * s, s, s);
  }
});

// ---- 地面 ----
const center = { x: (track.bounds.minX + track.bounds.maxX) / 2, y: (track.bounds.minY + track.bounds.maxY) / 2 };
const ground = new THREE.Mesh(new THREE.PlaneGeometry(14000, 14000), new THREE.MeshLambertMaterial({ map: grassTex }));
ground.rotation.x = -Math.PI / 2;
ground.position.set(center.x, 0, center.y);
ground.receiveShadow = true;
scene.add(ground);

// ---- コースに沿った帯状メッシュ ----
function makeStrip(offA, offB, y, vLen, mat) {
  const { pts, tangents, N } = track;
  const pos = [], uv = [], idx = [];
  for (let i = 0; i <= N; i++) {
    const p = pts[i % N], a = tangents[i % N];
    const rx = -Math.sin(a), ry = Math.cos(a);
    pos.push(p[0] + rx * offA, y, p[1] + ry * offA, p[0] + rx * offB, y, p[1] + ry * offB);
    const v = (i * SAMPLE_SPACING) / vLen;
    uv.push(0, v, 1, v);
    if (i < N) { const k = i * 2; idx.push(k, k + 2, k + 1, k + 1, k + 2, k + 3); }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx);
  g.computeVertexNormals();
  const m = new THREE.Mesh(g, mat);
  m.receiveShadow = true;
  scene.add(m);
  return m;
}
const roadMat = new THREE.MeshLambertMaterial({ map: roadTex, side: THREE.DoubleSide });
const curbMat = new THREE.MeshLambertMaterial({ map: curbTex, side: THREE.DoubleSide });
makeStrip(-ROAD_HALF, ROAD_HALF, 0.6, 200, roadMat);
makeStrip(-ROAD_HALF - 12, -ROAD_HALF, 0.4, 48, curbMat);
makeStrip(ROAD_HALF, ROAD_HALF + 12, 0.4, 48, curbMat);

// ---- スタートライン・ゲート ----
(function startGate() {
  const p = track.pts[0], a = track.tangents[0];
  const line = new THREE.Mesh(new THREE.PlaneGeometry(16, ROAD_HALF * 2), new THREE.MeshLambertMaterial({ map: checkerTex }));
  checkerTex.repeat.set(1, 6);
  line.rotation.set(-Math.PI / 2, 0, a); // PlaneGeometry は XY 平面
  line.rotation.order = 'YXZ';
  line.rotation.set(-Math.PI / 2, -a, 0, 'YXZ');
  line.position.set(p[0], 0.9, p[1]);
  line.receiveShadow = true;
  scene.add(line);

  const gate = new THREE.Group();
  const postMat = new THREE.MeshStandardMaterial({ color: 0x333a44, roughness: 0.6 });
  for (const s of [-1, 1]) {
    const post = new THREE.Mesh(new THREE.BoxGeometry(6, 70, 6), postMat);
    post.position.set(0, 35, s * (ROAD_HALF + 20));
    post.castShadow = true;
    const off = s * (ROAD_HALF + 20);
    obstacles.push({ type: 'circle', x: p[0] - Math.sin(a) * off, y: p[1] + Math.cos(a) * off, r: 5 });
    gate.add(post);
  }
  const bannerTex = canvasTexture(512, 64, (g, w, h) => {
    g.fillStyle = '#c0392b'; g.fillRect(0, 0, w, h);
    g.fillStyle = '#ffd23f'; g.font = 'bold italic 44px system-ui, sans-serif';
    g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText('TURBO CIRCUIT', w / 2, h / 2 + 2);
  }, false);
  const banner = new THREE.Mesh(new THREE.BoxGeometry(4, 16, ROAD_HALF * 2 + 46),
    [postMat, postMat, postMat, postMat, new THREE.MeshBasicMaterial({ map: bannerTex }), new THREE.MeshBasicMaterial({ map: bannerTex })]);
  // BoxGeometry の ±X 面にバナーを貼る。テキストの向きを合わせるため面を回転
  banner.rotation.y = Math.PI / 2;
  const bannerHolder = new THREE.Group();
  bannerHolder.add(banner);
  bannerHolder.rotation.y = -Math.PI / 2;
  bannerHolder.position.y = 70;
  banner.castShadow = true;
  gate.add(bannerHolder);
  gate.position.set(p[0], 0, p[1]);
  gate.rotation.y = -a;
  scene.add(gate);

  // 観客席
  const standMat = new THREE.MeshStandardMaterial({ color: 0x9aa3ad, roughness: 0.8 });
  const seatMat = new THREE.MeshStandardMaterial({ color: 0x2a6fdb, roughness: 0.7 });
  const stand = new THREE.Group();
  for (let i = 0; i < 5; i++) {
    const step = new THREE.Mesh(new THREE.BoxGeometry(360, 10 + i * 10, 18), i % 2 ? seatMat : standMat);
    step.position.set(0, (10 + i * 10) / 2, i * 18);
    step.castShadow = step.receiveShadow = true;
    stand.add(step);
  }
  const roof = new THREE.Mesh(new THREE.BoxGeometry(380, 4, 110), standMat);
  roof.position.set(0, 90, 40);
  roof.castShadow = true;
  stand.add(roof);
  // コースの左側（進行方向に対して）に配置
  const side = -(ROAD_HALF + 45);
  stand.position.set(p[0] - Math.sin(a) * side - Math.cos(a) * 60, 0, p[1] + Math.cos(a) * side - Math.sin(a) * 60);
  stand.rotation.y = -a + Math.PI;
  scene.add(stand);
  game.standPos = { x: stand.position.x, y: stand.position.z };
  // 当たり判定（段の奥行き 0〜81 を、コースから離れる向きに）
  const mid = 36;
  obstacles.push({
    type: 'box', angle: a, hw: 182, hh: 46,
    x: stand.position.x + Math.sin(a) * mid, y: stand.position.z - Math.cos(a) * mid,
  });
})();

// ---- 木と山 ----
(function scenery() {
  const { pts, N } = track;
  const clearance = (x, y) => {
    let best = Infinity;
    for (let i = 0; i < N; i += 2) best = Math.min(best, (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2);
    return Math.sqrt(best);
  };
  const spots = [];
  const { minX, minY, maxX, maxY } = track.bounds;
  let tries = 0;
  while (spots.length < 420 && tries++ < 6000) {
    const x = minX - 900 + Math.random() * (maxX - minX + 1800);
    const y = minY - 900 + Math.random() * (maxY - minY + 1800);
    if (clearance(x, y) < ROAD_HALF + 70) continue;
    if (game.standPos && Math.hypot(x - game.standPos.x, y - game.standPos.y) < 280) continue;
    spots.push([x, y, 0.7 + Math.random() * 0.8]);
  }
  const trunkGeo = new THREE.CylinderGeometry(3, 4.5, 20, 6); trunkGeo.translate(0, 10, 0);
  const leafGeo = new THREE.ConeGeometry(20, 56, 7); leafGeo.translate(0, 46, 0);
  const trunks = new THREE.InstancedMesh(trunkGeo, new THREE.MeshLambertMaterial({ color: 0x6b4a2b }), spots.length);
  const leaves = new THREE.InstancedMesh(leafGeo, new THREE.MeshLambertMaterial({ color: 0x2f6b34 }), spots.length);
  const m = new THREE.Matrix4(), q = new THREE.Quaternion(), s = new THREE.Vector3(), v = new THREE.Vector3();
  const col = new THREE.Color();
  spots.forEach(([x, y, k], i) => {
    q.setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.random() * 6);
    s.set(k, k, k); v.set(x, 0, y);
    m.compose(v, q, s);
    trunks.setMatrixAt(i, m);
    leaves.setMatrixAt(i, m);
    leaves.setColorAt(i, col.setHSL(0.3 + Math.random() * 0.06, 0.45, 0.25 + Math.random() * 0.1));
  });
  trunks.castShadow = leaves.castShadow = true;
  for (const [x, y, k] of spots) obstacles.push({ type: 'circle', x, y, r: 6 * k });
  scene.add(trunks, leaves);

  const mountMat = new THREE.MeshLambertMaterial({ color: 0x6f8f72, flatShading: true });
  const snowMat = new THREE.MeshLambertMaterial({ color: 0xf2f5f7, flatShading: true });
  for (let i = 0; i < 18; i++) {
    const ang = (i / 18) * Math.PI * 2 + Math.random() * 0.2;
    const r = 3300 + Math.random() * 600;
    const h = 500 + Math.random() * 700, rad = 600 + Math.random() * 400;
    const mt = new THREE.Mesh(new THREE.ConeGeometry(rad, h, 7), mountMat);
    mt.position.set(center.x + Math.cos(ang) * r, h / 2, center.y + Math.sin(ang) * r);
    mt.rotation.y = Math.random() * 3;
    scene.add(mt);
    const cap = new THREE.Mesh(new THREE.ConeGeometry(rad * 0.25, h * 0.25, 7), snowMat);
    cap.position.set(0, h * 0.375 + 1, 0);
    mt.add(cap);
  }
})();

// ---- 車のモデル ----
const wheelGeo = new THREE.CylinderGeometry(6, 6, 5, 14);
wheelGeo.rotateX(Math.PI / 2);
const wheelMat = new THREE.MeshStandardMaterial({ color: 0x1a1a1a, roughness: 0.9 });
const rimMat = new THREE.MeshStandardMaterial({ color: 0xbfc5cc, metalness: 0.6, roughness: 0.3 });
const rimGeo = new THREE.CylinderGeometry(3, 3, 5.4, 8); rimGeo.rotateX(Math.PI / 2);
const glassMat = new THREE.MeshStandardMaterial({ color: 0x1b2433, roughness: 0.15, metalness: 0.5 });
const lightMat = new THREE.MeshBasicMaterial({ color: 0xfff6d0 });
const tailMat = new THREE.MeshBasicMaterial({ color: 0xff2a2a });

function makeCarMesh(color) {
  const root = new THREE.Group();     // 位置・向き
  const body = new THREE.Group();     // 傾き（ロール・ピッチ）
  root.add(body);
  const paint = new THREE.MeshStandardMaterial({ color, roughness: 0.35, metalness: 0.3 });
  const add = (geo, mat, x, y, z, parent = body) => {
    const m = new THREE.Mesh(geo, mat);
    m.position.set(x, y, z); m.castShadow = true;
    parent.add(m);
    return m;
  };
  add(new THREE.BoxGeometry(44, 8, 22), paint, 0, 9, 0);           // 車体下部
  add(new THREE.BoxGeometry(16, 3, 20), paint, 13, 13.5, 0);       // ボンネット
  add(new THREE.BoxGeometry(20, 8, 18), glassMat, -3, 17, 0);      // キャビン（ガラス）
  add(new THREE.BoxGeometry(14, 1.5, 17), paint, -4, 21.5, 0);     // ルーフ
  add(new THREE.BoxGeometry(4, 1.5, 24), paint, -21, 19, 0);       // リアウイング
  add(new THREE.BoxGeometry(2, 6, 2), paint, -21, 15, -8);
  add(new THREE.BoxGeometry(2, 6, 2), paint, -21, 15, 8);
  add(new THREE.BoxGeometry(1, 3, 5), lightMat, 22.2, 10, -7);
  add(new THREE.BoxGeometry(1, 3, 5), lightMat, 22.2, 10, 7);
  add(new THREE.BoxGeometry(1, 3, 6), tailMat, -22.2, 10, -7);
  add(new THREE.BoxGeometry(1, 3, 6), tailMat, -22.2, 10, 7);
  add(new THREE.BoxGeometry(45, 1.2, 4), new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.4 }), 0, 13.2, 0); // ストライプ

  const wheels = [], steerPivots = [];
  for (const [x, z, front] of [[13, -11, true], [13, 11, true], [-13, -11, false], [-13, 11, false]]) {
    const pivot = new THREE.Group();
    pivot.position.set(x, 6, z);
    root.add(pivot);
    const w = new THREE.Mesh(wheelGeo, wheelMat);
    w.castShadow = true;
    w.add(new THREE.Mesh(rimGeo, rimMat));
    pivot.add(w);
    wheels.push(w);
    if (front) steerPivots.push(pivot);
  }
  scene.add(root);
  return { root, body, wheels, steerPivots, spin: 0, roll: 0, pitch: 0, lastVf: 0 };
}

const carMeshes = new Map();
function syncCarMeshes() {
  for (const car of game.cars) {
    if (!carMeshes.has(car.id)) carMeshes.set(car.id, makeCarMesh(car.color));
  }
}

function updateCarMesh(car, dt) {
  const m = carMeshes.get(car.id);
  m.root.position.set(car.x, 0, car.y);
  m.root.rotation.y = -car.angle;
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  const vf = car.vx * fx + car.vy * fy;
  const vr = car.vx * -fy + car.vy * fx;
  const k = 1 - Math.exp(-8 * dt);
  const accel = dt > 0 ? (vf - m.lastVf) / dt : 0;
  m.lastVf = vf;
  m.roll += (Math.max(-0.12, Math.min(0.12, -vr * 0.0009 - (car.input.steer || ((car.input.right ? 1 : 0) - (car.input.left ? 1 : 0))) * Math.abs(vf) * 0.00012)) - m.roll) * k;
  m.pitch += (Math.max(-0.05, Math.min(0.05, accel * 0.00012)) - m.pitch) * k;
  m.body.rotation.set(m.roll, 0, m.pitch);
  m.spin -= vf * dt / 6;
  for (const w of m.wheels) w.rotation.z = m.spin;
  let steer = car.input.steer;
  if (!steer) steer = (car.input.right ? 1 : 0) - (car.input.left ? 1 : 0);
  for (const p of m.steerPivots) p.rotation.y += (-steer * 0.45 - p.rotation.y) * k;
}

// ---- ブレーキ痕（リングバッファ）----
const SKID_MAX = 4000;
const skidGeo = new THREE.BufferGeometry();
const skidPos = new Float32Array(SKID_MAX * 18);
skidGeo.setAttribute('position', new THREE.BufferAttribute(skidPos, 3));
skidGeo.setDrawRange(0, 0);
const skidMesh = new THREE.Mesh(skidGeo, new THREE.MeshBasicMaterial({
  color: 0x111111, transparent: true, opacity: 0.4, depthWrite: false, side: THREE.DoubleSide,
}));
skidMesh.frustumCulled = false;
scene.add(skidMesh);
let skidHead = 0, skidCount = 0;
function pushSkidQuad(a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1];
  const len = Math.hypot(dx, dy);
  if (len < 0.01 || len > 40) return;
  const nx = (-dy / len) * 2, ny = (dx / len) * 2;
  const y = 1.0;
  const v = [
    a[0] + nx, y, a[1] + ny, b[0] + nx, y, b[1] + ny, a[0] - nx, y, a[1] - ny,
    a[0] - nx, y, a[1] - ny, b[0] + nx, y, b[1] + ny, b[0] - nx, y, b[1] - ny,
  ];
  skidPos.set(v, skidHead * 18);
  skidHead = (skidHead + 1) % SKID_MAX;
  skidCount = Math.min(SKID_MAX, skidCount + 1);
  skidGeo.setDrawRange(0, skidCount * 6);
  skidGeo.attributes.position.needsUpdate = true;
}
function clearSkids() { skidHead = 0; skidCount = 0; skidGeo.setDrawRange(0, 0); }

// ---- カメラ ----
const CAM_MODES = ['chase', 'far', 'hood', 'top'];
game.camMode = 0;
game.camAngle = 0;
game.titleT = 0;
const camPos = new THREE.Vector3();
const camLook = new THREE.Vector3();
addEventListener('keydown', (e) => {
  if (e.code === 'KeyC') game.camMode = (game.camMode + 1) % CAM_MODES.length;
});
canvas.addEventListener('dblclick', () => { game.camMode = (game.camMode + 1) % CAM_MODES.length; });

function updateCamera(dt) {
  const p = game.player;
  const spd = p.speed;
  if (game.state === 'title') {
    game.titleT += dt * 0.15;
    const r = 230;
    camPos.set(p.x + Math.cos(game.titleT) * r, 150, p.y + Math.sin(game.titleT) * r);
    camera.position.copy(camPos);
    camera.lookAt(p.x, 10, p.y);
    camera.fov = 60; camera.updateProjectionMatrix();
    return;
  }
  game.camAngle += angleDiff(p.angle, game.camAngle) * (1 - Math.exp(-4 * dt));
  const ca = game.camAngle, fx = Math.cos(ca), fy = Math.sin(ca);
  const mode = CAM_MODES[game.camMode];
  let dist, height, ahead, lookH, snap = 1 - Math.exp(-10 * dt);
  if (mode === 'chase') { dist = 95 + spd * 0.05; height = 42; ahead = 60; lookH = 12; }
  else if (mode === 'far') { dist = 190 + spd * 0.08; height = 95; ahead = 80; lookH = 0; }
  else if (mode === 'hood') { dist = -2; height = 19; ahead = 120; lookH = 14; snap = 1; }
  else { // top
    camPos.set(p.x + p.vx * 0.3, 700, p.y + p.vy * 0.3 + 1);
    camera.position.lerp(camPos, snap);
    camera.lookAt(camera.position.x, 0, camera.position.z - 1);
    camera.fov = 50; camera.updateProjectionMatrix();
    return;
  }
  const ex = mode === 'hood' ? Math.cos(p.angle) : fx, ey = mode === 'hood' ? Math.sin(p.angle) : fy;
  camPos.set(p.x - ex * dist, height, p.y - ey * dist);
  camLook.set(p.x + ex * ahead, lookH, p.y + ey * ahead);
  camera.position.lerp(camPos, snap);
  camera.lookAt(camLook);
  const fov = 62 + Math.min(1, spd / PHYS.maxSpeed) * 14;
  camera.fov += (fov - camera.fov) * (1 - Math.exp(-3 * dt));
  camera.updateProjectionMatrix();
  // 運転席視点では自車を隠す
  const pm = carMeshes.get(p.id);
  if (pm) pm.root.visible = mode !== 'hood';
}

// ---- HUD（2D キャンバス）----
const trackPath = new Path2D();
track.pts.forEach(([x, y], i) => (i ? trackPath.lineTo(x, y) : trackPath.moveTo(x, y)));
trackPath.closePath();

function drawMinimap() {
  const { minX, minY, maxX, maxY } = track.bounds;
  const mw = Math.min(200, W * 0.32);
  const sc = mw / (maxX - minX);
  const mh = (maxY - minY) * sc;
  const ox = W - mw - 16, oy = 16;
  ctx.fillStyle = 'rgba(0,0,0,.4)';
  ctx.fillRect(ox - 8, oy - 8, mw + 16, mh + 16);
  ctx.save();
  ctx.translate(ox - minX * sc, oy - minY * sc);
  ctx.scale(sc, sc);
  ctx.lineWidth = 6 / sc;
  ctx.strokeStyle = '#ccc';
  ctx.lineJoin = 'round';
  ctx.stroke(trackPath);
  for (const c of game.cars) {
    ctx.fillStyle = c.color;
    ctx.beginPath();
    ctx.arc(c.x, c.y, (c.isPlayer ? 6 : 4.5) / sc, 0, Math.PI * 2);
    ctx.fill();
    if (c.isPlayer) { ctx.lineWidth = 2 / sc; ctx.strokeStyle = '#fff'; ctx.stroke(); }
  }
  ctx.restore();
}

function drawHUD() {
  const p = game.player;
  if (game.state === 'title') return;
  const rank = [...game.cars].sort(rankCompare).indexOf(p) + 1;
  ctx.fillStyle = 'rgba(0,0,0,.45)';
  ctx.fillRect(12, 12, 220, 120);
  ctx.fillStyle = '#fff';
  ctx.textBaseline = 'top';
  ctx.textAlign = 'left';
  ctx.font = 'bold 34px system-ui, sans-serif';
  ctx.fillText(`${rank}/${game.cars.length}`, 24, 20);
  ctx.font = 'bold 18px system-ui, sans-serif';
  ctx.fillText(`LAP ${Math.max(1, Math.min(TOTAL_LAPS, p.lap))}/${TOTAL_LAPS}`, 130, 30);
  ctx.font = '16px ui-monospace, monospace';
  ctx.fillText(`TIME ${fmt(game.time)}`, 24, 66);
  const cur = p.lapStart != null && !p.finished ? game.time - p.lapStart : null;
  ctx.fillText(`LAP  ${fmt(cur)}`, 24, 86);
  ctx.fillText(`BEST ${fmt(bestLap)}`, 24, 106);

  const kmh = Math.round(p.speed * 0.42);
  ctx.textAlign = 'right';
  ctx.textBaseline = 'bottom';
  ctx.font = 'bold italic 48px system-ui, sans-serif';
  const isTouch = matchMedia('(pointer: coarse)').matches;
  const by = isTouch ? H - 110 : H - 20;
  ctx.fillText(kmh, W - 70, by);
  ctx.font = 'bold 16px system-ui, sans-serif';
  ctx.fillText('km/h', W - 20, by - 8);
  ctx.textAlign = 'left';
  ctx.font = '13px system-ui, sans-serif';
  ctx.fillStyle = 'rgba(255,255,255,.7)';
  if (!isTouch) ctx.fillText('C：カメラ切り替え', 16, H - 16);

  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  if (p.offroad && game.state === 'race') {
    ctx.font = 'bold 20px system-ui, sans-serif';
    ctx.fillStyle = '#ffd23f';
    ctx.fillText('コースアウト！', W / 2, H * 0.25);
  }
  // 最終ラップの表示
  if (p.lap === TOTAL_LAPS && p.lapStart != null && game.time - p.lapStart < 2.5 && !p.finished) {
    ctx.font = 'bold italic 56px system-ui, sans-serif';
    ctx.fillStyle = '#ffd23f';
    ctx.strokeStyle = 'rgba(0,0,0,.6)'; ctx.lineWidth = 6;
    ctx.strokeText('FINAL LAP', W / 2, H * 0.3);
    ctx.fillText('FINAL LAP', W / 2, H * 0.3);
  }
  if (game.state === 'countdown' || game.goFlash > 0) {
    ctx.font = 'bold italic 120px system-ui, sans-serif';
    const txt = game.state === 'countdown' ? String(Math.ceil(game.countdown)) : 'GO!';
    ctx.fillStyle = game.state === 'countdown' ? '#fff' : `rgba(255,210,63,${game.goFlash})`;
    ctx.strokeStyle = 'rgba(0,0,0,.6)';
    ctx.lineWidth = 8;
    ctx.strokeText(txt, W / 2, H / 2);
    ctx.fillText(txt, W / 2, H / 2);
  }
  if (p.finished && game.state === 'race') {
    ctx.font = 'bold italic 80px system-ui, sans-serif';
    ctx.fillStyle = '#ffd23f';
    ctx.fillText('FINISH!', W / 2, H / 2);
  }
}

function render(dt) {
  if (!game.player) return;
  syncCarMeshes();
  for (const c of game.cars) updateCarMesh(c, dt);
  updateCamera(dt);
  const p = game.player;
  sun.position.set(p.x + 250, 600, p.y + 150);
  sun.target.position.set(p.x, 0, p.y);
  renderer.render(scene, camera);

  ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
  ctx.clearRect(0, 0, W, H);
  if (game.state !== 'title') drawMinimap();
  drawHUD();
}

// ===== メインループ（固定ステップ）=====
let last = performance.now();
let acc = 0;
const STEP = 1 / 120;
function loop(now) {
  let frame = (now - last) / 1000;
  last = now;
  if (frame > 0.1) frame = 0.1;
  if (game.player) {
    acc += frame;
    while (acc >= STEP) { update(STEP); acc -= STEP; }
  }
  render(frame);
  requestAnimationFrame(loop);
}

// タイトル画面の背景用にグリッドを並べておく
(function preview() {
  startRace(false);
  game.state = 'title';
  document.getElementById('overlay').classList.remove('hidden');
})();
requestAnimationFrame(loop);
