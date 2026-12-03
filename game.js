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

// ===== ブレーキ痕 =====
const skids = [];
function addSkid(car) {
  const back = 12;
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  const cx = car.x - fx * back, cy = car.y - fy * back;
  const w = 9;
  const L = [cx - fy * w, cy + fx * w], R = [cx + fy * w, cy - fx * w];
  if (car.lastSkid) {
    skids.push([car.lastSkid[0], L, car.lastSkid[1], R]);
    if (skids.length > 1500) skids.shift();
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

function startRace() {
  if (!sound.ctx) sound.init();
  if (sound.ctx && sound.ctx.state === 'suspended') sound.ctx.resume();
  skids.length = 0;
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
  game.camX = game.player.x; game.camY = game.player.y;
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

document.getElementById('start').addEventListener('click', startRace);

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

  if (game.state === 'race' && p.finished) {
    game.resultDelay = (game.resultDelay ?? 1.5) - dt;
    if (game.resultDelay <= 0) { game.resultDelay = null; finishRace(); }
  }
  if (game.goFlash) game.goFlash = Math.max(0, game.goFlash - dt);
  if (game.state === 'race') sound.engine(p.speed, p.input.up);

  // カメラ（少し進行方向を先読み、速度でズーム）
  const lookX = p.x + p.vx * 0.35, lookY = p.y + p.vy * 0.35;
  const k = 1 - Math.exp(-5 * dt);
  game.camX += (lookX - game.camX) * k;
  game.camY += (lookY - game.camY) * k;
  const targetZoom = 1.15 - Math.min(0.35, p.speed / PHYS.maxSpeed * 0.35);
  game.zoom += (targetZoom - game.zoom) * (1 - Math.exp(-2 * dt));
}

// ===== 描画 =====
const canvas = document.getElementById('c');
const ctx = canvas.getContext('2d');
let W = 0, H = 0, DPR = 1;
function resize() {
  DPR = Math.min(2, window.devicePixelRatio || 1);
  W = innerWidth; H = innerHeight;
  canvas.width = W * DPR; canvas.height = H * DPR;
}
addEventListener('resize', resize);
resize();

const trackPath = new Path2D();
track.pts.forEach(([x, y], i) => (i ? trackPath.lineTo(x, y) : trackPath.moveTo(x, y)));
trackPath.closePath();

function drawWorld() {
  // 芝生
  ctx.fillStyle = '#3e7d3a';
  ctx.fillRect(game.camX - 3000, game.camY - 3000, 6000, 6000);
  ctx.fillStyle = '#438a3f';
  const s = 200;
  const x0 = Math.floor((game.camX - W / game.zoom) / s) * s, y0 = Math.floor((game.camY - H / game.zoom) / s) * s;
  for (let x = x0; x < game.camX + W / game.zoom; x += s)
    for (let y = y0; y < game.camY + H / game.zoom; y += s)
      if (((x + y) / s) % 2 === 0) ctx.fillRect(x, y, s, s);

  ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  // 縁石（赤白）
  ctx.lineWidth = ROAD_HALF * 2 + 18;
  ctx.strokeStyle = '#fff';
  ctx.setLineDash([]);
  ctx.stroke(trackPath);
  ctx.strokeStyle = '#d62828';
  ctx.setLineDash([24, 24]);
  ctx.stroke(trackPath);
  // 路面
  ctx.setLineDash([]);
  ctx.lineWidth = ROAD_HALF * 2;
  ctx.strokeStyle = '#555a60';
  ctx.stroke(trackPath);
  // センターライン
  ctx.lineWidth = 4;
  ctx.strokeStyle = 'rgba(255,255,255,.55)';
  ctx.setLineDash([30, 30]);
  ctx.stroke(trackPath);
  ctx.setLineDash([]);

  // スタートライン（チェッカー）
  const p = track.pts[0], a = track.tangents[0];
  ctx.save();
  ctx.translate(p[0], p[1]);
  ctx.rotate(a);
  const sq = 10;
  for (let i = -ROAD_HALF / sq; i < ROAD_HALF / sq; i++)
    for (let j = 0; j < 2; j++) {
      ctx.fillStyle = (i + j) % 2 === 0 ? '#fff' : '#111';
      ctx.fillRect(j * sq - sq, i * sq, sq, sq);
    }
  ctx.restore();

  // ブレーキ痕
  ctx.strokeStyle = 'rgba(20,20,20,.35)';
  ctx.lineWidth = 4;
  ctx.beginPath();
  for (const [l0, l1, r0, r1] of skids) {
    ctx.moveTo(l0[0], l0[1]); ctx.lineTo(l1[0], l1[1]);
    ctx.moveTo(r0[0], r0[1]); ctx.lineTo(r1[0], r1[1]);
  }
  ctx.stroke();
}

function drawCar(car) {
  ctx.save();
  ctx.translate(car.x, car.y);
  ctx.rotate(car.angle);
  // 影
  ctx.fillStyle = 'rgba(0,0,0,.3)';
  roundRect(-20, -9, 44, 24, 6); ctx.fill();
  // タイヤ
  ctx.fillStyle = '#111';
  for (const [tx, ty] of [[-14, -13], [-14, 9], [10, -13], [10, 9]]) ctx.fillRect(tx, ty, 10, 4);
  // ボディ
  ctx.fillStyle = car.color;
  roundRect(-22, -11, 44, 22, 6); ctx.fill();
  // フロントガラス・リアガラス
  ctx.fillStyle = 'rgba(20,30,50,.85)';
  roundRect(2, -8, 9, 16, 3); ctx.fill();
  roundRect(-16, -7, 6, 14, 2); ctx.fill();
  // ストライプ
  ctx.fillStyle = 'rgba(255,255,255,.7)';
  ctx.fillRect(12, -2, 10, 4);
  ctx.fillRect(-10, -2, 12, 4);
  ctx.restore();

  if (car.isPlayer) {
    ctx.fillStyle = '#ffd23f';
    ctx.beginPath();
    ctx.moveTo(car.x, car.y - 30); ctx.lineTo(car.x - 7, car.y - 42); ctx.lineTo(car.x + 7, car.y - 42);
    ctx.fill();
  }
}

function roundRect(x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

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
  ctx.strokeStyle = '#aaa';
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

  // スピードメーター
  const kmh = Math.round(p.speed * 0.42);
  ctx.textAlign = 'right';
  ctx.textBaseline = 'bottom';
  ctx.font = 'bold italic 48px system-ui, sans-serif';
  const isTouch = matchMedia('(pointer: coarse)').matches;
  const by = isTouch ? H - 110 : H - 20;
  ctx.fillText(kmh, W - 70, by);
  ctx.font = 'bold 16px system-ui, sans-serif';
  ctx.fillText('km/h', W - 20, by - 8);
  if (p.offroad && game.state === 'race') {
    ctx.textAlign = 'center';
    ctx.fillStyle = '#ffd23f';
    ctx.fillText('コースアウト！', W / 2, H * 0.3);
  }

  // カウントダウン
  if (game.state === 'countdown' || game.goFlash > 0) {
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.font = 'bold italic 120px system-ui, sans-serif';
    const txt = game.state === 'countdown' ? String(Math.ceil(game.countdown)) : 'GO!';
    ctx.fillStyle = game.state === 'countdown' ? '#fff' : `rgba(255,210,63,${game.goFlash})`;
    ctx.strokeStyle = 'rgba(0,0,0,.6)';
    ctx.lineWidth = 8;
    ctx.strokeText(txt, W / 2, H / 2);
    ctx.fillText(txt, W / 2, H / 2);
  }
  if (p.finished && game.state === 'race') {
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.font = 'bold italic 80px system-ui, sans-serif';
    ctx.fillStyle = '#ffd23f';
    ctx.fillText('FINISH!', W / 2, H / 2);
  }
}

function render() {
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
  ctx.fillStyle = '#3e7d3a';
  ctx.fillRect(0, 0, W, H);
  if (!game.player) return;
  ctx.save();
  ctx.translate(W / 2, H / 2);
  ctx.scale(game.zoom, game.zoom);
  ctx.translate(-game.camX, -game.camY);
  drawWorld();
  for (const c of game.cars) if (!c.isPlayer) drawCar(c);
  drawCar(game.player);
  ctx.restore();
  drawMinimap();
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
  render();
  requestAnimationFrame(loop);
}

// タイトル画面の背景用にグリッドを並べておく
(function preview() {
  startRace();
  game.state = 'title';
  document.getElementById('overlay').classList.remove('hidden');
})();
requestAnimationFrame(loop);
