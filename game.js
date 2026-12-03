'use strict';

// =====================================================================
//  単位：1 = 10cm（0.1m）。速度は 単位/秒（1 単位/秒 = 0.36 km/h）
// =====================================================================
const U = 10;                  // 1m あたりの単位数
const G = 9.81 * U;            // 重力加速度
const TOTAL_LAPS = 3;
const ROAD_HALF = 7.5 * U;     // 道幅 15m
const KERB_W = 1.2 * U;        // 縁石の幅
const RAIL_OFF = ROAD_HALF + 17 * U; // ガードレールまでの距離（コース中心から）
const GRAVEL_W = 11 * U;       // グラベル（砂利）ゾーンの幅
const SAMPLE_SPACING = 1 * U;  // 中心線のサンプル間隔 1m
const TRACK_SCALE = 3.4;

// 車の寸法（一般的なスポーツカー相当）
const CAR = { length: 4.5 * U, width: 1.85 * U, height: 1.3 * U, wheelbase: 2.6 * U, track: 1.6 * U, wheelR: 0.33 * U };
const CAR_CIRCLE_R = 0.95 * U;               // 当たり判定の円（前後に 2 つ）
const CAR_CIRCLE_OFF = 1.25 * U;

// コースの制御点（閉じたループ。Catmull-Rom スプラインで滑らかにつなぐ）
const CONTROL_POINTS = [
  [400, 1150], [400, 700], [600, 400], [1000, 350], [1250, 600], [1200, 900],
  [1500, 1050], [1900, 800], [2000, 450], [2400, 350], [2750, 550], [2800, 1000],
  [2550, 1300], [2700, 1650], [2400, 1900], [1500, 1850], [1100, 1600], [800, 1900],
  [500, 1900], [400, 1650],
].map(([x, y]) => [x * TRACK_SCALE, y * TRACK_SCALE]);

// ===== コース生成 =====
function catmull(p0, p1, p2, p3, t) {
  const t2 = t * t, t3 = t2 * t;
  const f = (a, b, c, d) => 0.5 * ((2 * b) + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2 + (-a + 3 * b - 3 * c + d) * t3);
  return [f(p0[0], p1[0], p2[0], p3[0]), f(p0[1], p1[1], p2[1], p3[1])];
}

function angleDiff(a, b) {
  let d = a - b;
  while (d > Math.PI) d -= Math.PI * 2;
  while (d < -Math.PI) d += Math.PI * 2;
  return d;
}

function buildTrack(cp) {
  const dense = [];
  const n = cp.length;
  for (let i = 0; i < n; i++) {
    const p0 = cp[(i - 1 + n) % n], p1 = cp[i], p2 = cp[(i + 1) % n], p3 = cp[(i + 2) % n];
    for (let s = 0; s < 200; s++) dense.push(catmull(p0, p1, p2, p3, s / 200));
  }
  // 弧長で等間隔に再サンプリング
  const pts = [dense[0]];
  let acc = 0;
  for (let i = 1; i <= dense.length; i++) {
    const a = dense[i - 1], b = dense[i % dense.length];
    const seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
    let start = 0;
    while (acc + (seg - start) >= SAMPLE_SPACING) {
      start += SAMPLE_SPACING - acc;
      const t = start / seg;
      pts.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
      acc = 0;
    }
    acc += seg - start;
  }
  if (Math.hypot(pts[pts.length - 1][0] - pts[0][0], pts[pts.length - 1][1] - pts[0][1]) < SAMPLE_SPACING * 0.5) pts.pop();

  const N = pts.length;
  const at = (i) => pts[((i % N) + N) % N];
  const tangents = pts.map((p, i) => {
    const a = at(i - 1), b = at(i + 1);
    return Math.atan2(b[1] - a[1], b[0] - a[0]);
  });
  // 曲率（正 = 右カーブ）。少しならす
  const k = 4;
  const rawK = pts.map((p, i) => angleDiff(tangents[(i + k) % N], tangents[(i - k + N) % N]) / (2 * k * SAMPLE_SPACING));
  const curv = rawK.map((_, i) => {
    let s = 0;
    for (let j = -6; j <= 6; j++) s += rawK[(i + j + N) % N];
    return s / 13;
  });

  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const [x, y] of pts) { minX = Math.min(minX, x); minY = Math.min(minY, y); maxX = Math.max(maxX, x); maxY = Math.max(maxY, y); }
  const track = { pts, tangents, curv, N, length: N * SAMPLE_SPACING, bounds: { minX, minY, maxX, maxY } };

  // 中心線までの最短距離（自分の近くの区間 self と、それ以外 other に分けて返す）
  const grid = new Map();
  const CELL = 40 * U;
  pts.forEach(([x, y], i) => {
    const key = Math.floor(x / CELL) + ',' + Math.floor(y / CELL);
    if (!grid.has(key)) grid.set(key, []);
    grid.get(key).push(i);
  });
  track.clearance = (x, y, selfIdx, window) => {
    const cx = Math.floor(x / CELL), cy = Math.floor(y / CELL);
    let other = Infinity, self = Infinity;
    for (let gx = cx - 1; gx <= cx + 1; gx++) for (let gy = cy - 1; gy <= cy + 1; gy++) {
      const list = grid.get(gx + ',' + gy);
      if (!list) continue;
      for (const j of list) {
        const d = Math.hypot(pts[j][0] - x, pts[j][1] - y);
        let isSelf = false;
        if (selfIdx != null) {
          const di = Math.abs(j - selfIdx);
          isSelf = Math.min(di, N - di) <= window;
        }
        if (isSelf) self = Math.min(self, d); else other = Math.min(other, d);
      }
    }
    return { other, self };
  };

  // 縁石：きついカーブ（半径 120m 未満）の前後
  const kerb = new Array(N).fill(false);
  for (let i = 0; i < N; i++) if (Math.abs(curv[i]) > 1 / (120 * U)) for (let j = -12; j <= 12; j++) kerb[(i + j + N) % N] = true;
  // グラベル：半径 90m 未満のカーブの外側（-1:左, 1:右, 0:なし）
  const gravel = new Array(N).fill(0);
  for (let i = 0; i < N; i++) if (Math.abs(curv[i]) > 1 / (90 * U)) {
    const side = curv[i] > 0 ? -1 : 1;
    for (let j = -20; j <= 35; j++) gravel[(i + j + N) % N] = side;
  }
  // ガードレール：他の区間と干渉しない場所だけ
  const rail = { [-1]: new Array(N).fill(false), [1]: new Array(N).fill(false) };
  for (let i = 0; i < N; i++) {
    const a = tangents[i], rx = -Math.sin(a), ry = Math.cos(a);
    for (const s of [-1, 1]) {
      const x = pts[i][0] + rx * RAIL_OFF * s, y = pts[i][1] + ry * RAIL_OFF * s;
      const c = track.clearance(x, y, i, 120);
      rail[s][i] = c.other > RAIL_OFF + 4 * U && c.self > RAIL_OFF - 2 * U;
    }
  }
  // 30m 未満の短い区間（途切れ・切れ端）をならす
  for (const s of [-1, 1]) {
    const r = rail[s];
    for (const val of [false, true]) {
      let i = 0;
      while (i < N && r[i] === val) i++;
      if (i >= N) continue;
      const startAt = i;
      for (let c = 0; c < N;) {
        const j0 = (startAt + c) % N;
        if (r[j0] !== val) { c++; continue; }
        let run = 0;
        while (run < N && r[(j0 + run) % N] === val) run++;
        if (run < 30) for (let q = 0; q < run; q++) r[(j0 + q) % N] = !val;
        c += run;
      }
    }
  }
  // グラベルは他の区間と重ならないところだけ
  for (let i = 0; i < N; i++) if (gravel[i]) {
    const s = gravel[i], a = tangents[i];
    const off = ROAD_HALF + KERB_W + GRAVEL_W;
    const c = track.clearance(pts[i][0] - Math.sin(a) * off * s, pts[i][1] + Math.cos(a) * off * s, i, 120);
    if (c.other < off + 2 * U || c.self < off - 2 * U) gravel[i] = 0;
  }
  Object.assign(track, { kerb, gravel, rail });

  // AI 用の速度プロファイル（v = √(μgR) と、ブレーキ距離から逆算）
  track.speedProfile = (mu, brake, vmax) => {
    const v = curv.map((c) => Math.min(vmax, Math.sqrt(mu * G / Math.max(Math.abs(c), 1e-6))));
    for (let pass = 0; pass < 2; pass++)
      for (let i = N - 1; i >= 0; i--) {
        const nv = v[(i + 1) % N];
        v[i] = Math.min(v[i], Math.sqrt(nv * nv + 2 * brake * SAMPLE_SPACING));
      }
    return v;
  };
  return track;
}

const track = buildTrack(CONTROL_POINTS);

function nearestIndex(x, y, hint) {
  const { pts, N } = track;
  let best = -1, bestD = Infinity;
  const scan = (i) => {
    const j = (i + N) % N, p = pts[j];
    const d = (p[0] - x) ** 2 + (p[1] - y) ** 2;
    if (d < bestD) { bestD = d; best = j; }
  };
  if (hint == null) for (let i = 0; i < N; i++) scan(i);
  else for (let i = hint - 25; i <= hint + 25; i++) scan(i);
  if (hint != null && bestD > (RAIL_OFF * 1.5) ** 2) return nearestIndex(x, y, null);
  return { idx: best, dist: Math.sqrt(bestD) };
}

// ===== 車 =====
const COLORS = ['#d7263d', '#1e5bd8', '#1f9e57', '#f29e1d', '#7a3fb0', '#e9edf0'];
const NAMES = ['あなた', 'ブルー', 'グリーン', 'オレンジ', 'パープル', 'ホワイト'];

// 物理パラメータ（実車のスポーツカー程度：約 300 馬力 / 1300kg）
const PHYS = {
  powerPerMass: 175 * U * U,   // 出力/質量 [W/kg] を単位系に換算
  tractionAccel: 7.5 * U,      // 駆動輪で出せる最大加速度
  dragK: 4.4e-5,               // 空気抵抗（v² に比例）
  rolling: 0.15 * U,
  brake: 11 * U,               // 最大減速度 約 1.1G
  reverseAccel: 3 * U, maxReverse: 10 * U,
  mu: 1.35,                    // タイヤのグリップ（スポーツタイヤ相当）
  driftMu: 0.45,
  steerMax: 0.55,              // 最大舵角（rad）
};
const SURFACES = {
  asphalt: { mu: 1, drag: 0, rough: 0 },
  kerb: { mu: 0.95, drag: 0, rough: 0.6 },
  grass: { mu: 0.55, drag: 2.5 * U, dragV: 0.6, rough: 0.4 },
  gravel: { mu: 0.45, drag: 6 * U, dragV: 1.6, rough: 1 },
};
const GEAR_TOP_KMH = [62, 100, 138, 176, 214, 260];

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
    this.lat = lateral;
    this.lap = 0;
    this.lapStart = null;
    this.lapTimes = [];
    this.finished = false;
    this.finishTime = 0;
    this.surface = 'asphalt';
    this.offroad = false;
    this.steer = 0;          // 実際の舵（入力をなめらかにしたもの）
    this.slip = 0;
    this.yaw = 0;
    this.gear = 1; this.rpm = 900;
    this.skill = 0.9 + Math.random() * 0.06;
    this.homeLane = 0;       // AI がふだん走るライン（中心線からの横位置）
    this.laneOffset = lateral;
    this.laneTarget = lateral;
    this.laneHold = 0;
    this.input = { up: false, down: false, left: false, right: false, drift: false, steer: 0 };
  }
  get speed() { return Math.hypot(this.vx, this.vy); }
  get progress() { return this.lap * track.N + this.idx; }
  circles() {
    const fx = Math.cos(this.angle) * CAR_CIRCLE_OFF, fy = Math.sin(this.angle) * CAR_CIRCLE_OFF;
    return [[this.x + fx, this.y + fy], [this.x - fx, this.y - fy]];
  }
}

function steerLimit(v) { return PHYS.steerMax / (1 + Math.abs(v) / (25 * U)); }

function updateCar(car, dt, raceTime, frozen) {
  const inp = car.input;
  const surf = SURFACES[car.surface];
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  let vf = car.vx * fx + car.vy * fy;
  let vr = car.vx * -fy + car.vy * fx;
  const v = Math.abs(vf);

  if (car.finished && car.isPlayer) { inp.up = false; inp.down = vf > 20; inp.drift = false; }
  const mu = PHYS.mu * surf.mu * (car.isPlayer ? 1 : (car.muMul || 1));

  // 縦方向：エンジン（出力制限＋トラクション制限）・ブレーキ・抵抗
  let a = 0;
  if (frozen) {
    vf = 0;
  } else if (inp.up) {
    if (vf >= -5) a += Math.min(PHYS.tractionAccel * surf.mu, PHYS.powerPerMass * (car.isPlayer ? 1 : car.powerMul || 1) / Math.max(v, 1));
    else a += PHYS.brake;
  } else if (inp.down) {
    if (vf > 5) a -= PHYS.brake * Math.min(1, surf.mu * 1.05);
    else if (vf > -PHYS.maxReverse) a -= PHYS.reverseAccel;
  }
  const resist = PHYS.dragK * vf * vf + PHYS.rolling + (surf.drag || 0) + (surf.dragV || 0) * v;
  if (!frozen) {
    let nvf = vf + a * dt;
    if (vf > 0) nvf -= resist * dt; else if (vf < 0) nvf += resist * dt;
    // 抵抗だけで符号が反転しないように
    if (!inp.up && !inp.down && Math.sign(nvf) !== Math.sign(vf)) nvf = 0;
    if (inp.down && vf > 0 && nvf < 0) nvf = 0;
    vf = nvf;
    if (!inp.up && !inp.down && Math.abs(vf) < 3) vf = 0;
  }

  // ハンドル（入力をなめらかに。速度が上がるほど舵角は小さく）
  let target = inp.steer;
  if (!target) target = (inp.right ? 1 : 0) - (inp.left ? 1 : 0);
  const rate = car.isPlayer ? (target === 0 ? 5 : 3.2) : 6;
  car.steer += Math.max(-rate * dt, Math.min(rate * dt, target - car.steer));
  const delta = car.steer * steerLimit(vf);

  // ヨー（自転車モデル）。グリップの限界を超えて曲がれない＝アンダーステア
  let yaw = vf * Math.tan(delta) / CAR.wheelbase;
  const drifting = inp.drift && v > 12 * U;
  const yawLimit = mu * G / Math.max(v, 1);
  if (drifting) yaw = Math.max(-yawLimit * 2.4, Math.min(yawLimit * 2.4, yaw * 1.6));
  else yaw = Math.max(-yawLimit * 1.04, Math.min(yawLimit * 1.04, yaw));
  car.angle += yaw * dt;
  car.yaw = yaw;

  // 速度ベクトルはそのまま、新しい車体の向きに分解し直す → 横滑り成分が生まれる
  const wx = fx * vf - fy * vr, wy = fy * vf + fx * vr;
  const nfx = Math.cos(car.angle), nfy = Math.sin(car.angle);
  vf = wx * nfx + wy * nfy;
  vr = -wx * nfy + wy * nfx;
  // タイヤが出せる横方向の力（μg）の分だけ横滑りを打ち消す
  const latMu = drifting ? PHYS.driftMu * surf.mu : mu;
  const latFix = latMu * G * dt;
  vr = Math.abs(vr) <= latFix ? 0 : vr - Math.sign(vr) * latFix;
  if (drifting) vf -= Math.sign(vf) * 1.2 * U * dt;
  car.slip = vr;

  car.vx = nfx * vf - nfy * vr;
  car.vy = nfy * vf + nfx * vr;
  car.x += car.vx * dt;
  car.y += car.vy * dt;

  // ブレーキ痕（横滑り・急ブレーキ）
  if ((Math.abs(vr) > 2.5 * U || (inp.down && vf > 8 * U && drifting)) && (car.surface === 'asphalt' || car.surface === 'kerb')) addSkid(car);
  else car.lastSkid = null;

  // コース上の位置
  const prevIdx = car.idx;
  const near = nearestIndex(car.x, car.y, car.idx);
  car.idx = near.idx;
  const p = track.pts[car.idx], ta = track.tangents[car.idx];
  car.lat = (car.x - p[0]) * -Math.sin(ta) + (car.y - p[1]) * Math.cos(ta);
  const al = Math.abs(car.lat), side = Math.sign(car.lat) || 1;
  if (al <= ROAD_HALF) car.surface = 'asphalt';
  else if (al <= ROAD_HALF + KERB_W && track.kerb[car.idx]) car.surface = 'kerb';
  else if (track.gravel[car.idx] === side && al <= ROAD_HALF + KERB_W + GRAVEL_W) car.surface = 'gravel';
  else car.surface = 'grass';
  car.offroad = car.surface === 'grass' || car.surface === 'gravel';

  // ガードレール
  const limit = RAIL_OFF - CAR.width * 0.6;
  if (track.rail[side][car.idx] && al > limit) {
    const rx = -Math.sin(ta) * side, ry = Math.cos(ta) * side;
    car.x -= rx * (al - limit); car.y -= ry * (al - limit);
    const vn = car.vx * rx + car.vy * ry;
    if (vn > 0) {
      car.vx -= rx * vn * 1.25; car.vy -= ry * vn * 1.25;
      const scrape = Math.exp(-1.5 * dt);
      car.vx *= scrape; car.vy *= scrape;
      if (car.isPlayer) sound.bump(Math.min(1, vn / (15 * U)));
    }
    car.lat = limit * side;
  }

  // 周回判定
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

  // ギアと回転数（表示・エンジン音用）
  const kmh = Math.abs(vf) * 0.36;
  let g = 1;
  while (g < GEAR_TOP_KMH.length && kmh > GEAR_TOP_KMH[g - 1] * 0.94) g++;
  car.gear = vf < -1 ? 0 : g;
  const lo = g > 1 ? GEAR_TOP_KMH[g - 2] * 0.94 : 0;
  const hi = GEAR_TOP_KMH[g - 1];
  let targetRpm = car.gear === 0 ? 1500 + kmh * 150 : 1000 + 7000 * (g > 1 ? 0.55 + 0.45 * (kmh - lo) / (hi - lo) : Math.min(1, kmh / hi));
  if (inp.up && (frozen || v < 2 * U)) targetRpm = Math.max(targetRpm, 6000); // 空ぶかし
  car.rpm += (Math.max(targetRpm, 900) - car.rpm) * Math.min(1, 10 * dt);
}

// ===== AI =====
let aiProfile = null;

// 前方 35m 以内で、同じラインにいる一番近い車を探す
function findBlocker(car) {
  const N = track.N;
  let block = null, gap = Infinity;
  for (const o of game.cars) {
    if (o === car) continue;
    const d = ((o.idx - car.idx + N) % N) * SAMPLE_SPACING;
    if (d > 35 * U || d >= gap) continue;
    if (Math.abs(o.lat - car.lat) > CAR.width + 0.8 * U) continue;
    block = o; gap = d;
  }
  return { block, gap };
}

function updateAI(car, dt, player) {
  const { pts, tangents, N } = track;
  const v = car.speed;

  // 前の車をよける：空いている側のラインに移る。すぐ後ろなら速度を合わせる
  const { block, gap } = findBlocker(car);
  let follow = Infinity;
  if (block) {
    const lim = ROAD_HALF - 1.4 * U;
    const sideA = block.lat - 3.4 * U, sideB = block.lat + 3.4 * U;
    let want = Math.abs(sideA - car.lat) <= Math.abs(sideB - car.lat) ? sideA : sideB;
    if (Math.abs(want) > lim) want = want === sideA ? sideB : sideA;
    car.laneTarget = Math.max(-lim, Math.min(lim, want));
    car.laneHold = 1.5;
    const closing = v - block.speed;
    if (closing > 0) follow = block.speed + Math.max(0, gap - 9 * U) * 0.8;
  } else if ((car.laneHold -= dt) <= 0) {
    car.laneTarget = car.homeLane;
  }
  const latStep = 3 * U * dt; // 横移動は 3m/s まで
  car.laneOffset += Math.max(-latStep, Math.min(latStep, car.laneTarget - car.laneOffset));

  // ピュアパシュート：前方の目標点に向けて舵を切る
  const ld = 9 * U + v * 0.45;
  const ti = (car.idx + Math.round(ld / SAMPLE_SPACING)) % N;
  const ta = tangents[ti];
  const tx = pts[ti][0] - Math.sin(ta) * car.laneOffset;
  const ty = pts[ti][1] + Math.cos(ta) * car.laneOffset;
  const dist = Math.hypot(tx - car.x, ty - car.y);
  const alpha = angleDiff(Math.atan2(ty - car.y, tx - car.x), car.angle);
  const delta = Math.atan(2 * CAR.wheelbase * Math.sin(alpha) / Math.max(dist, 1));
  car.input.steer = Math.max(-1, Math.min(1, delta / steerLimit(v)));

  // 速度：曲率から作った目標速度に合わせる。離されすぎ・離しすぎを少しだけ補正
  const behind = (player.progress - car.progress) / N;
  const band = 1 + Math.max(-0.05, Math.min(0.05, behind * 0.1));
  car.muMul = band;
  car.powerMul = car.skill * band;
  const look = Math.round(3 + v * 0.04);
  const target = Math.min(follow, aiProfile[(car.idx + look) % N] * car.skill * band);

  if (car.offroad && v < 3 * U && Math.abs(alpha) > 1.6) {
    car.input.up = false; car.input.down = true; car.input.steer = -car.input.steer;
  } else if (v > target * 1.02) {
    car.input.up = false; car.input.down = v > target * 1.06;
  } else {
    car.input.up = true; car.input.down = false;
  }
  car.input.drift = false;
  if (car.finished) { car.input.up = false; car.input.down = v > 20 * U; }
}

// ===== 車同士の衝突（前後 2 つの円で近似）=====
function collideCars(cars) {
  for (let i = 0; i < cars.length; i++) {
    for (let j = i + 1; j < cars.length; j++) {
      const a = cars[i], b = cars[j];
      if (Math.abs(a.x - b.x) > 6 * U || Math.abs(a.y - b.y) > 6 * U) continue;
      for (const ca of a.circles()) for (const cb of b.circles()) {
        const dx = cb[0] - ca[0], dy = cb[1] - ca[1];
        const d = Math.hypot(dx, dy);
        const min = CAR_CIRCLE_R * 2;
        if (d <= 0 || d >= min) continue;
        const nx = dx / d, ny = dy / d;
        const push = (min - d) / 2;
        a.x -= nx * push; a.y -= ny * push;
        b.x += nx * push; b.y += ny * push;
        const rel = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny;
        if (rel < 0) {
          const imp = -rel * 0.6 / 2;
          a.vx -= nx * imp; a.vy -= ny * imp;
          b.vx += nx * imp; b.vy += ny * imp;
          if (a.isPlayer || b.isPlayer) sound.bump(Math.min(1, -rel / (10 * U)));
        }
      }
    }
  }
}

// ===== 障害物（観客席・柱・木など）=====
// { type: 'circle', x, y, r } または { type: 'box', x, y, angle, hw, hh }
const obstacles = [];
function collideObstacles(car) {
  for (const [cx, cy] of car.circles()) {
    for (const o of obstacles) {
      let nx, ny, dist;
      if (o.type === 'circle') {
        const dx = cx - o.x, dy = cy - o.y;
        const lim = o.r + CAR_CIRCLE_R;
        if (Math.abs(dx) > lim || Math.abs(dy) > lim) continue;
        dist = Math.hypot(dx, dy);
        if (dist >= lim || dist === 0) continue;
        nx = dx / dist; ny = dy / dist;
        dist -= o.r;
      } else {
        const c = Math.cos(o.angle), s = Math.sin(o.angle);
        const dx = cx - o.x, dy = cy - o.y;
        const reach = o.hw + o.hh + CAR_CIRCLE_R;
        if (Math.abs(dx) > reach || Math.abs(dy) > reach) continue;
        const lx = dx * c + dy * s, ly = -dx * s + dy * c;
        const qx = Math.max(-o.hw, Math.min(o.hw, lx)), qy = Math.max(-o.hh, Math.min(o.hh, ly));
        let ex = lx - qx, ey = ly - qy;
        dist = Math.hypot(ex, ey);
        if (dist >= CAR_CIRCLE_R) continue;
        if (dist === 0) {
          const px = o.hw - Math.abs(lx), py = o.hh - Math.abs(ly);
          if (px < py) { ex = Math.sign(lx) || 1; ey = 0; dist = -px; } else { ex = 0; ey = Math.sign(ly) || 1; dist = -py; }
        } else { ex /= dist; ey /= dist; }
        nx = ex * c - ey * s; ny = ex * s + ey * c;
      }
      const push = CAR_CIRCLE_R - dist;
      car.x += nx * push; car.y += ny * push;
      const vn = car.vx * nx + car.vy * ny;
      if (vn < 0) {
        car.vx -= nx * vn * 1.3; car.vy -= ny * vn * 1.3;
        car.vx *= 0.8; car.vy *= 0.8;
        if (car.isPlayer) sound.bump(Math.min(1, -vn / (10 * U)));
      }
    }
  }
}

// ===== ブレーキ痕 =====
function addSkid(car) {
  const back = CAR.wheelbase / 2;
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  const cx = car.x - fx * back, cy = car.y - fy * back;
  const w = CAR.track / 2;
  const L = [cx - fy * w, cy + fx * w], R = [cx + fy * w, cy - fx * w];
  if (car.lastSkid) {
    pushSkidQuad(car.lastSkid[0], L);
    pushSkidQuad(car.lastSkid[1], R);
  }
  car.lastSkid = [L, R];
}

// ===== サウンド（WebAudio）=====
const sound = {
  ctx: null,
  init() {
    try {
      const ctx = this.ctx = new (window.AudioContext || window.webkitAudioContext)();
      this.master = ctx.createGain(); this.master.gain.value = 0;
      const lp = ctx.createBiquadFilter(); lp.type = 'lowpass'; lp.frequency.value = 1400; lp.Q.value = 2;
      this.lp = lp;
      this.o1 = ctx.createOscillator(); this.o1.type = 'sawtooth';
      this.o2 = ctx.createOscillator(); this.o2.type = 'square';
      const g2 = ctx.createGain(); g2.gain.value = 0.35;
      this.o1.connect(lp); this.o2.connect(g2).connect(lp);
      lp.connect(this.master).connect(ctx.destination);
      this.o1.start(); this.o2.start();
      // タイヤのスキール音（ノイズ）
      const buf = ctx.createBuffer(1, ctx.sampleRate, ctx.sampleRate);
      const d = buf.getChannelData(0);
      for (let i = 0; i < d.length; i++) d[i] = Math.random() * 2 - 1;
      const noise = ctx.createBufferSource(); noise.buffer = buf; noise.loop = true;
      const bp = ctx.createBiquadFilter(); bp.type = 'bandpass'; bp.frequency.value = 2200; bp.Q.value = 6;
      this.squeal = ctx.createGain(); this.squeal.gain.value = 0;
      noise.connect(bp).connect(this.squeal).connect(ctx.destination);
      noise.start();
    } catch (e) { this.ctx = null; }
  },
  engine(car) {
    if (!this.ctx) return;
    const t = this.ctx.currentTime;
    const f = car.rpm / 60 * 2; // 4 気筒：回転数の 2 倍が点火周波数
    this.o1.frequency.setTargetAtTime(f, t, 0.03);
    this.o2.frequency.setTargetAtTime(f * 0.5, t, 0.03);
    this.lp.frequency.setTargetAtTime(600 + car.rpm * 0.25 + (car.input.up ? 600 : 0), t, 0.05);
    this.master.gain.setTargetAtTime(car.input.up ? 0.07 : 0.04, t, 0.08);
    const sq = Math.min(1, Math.max(0, (Math.abs(car.slip) - 2 * U) / (8 * U)));
    this.squeal.gain.setTargetAtTime(car.surface === 'asphalt' || car.surface === 'kerb' ? sq * 0.05 : 0, t, 0.05);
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
  bump(v) { if (v > 0.15) this.beep(70, 0.08 * v + 0.05); },
  mute() {
    if (!this.ctx) return;
    this.master.gain.setTargetAtTime(0, this.ctx.currentTime, 0.1);
    this.squeal.gain.setTargetAtTime(0, this.ctx.currentTime, 0.05);
  },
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
};

const BEST_KEY = 'turbo-best-lap-v2';
function loadBest() { try { return parseFloat(localStorage.getItem(BEST_KEY)) || null; } catch (e) { return null; } }
function saveBest(t) { try { localStorage.setItem(BEST_KEY, String(t)); } catch (e) { /* 保存できない環境では無視 */ } }
let bestLap = loadBest();

const GRID = Array.from({ length: 6 }, (_, i) => ({ back: 6 + i * 8, lat: (i % 2 ? 1 : -1) * 3.2 * U }));

function startRace(byUser = true) {
  if (byUser && !sound.ctx) sound.init();
  if (sound.ctx && sound.ctx.state === 'suspended') sound.ctx.resume();
  clearSkids();
  aiProfile = aiProfile || track.speedProfile(PHYS.mu * 0.97, PHYS.brake * 0.8, 72 * U);
  const N = track.N;
  game.cars = [];
  // 実際のスターティンググリッドのように左右交互・8m 間隔で並べる（プレイヤーは最後尾）
  const order = [1, 2, 3, 4, 5, 0];
  order.forEach((id, i) => {
    const car = new Car(id, id === 0, N - GRID[i].back, GRID[i].lat);
    car.homeLane = (i % 3 - 1) * 1.5 * U;
    game.cars.push(car);
  });
  game.player = game.cars.find((c) => c.isPlayer);
  game.time = 0;
  game.countdown = 3.999;
  game.lastBeep = 4;
  game.finishedCount = 0;
  game.resultDelay = null;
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
    if (car.isPlayer) Object.assign(car.input, keys, { steer: 0 });
    else if (racing) updateAI(car, dt, p);
    else Object.assign(car.input, { up: false, down: false, steer: 0 });
    // スタート前は車を止めておく（アクセルで空ぶかしだけできる）
    updateCar(car, dt, game.time, !racing);
  }
  collideCars(game.cars);
  for (const car of game.cars) collideObstacles(car);

  if (game.state === 'race' && p.finished) {
    game.resultDelay = (game.resultDelay ?? 1.5) - dt;
    if (game.resultDelay <= 0) { game.resultDelay = null; finishRace(); }
  }
  if (game.goFlash) game.goFlash = Math.max(0, game.goFlash - dt);
  if (game.state === 'race' || game.state === 'countdown') sound.engine(p);
}

// =====================================================================
//  3D 描画（Three.js）。2D の (x, y) を 3D の (x, z) に対応させる
// =====================================================================
const canvas = document.getElementById('c');
const hud = document.getElementById('hud');
const ctx = hud.getContext('2d');
let W = 0, H = 0, DPR = 1;

// 色指定（#rrggbb）を sRGB として正しく扱う
THREE.ColorManagement.legacyMode = false;

const renderer = new THREE.WebGLRenderer({ canvas, antialias: false, logarithmicDepthBuffer: true });
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.outputEncoding = THREE.sRGBEncoding;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;

const scene = new THREE.Scene();
const HORIZON = new THREE.Color(0xc9dbe8);
scene.fog = new THREE.Fog(HORIZON, 400 * U, 2200 * U);
scene.background = HORIZON;

const camera = new THREE.PerspectiveCamera(60, 1, 0.5, 6000 * U);

// 空（グラデーションのドーム＋太陽）
const SUN_DIR = new THREE.Vector3(0.5, 0.6, 0.3).normalize();
const skyMat = new THREE.ShaderMaterial({
  side: THREE.BackSide, depthWrite: false, fog: false,
  uniforms: { top: { value: new THREE.Color(0x2f6fbf) }, horizon: { value: HORIZON.clone() }, sunDir: { value: SUN_DIR } },
  vertexShader: 'varying vec3 vDir; void main(){ vDir = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }',
  fragmentShader: `uniform vec3 top; uniform vec3 horizon; uniform vec3 sunDir; varying vec3 vDir;
    void main(){ vec3 d = normalize(vDir); float h = clamp(d.y, 0.0, 1.0);
      vec3 c = mix(horizon, top, pow(h, 0.5));
      float s = max(dot(d, sunDir), 0.0);
      c += vec3(1.0,0.92,0.75) * (pow(s, 600.0) * 3.0 + pow(s, 12.0) * 0.18);
      gl_FragColor = vec4(c, 1.0); }`,
});
const sky = new THREE.Mesh(new THREE.SphereGeometry(5000 * U, 32, 16), skyMat);
scene.add(sky);

// 車の塗装やガラスの映り込み用の環境マップ（空と地面だけのシーンから生成）
(function envMap() {
  const pm = new THREE.PMREMGenerator(renderer);
  const envScene = new THREE.Scene();
  envScene.add(new THREE.Mesh(new THREE.SphereGeometry(100, 32, 16), skyMat));
  const groundEnv = new THREE.Mesh(new THREE.CircleGeometry(99, 32), new THREE.MeshBasicMaterial({ color: 0x3f5a35 }));
  groundEnv.rotation.x = -Math.PI / 2; groundEnv.position.y = -5;
  envScene.add(groundEnv);
  scene.environment = pm.fromScene(envScene, 0.02).texture;
})();

scene.add(new THREE.HemisphereLight(0xcfe3ff, 0x4d5b3a, 0.55));
const sun = new THREE.DirectionalLight(0xfff1dc, 2.2);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -45 * U, right: 45 * U, top: 45 * U, bottom: -45 * U, near: 10, far: 400 * U });
sun.shadow.bias = -0.0004;
sun.shadow.normalBias = 0.5;
scene.add(sun, sun.target);
const SUN_OFFSET = SUN_DIR.clone().multiplyScalar(200 * U);

// ---- 画質モード（PS1 / PS2 / HD）----
// PS1：240 ライン・頂点のガタつき・15bit カラー＋ディザ・短い描画距離
// PS2：448 ライン・軽いディザ・やや短い描画距離
const GFX_MODES = {
  PS1: { lines: 240, hudLines: 480, snap: 1, colorLevels: 31, fog: [120, 650], shadows: false, nearest: true },
  PS2: { lines: 448, hudLines: 720, snap: 0, colorLevels: 63, fog: [250, 1400], shadows: false, nearest: false },
  HD: { lines: 0, hudLines: 0, snap: 0, colorLevels: 0, fog: [400, 2200], shadows: true, nearest: false },
};
const GFX_ORDER = ['PS1', 'PS2', 'HD'];
let gfxName = 'PS1';
try { const saved = localStorage.getItem('turbo-gfx'); if (GFX_MODES[saved]) gfxName = saved; } catch (e) { /* 無視 */ }
const RETRO_UNIFORMS = {
  uSnap: { value: 1 },
  uSnapRes: { value: new THREE.Vector2(320, 240) },
  uColorLevels: { value: 31 },
};
// すべてのマテリアルのシェーダーに「頂点のスナップ」と「減色＋ディザ」を差し込む
const RETRO_VERT = `
  if (uSnap > 0.5 && gl_Position.w > 0.0) {
    vec2 grid = uSnapRes * 0.5;
    gl_Position.xy = floor(gl_Position.xy / gl_Position.w * grid + 0.5) / grid * gl_Position.w;
  }`;
const RETRO_FRAG = `
  if (uColorLevels > 0.5) {
    ivec2 q = ivec2(mod(gl_FragCoord.xy, 4.0));
    int i = q.x + q.y * 4;
    float bayer[16] = float[16](0.,8.,2.,10.,12.,4.,14.,6.,3.,11.,1.,9.,15.,7.,13.,5.);
    float d = (bayer[i] + 0.5) / 16.0 - 0.5;
    gl_FragColor.rgb = floor(clamp(gl_FragColor.rgb, 0.0, 1.0) * uColorLevels + 0.5 + d) / uColorLevels;
  }`;
function retroizeMaterial(mat) {
  if (!mat || mat.userData.retro) return;
  mat.userData.retro = true;
  if (mat.isShaderMaterial) {
    mat.uniforms = Object.assign(mat.uniforms, RETRO_UNIFORMS);
    mat.fragmentShader = mat.fragmentShader.replace(/}\s*$/, RETRO_FRAG + '\n}').replace(/^/, 'uniform float uColorLevels;\n');
    return;
  }
  mat.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, RETRO_UNIFORMS);
    shader.vertexShader = 'uniform float uSnap;\nuniform vec2 uSnapRes;\n' + shader.vertexShader.replace('#include <project_vertex>', '#include <project_vertex>' + RETRO_VERT);
    shader.fragmentShader = 'uniform float uColorLevels;\n' + shader.fragmentShader.replace('#include <dithering_fragment>', '#include <dithering_fragment>' + RETRO_FRAG);
  };
  mat.customProgramCacheKey = () => 'retro';
}
function retroize(obj) {
  obj.traverse((o) => {
    if (!o.material) return;
    (Array.isArray(o.material) ? o.material : [o.material]).forEach(retroizeMaterial);
  });
}
const allTextures = [];

function applyGfx() {
  const g = GFX_MODES[gfxName];
  RETRO_UNIFORMS.uSnap.value = g.snap;
  RETRO_UNIFORMS.uColorLevels.value = g.colorLevels;
  scene.fog.near = g.fog[0] * U; scene.fog.far = g.fog[1] * U;
  sun.castShadow = g.shadows;
  for (const t of allTextures) {
    t.magFilter = g.nearest ? THREE.NearestFilter : THREE.LinearFilter;
    t.minFilter = g.nearest ? THREE.NearestMipmapNearestFilter : THREE.LinearMipmapLinearFilter;
    t.anisotropy = g.nearest ? 1 : renderer.capabilities.getMaxAnisotropy();
    t.needsUpdate = true;
  }
  canvas.style.imageRendering = g.lines ? 'pixelated' : 'auto';
  hud.style.imageRendering = g.hudLines ? 'pixelated' : 'auto';
  try { localStorage.setItem('turbo-gfx', gfxName); } catch (e) { /* 無視 */ }
  resize();
}
addEventListener('keydown', (e) => {
  if (e.code === 'KeyP') { gfxName = GFX_ORDER[(GFX_ORDER.indexOf(gfxName) + 1) % GFX_ORDER.length]; applyGfx(); }
});

let HUD_SCALE = 1;
function resize() {
  const g = GFX_MODES[gfxName];
  W = innerWidth; H = innerHeight;
  const dev = Math.min(2, window.devicePixelRatio || 1);
  DPR = g.lines ? g.lines / H : dev;            // 3D の解像度（PS1 は縦 240 ライン）
  HUD_SCALE = g.hudLines ? g.hudLines / H : dev; // HUD の解像度
  renderer.setPixelRatio(DPR);
  renderer.setSize(W, H, false);
  RETRO_UNIFORMS.uSnapRes.value.set(Math.round(W * DPR), Math.round(H * DPR));
  hud.width = Math.round(W * HUD_SCALE); hud.height = Math.round(H * HUD_SCALE);
  camera.aspect = W / H;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
resize();

// ---- テクスチャ（Canvas で生成）----
// 当時風に低解像度のテクスチャにする（文字の入ったものは少しだけ）
function canvasTexture(w, h, draw, repeat = true) {
  const src = document.createElement('canvas');
  src.width = w; src.height = h;
  draw(src.getContext('2d'), w, h);
  const k = repeat ? 0.25 : 0.5;
  const c = document.createElement('canvas');
  c.width = Math.max(4, Math.round(w * k)); c.height = Math.max(4, Math.round(h * k));
  c.getContext('2d').drawImage(src, 0, 0, c.width, c.height);
  const t = new THREE.CanvasTexture(c);
  allTextures.push(t);
  if (repeat) t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.encoding = THREE.sRGBEncoding;
  t.anisotropy = renderer.capabilities.getMaxAnisotropy();
  return t;
}
function speckle(g, w, h, base, amount, n, size = 2) {
  g.fillStyle = base; g.fillRect(0, 0, w, h);
  for (let i = 0; i < n; i++) {
    const v = Math.random() * amount;
    g.fillStyle = Math.random() < 0.5 ? `rgba(255,255,255,${v})` : `rgba(0,0,0,${v})`;
    g.fillRect(Math.random() * w, Math.random() * h, size, size);
  }
}
// 路面：幅 15m を 512px、長さ 15m で 1 リピート。両端に白線、走行ライン付近にタイヤのゴム跡
const roadTex = canvasTexture(512, 512, (g, w, h) => {
  speckle(g, w, h, '#4a4d51', 0.1, 40000, 1.5);
  const grad = g.createLinearGradient(0, 0, w, 0);
  grad.addColorStop(0.0, 'rgba(0,0,0,0)'); grad.addColorStop(0.35, 'rgba(0,0,0,.16)');
  grad.addColorStop(0.5, 'rgba(0,0,0,.2)'); grad.addColorStop(0.65, 'rgba(0,0,0,.16)'); grad.addColorStop(1, 'rgba(0,0,0,0)');
  g.fillStyle = grad; g.fillRect(0, 0, w, h);
  g.fillStyle = '#f2f2f2';
  g.fillRect(4, 0, 9, h); g.fillRect(w - 13, 0, 9, h);
  for (let i = 0; i < 40; i++) { // ひび・補修跡
    g.strokeStyle = `rgba(20,20,20,${0.08 + Math.random() * 0.1})`; g.lineWidth = 1;
    g.beginPath(); let x = 30 + Math.random() * (w - 60), y = Math.random() * h; g.moveTo(x, y);
    for (let k = 0; k < 5; k++) { x += (Math.random() - 0.5) * 30; y += Math.random() * 20; g.lineTo(x, y); }
    g.stroke();
  }
});
const kerbTex = canvasTexture(16, 64, (g, w, h) => {
  g.fillStyle = '#f1f1f1'; g.fillRect(0, 0, w, h);
  g.fillStyle = '#c8202a'; g.fillRect(0, 0, w, h / 2);
  g.fillStyle = 'rgba(0,0,0,.15)'; g.fillRect(0, 0, 2, h);
});
const grassTex = canvasTexture(512, 512, (g, w, h) => {
  speckle(g, w, h, '#4f7f3c', 0.08, 50000, 1.5);
  g.fillStyle = 'rgba(255,255,255,.035)'; g.fillRect(0, 0, w / 2, h); // 芝刈りのしま模様
});
grassTex.repeat.set(1 / (20 * U), 1 / (20 * U));
const gravelTex = canvasTexture(256, 256, (g, w, h) => speckle(g, w, h, '#b9a888', 0.25, 30000, 2));
gravelTex.repeat.set(6, 1);
const checkerTex = canvasTexture(64, 64, (g, w, h) => {
  const s = 16;
  for (let i = 0; i < w / s; i++) for (let j = 0; j < h / s; j++) {
    g.fillStyle = (i + j) % 2 ? '#111' : '#f4f4f4'; g.fillRect(i * s, j * s, s, s);
  }
});

// ---- 地面 ----
const center = { x: (track.bounds.minX + track.bounds.maxX) / 2, y: (track.bounds.minY + track.bounds.maxY) / 2 };
(function groundPlane() {
  const geo = new THREE.PlaneGeometry(9000 * U, 9000 * U, 150, 150); // フォグと頂点スナップのため細かく分割
  geo.rotateX(-Math.PI / 2);
  // ワールド座標を UV に（芝のしま模様をワールドに固定）
  const pos = geo.attributes.position, uv = geo.attributes.uv;
  for (let i = 0; i < pos.count; i++) uv.setXY(i, pos.getX(i) + center.x, pos.getZ(i) + center.y);
  const ground = new THREE.Mesh(geo, new THREE.MeshLambertMaterial({ map: grassTex }));
  ground.position.set(center.x, -3, center.y); // 路面やグラベルと重ならないよう少し下げる
  ground.receiveShadow = true;
  scene.add(ground);
})();

// ---- コースに沿った帯状メッシュ ----
// offA, offB：中心線からの横方向の距離、mask(i)：その区間を描くか、yB：B 側の高さ（縦の帯にも使う）
function makeStrip({ offA, offB, y, vLen, mat, mask = () => true, yB = null }) {
  const { pts, tangents, N } = track;
  const pos = [], uv = [], idx = [];
  let vtx = 0;
  for (let i = 0; i < N; i++) {
    const j = (i + 1) % N;
    if (!mask(i) || !mask(j)) continue;
    for (const k of [i, j]) {
      const p = pts[k], a = tangents[k];
      const rx = -Math.sin(a), ry = Math.cos(a);
      const v = ((k === j && j === 0 ? N : k) * SAMPLE_SPACING) / vLen;
      pos.push(p[0] + rx * offA, y, p[1] + ry * offA, p[0] + rx * offB, yB ?? y, p[1] + ry * offB);
      uv.push(0, v, 1, v);
    }
    idx.push(vtx, vtx + 2, vtx + 1, vtx + 1, vtx + 2, vtx + 3);
    vtx += 4;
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
const polyMat = (o) => Object.assign(o, { polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -1 });
makeStrip({ offA: -ROAD_HALF, offB: ROAD_HALF, y: 0.15, vLen: 15 * U, mat: new THREE.MeshStandardMaterial(polyMat({ map: roadTex, roughness: 0.92, metalness: 0, side: THREE.DoubleSide })) });
const kerbMat = new THREE.MeshStandardMaterial(polyMat({ map: kerbTex, roughness: 0.7, side: THREE.DoubleSide }));
const gravelMat = new THREE.MeshLambertMaterial(polyMat({ map: gravelTex, side: THREE.DoubleSide }));
for (const s of [-1, 1]) {
  makeStrip({ offA: s * ROAD_HALF, offB: s * (ROAD_HALF + KERB_W), y: 0.25, yB: 0.6, vLen: 2 * U, mat: kerbMat, mask: (i) => track.kerb[i] });
  makeStrip({ offA: s * (ROAD_HALF + KERB_W * 0.6), offB: s * (ROAD_HALF + KERB_W + GRAVEL_W), y: 0.1, vLen: 25 * U, mat: gravelMat, mask: (i) => track.gravel[i] === s });
}

// ---- ガードレール ----
(function guardRails() {
  const railMat = new THREE.MeshStandardMaterial({ color: 0xc4c9ce, metalness: 0.7, roughness: 0.35, side: THREE.DoubleSide });
  const postGeo = new THREE.BoxGeometry(1.2, 7, 1.2); postGeo.translate(0, 3.5, 0);
  const posts = [];
  for (const s of [-1, 1]) {
    const mask = (i) => track.rail[s][i];
    for (const [y0, y1] of [[4, 5.5], [6, 7.5]]) {
      const m = makeStrip({ offA: s * RAIL_OFF, offB: s * RAIL_OFF, y: y0, yB: y1, vLen: 10 * U, mat: railMat, mask });
      m.castShadow = true;
    }
    for (let i = 0; i < track.N; i += 3) if (mask(i)) {
      const p = track.pts[i], a = track.tangents[i];
      posts.push([p[0] - Math.sin(a) * (RAIL_OFF + 0.6) * s, p[1] + Math.cos(a) * (RAIL_OFF + 0.6) * s, a]);
    }
  }
  const inst = new THREE.InstancedMesh(postGeo, new THREE.MeshStandardMaterial({ color: 0x8a8f94, roughness: 0.6 }), posts.length);
  const m = new THREE.Matrix4();
  posts.forEach(([x, y, a], i) => { m.makeRotationY(-a); m.setPosition(x, 0, y); inst.setMatrixAt(i, m); });
  inst.castShadow = true;
  scene.add(inst);
})();

// ---- スタート地点（ライン・グリッド・ゲート・観客席）----
(function startArea() {
  const p = track.pts[0], a = track.tangents[0];
  const fx = Math.cos(a), fy = Math.sin(a), rx = -fy, ry = fx;
  const flat = (w, l, mat, x, y, ang, h = 0.35) => { // w：進行方向の長さ、l：横方向の長さ
    const geo = new THREE.PlaneGeometry(w, l);
    geo.rotateX(-Math.PI / 2);
    const m = new THREE.Mesh(geo, mat);
    m.rotation.y = -ang;
    m.position.set(x, h, y); m.receiveShadow = true;
    scene.add(m);
  };
  checkerTex.repeat.set(1, 15);
  flat(1.2 * U, ROAD_HALF * 2, new THREE.MeshLambertMaterial(polyMat({ map: checkerTex })), p[0], p[1], a);
  // グリッドの白線
  const white = new THREE.MeshLambertMaterial(polyMat({ color: 0xeeeeee }));
  for (const { back, lat } of GRID) {
    const q = track.pts[(track.N - back + 3) % track.N];
    const cx = q[0] + rx * lat, cy = q[1] + ry * lat;
    flat(0.25 * U, 2.4 * U, white, cx, cy, a);
    flat(1.2 * U, 0.2 * U, white, cx - fx * 0.6 * U + rx * 1.1 * U, cy - fy * 0.6 * U + ry * 1.1 * U, a);
    flat(1.2 * U, 0.2 * U, white, cx - fx * 0.6 * U - rx * 1.1 * U, cy - fy * 0.6 * U - ry * 1.1 * U, a);
  }

  // ゲート（スタートライン上の門型）
  const gate = new THREE.Group();
  const postMat = new THREE.MeshStandardMaterial({ color: 0x2c333d, roughness: 0.5, metalness: 0.4 });
  const span = ROAD_HALF + 4 * U;
  for (const s of [-1, 1]) {
    const post = new THREE.Mesh(new THREE.BoxGeometry(0.8 * U, 8 * U, 0.8 * U), postMat);
    post.position.set(0, 4 * U, s * span);
    post.castShadow = true;
    gate.add(post);
    obstacles.push({ type: 'circle', x: p[0] + rx * span * s, y: p[1] + ry * span * s, r: 0.5 * U });
  }
  const bannerTex = canvasTexture(1024, 96, (g, w, h) => {
    g.fillStyle = '#1b1f27'; g.fillRect(0, 0, w, h);
    g.fillStyle = '#c8202a'; g.fillRect(0, h - 10, w, 10);
    g.fillStyle = '#ffffff'; g.font = 'bold 60px "DotGothic16", system-ui, sans-serif';
    g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText('TURBO CIRCUIT', w / 2, h / 2 - 2);
  }, false);
  const bMat = new THREE.MeshStandardMaterial({ map: bannerTex, roughness: 0.6 });
  const beam = new THREE.Mesh(new THREE.BoxGeometry(0.5 * U, 1.6 * U, span * 2 + 0.8 * U), postMat);
  beam.position.y = 7.4 * U;
  beam.castShadow = true;
  gate.add(beam);
  for (const s of [-1, 1]) { // 前後の面にバナーを貼る
    const face = new THREE.Mesh(new THREE.PlaneGeometry(span * 2 + 0.8 * U, 1.6 * U), bMat);
    face.position.set(s * 0.26 * U, 7.4 * U, 0);
    face.rotation.y = s * Math.PI / 2;
    gate.add(face);
  }
  gate.position.set(p[0], 0, p[1]);
  gate.rotation.y = -a;
  scene.add(gate);

  // 観客席（ガードレールの外側）＋観客
  const stand = new THREE.Group();
  const concrete = new THREE.MeshStandardMaterial({ color: 0xa7adb3, roughness: 0.9 });
  const len = 90 * U, rows = 8, rowD = 1.2 * U, rowH = 0.6 * U;
  for (let i = 0; i < rows; i++) {
    const step = new THREE.Mesh(new THREE.BoxGeometry(len, rowH * (i + 1), rowD), concrete);
    step.position.set(0, rowH * (i + 1) / 2, i * rowD);
    step.castShadow = step.receiveShadow = true;
    stand.add(step);
  }
  const roofH = rowH * rows + 5 * U;
  const roof = new THREE.Mesh(new THREE.BoxGeometry(len + 2 * U, 0.4 * U, rows * rowD + 3 * U), new THREE.MeshStandardMaterial({ color: 0xe6e9ec, roughness: 0.5, metalness: 0.3 }));
  roof.position.set(0, roofH, rows * rowD / 2);
  roof.castShadow = true;
  stand.add(roof);
  for (let k = -4; k <= 4; k++) {
    const col = new THREE.Mesh(new THREE.BoxGeometry(0.4 * U, roofH, 0.4 * U), postMat);
    col.position.set(k * len / 8.5, roofH / 2, rows * rowD + 0.5 * U);
    col.castShadow = true;
    stand.add(col);
  }
  const people = [];
  for (let i = 0; i < rows; i++) for (let x = -len / 2 + 0.5 * U; x < len / 2; x += 0.6 * U) if (Math.random() < 0.7) people.push([x + (Math.random() - 0.5) * 2, rowH * (i + 1), i * rowD - 0.1 * U]);
  const personGeo = new THREE.BoxGeometry(0.45 * U, 0.8 * U, 0.35 * U); personGeo.translate(0, 0.4 * U, 0);
  const crowd = new THREE.InstancedMesh(personGeo, new THREE.MeshLambertMaterial(), people.length);
  const mtx = new THREE.Matrix4(), col = new THREE.Color();
  const shirt = [0xd7263d, 0x1e5bd8, 0xffffff, 0xf2c14e, 0x2a2a2a, 0x1f9e57, 0xf29e1d, 0x8fb8de];
  people.forEach(([x, y, z], i) => {
    mtx.makeTranslation(x, y, z); crowd.setMatrixAt(i, mtx);
    crowd.setColorAt(i, col.setHex(shirt[(Math.random() * shirt.length) | 0]));
  });
  stand.add(crowd);
  // 進行方向の左側に配置。段はコースから離れる向きに上がる（ローカル +Z ＝ ワールドの左）
  const side = -(RAIL_OFF + 3 * U);
  stand.position.set(p[0] + rx * side - fx * 10 * U, 0, p[1] + ry * side - fy * 10 * U);
  stand.rotation.y = -a + Math.PI;
  scene.add(stand);
  const mid = rows * rowD / 2;
  const sx = stand.position.x - rx * mid, sy = stand.position.z - ry * mid;
  obstacles.push({ type: 'box', angle: a, hw: len / 2, hh: mid + 0.6 * U, x: sx, y: sy });
  game.standPos = { x: sx, y: sy, r: len / 2 + 15 * U };
})();

// ---- 看板 ----
(function billboards() {
  const brands = [['APEX TYRES', '#ffd23f', '#111'], ['VELOCITY OIL', '#fff', '#c8202a'], ['NOVA MOTORS', '#fff', '#1e5bd8'], ['GRIP+', '#111', '#f29e1d'], ['ZENITH FUEL', '#fff', '#1f9e57']];
  const mats = brands.map(([t, fg, bg]) => new THREE.MeshStandardMaterial({
    roughness: 0.6,
    map: canvasTexture(512, 128, (g, w, h) => {
      g.fillStyle = bg; g.fillRect(0, 0, w, h);
      g.fillStyle = fg; g.font = 'bold 72px "DotGothic16", system-ui, sans-serif';
      g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(t, w / 2, h / 2 + 4);
    }, false),
  }));
  const back = new THREE.MeshStandardMaterial({ color: 0x555b62, roughness: 0.8 });
  let n = 0;
  for (let i = 150; i < track.N; i += 260) {
    for (const s of [-1, 1]) {
      if (!track.rail[s][i] || Math.abs(track.curv[i]) > 1 / (200 * U)) continue;
      const p = track.pts[i], a = track.tangents[i];
      const off = (RAIL_OFF + 2.5 * U) * s;
      const x = p[0] - Math.sin(a) * off, y = p[1] + Math.cos(a) * off;
      if (game.standPos && Math.hypot(x - game.standPos.x, y - game.standPos.y) < game.standPos.r) continue;
      const m = mats[n++ % mats.length];
      const board = new THREE.Mesh(new THREE.BoxGeometry(12 * U, 3 * U, 0.3 * U), [back, back, back, back, m, back]);
      board.position.set(x, 2.5 * U, y);
      // BoxGeometry の +Z 面（看板の表）をコースの中心に向ける
      board.rotation.y = -a + (s > 0 ? Math.PI : 0);
      board.castShadow = true;
      scene.add(board);
      for (const k of [-1, 1]) {
        const leg = new THREE.Mesh(new THREE.BoxGeometry(0.2 * U, 1 * U, 0.2 * U), back);
        leg.position.set(k * 5 * U, -2 * U, 0);
        board.add(leg);
      }
    }
  }
})();

// ---- 木と山 ----
(function scenery() {
  const spots = [];
  const { minX, minY, maxX, maxY } = track.bounds;
  let tries = 0;
  const minClear = RAIL_OFF + 8 * U;
  while (spots.length < 1400 && tries++ < 30000) {
    const x = minX - 250 * U + Math.random() * (maxX - minX + 500 * U);
    const y = minY - 250 * U + Math.random() * (maxY - minY + 500 * U);
    if (track.clearance(x, y, null, 0).other < minClear) continue;
    if (game.standPos && Math.hypot(x - game.standPos.x, y - game.standPos.y) < game.standPos.r) continue;
    spots.push([x, y, 0.7 + Math.random() * 0.7]);
  }
  const trunkGeo = new THREE.CylinderGeometry(0.18 * U, 0.3 * U, 3 * U, 6); trunkGeo.translate(0, 1.5 * U, 0);
  const coneGeo = new THREE.ConeGeometry(2.4 * U, 8 * U, 8); coneGeo.translate(0, 6.5 * U, 0);
  const ballGeo = new THREE.IcosahedronGeometry(3.2 * U, 1); ballGeo.translate(0, 5.5 * U, 0);
  const half = Math.floor(spots.length / 2);
  const trunks = new THREE.InstancedMesh(trunkGeo, new THREE.MeshLambertMaterial({ color: 0x5a3f28 }), spots.length);
  const conifers = new THREE.InstancedMesh(coneGeo, new THREE.MeshLambertMaterial({ flatShading: true }), half);
  const broad = new THREE.InstancedMesh(ballGeo, new THREE.MeshLambertMaterial({ flatShading: true }), spots.length - half);
  const m = new THREE.Matrix4(), q = new THREE.Quaternion(), s = new THREE.Vector3(), v = new THREE.Vector3(), up = new THREE.Vector3(0, 1, 0);
  const col = new THREE.Color();
  spots.forEach(([x, y, k], i) => {
    q.setFromAxisAngle(up, Math.random() * 6);
    s.set(k, k * (0.85 + Math.random() * 0.4), k); v.set(x, 0, y);
    m.compose(v, q, s);
    trunks.setMatrixAt(i, m);
    if (i < half) { conifers.setMatrixAt(i, m); conifers.setColorAt(i, col.setHSL(0.3 + Math.random() * 0.05, 0.4, 0.2 + Math.random() * 0.07)); }
    else { broad.setMatrixAt(i - half, m); broad.setColorAt(i - half, col.setHSL(0.22 + Math.random() * 0.08, 0.45, 0.27 + Math.random() * 0.08)); }
    obstacles.push({ type: 'circle', x, y, r: 0.35 * U * k });
  });
  trunks.castShadow = conifers.castShadow = broad.castShadow = true;
  scene.add(trunks, conifers, broad);

  // 遠くの山
  const R = Math.max(maxX - minX, maxY - minY) / 2 + 900 * U;
  const mountMat = new THREE.MeshLambertMaterial({ color: 0x5f7a66, flatShading: true });
  for (let i = 0; i < 26; i++) {
    const ang = (i / 26) * Math.PI * 2 + Math.random() * 0.15;
    const r = R + Math.random() * 400 * U;
    const h = 150 * U + Math.random() * 250 * U, rad = 300 * U + Math.random() * 250 * U;
    const geo = new THREE.ConeGeometry(rad, h, 9, 3);
    const pos = geo.attributes.position;
    for (let k = 0; k < pos.count; k++) if (pos.getY(k) < h / 2 - 1) pos.setXYZ(k, pos.getX(k) * (0.85 + Math.random() * 0.3), pos.getY(k), pos.getZ(k) * (0.85 + Math.random() * 0.3));
    geo.computeVertexNormals();
    const mt = new THREE.Mesh(geo, mountMat);
    mt.position.set(center.x + Math.cos(ang) * r, h / 2 - 5 * U, center.y + Math.sin(ang) * r);
    scene.add(mt);
  }
})();

// ---- 車のモデル（実寸：全長 4.5m・全幅 1.85m・全高 1.3m）----
// 前後方向（x）に並べた断面をつないで（ロフト）、なめらかな車体を作る。以下の寸法は m
const CAR_SHAPE = {
  halfLen: 2.25,
  // 全幅（上から見て前後の端が丸くなる）
  width(x) {
    const t = Math.abs(x) / this.halfLen, p = x > 0 ? 3.2 : 5;
    return 1.85 * Math.pow(Math.max(0, 1 - Math.pow(t, p)), 1 / p);
  },
  // ベルトライン（ボンネット・ドア上端・トランク）の高さ
  belt(x) {
    if (x >= 0.62) { const t = (x - 0.62) / 1.63; return 0.88 - 0.3 * Math.pow(t, 1.7); }
    if (x >= -1.8) return 0.88 + 0.07 * (0.62 - x) / 2.42;
    const t = (-1.8 - x) / 0.45; return 0.95 - 0.1 * t * t;
  },
  // 車体下端（ホイールアーチの部分は持ち上がる）
  bottom(x) {
    let b = 0.2;
    if (x > 1.85) b += (x - 1.85) * 0.45;
    if (x < -1.95) b += (-1.95 - x) * 0.4;
    for (const wx of [1.3, -1.3]) {
      const d = Math.abs(x - wx), r = 0.4;
      if (d < r) b = Math.max(b, 0.33 + Math.sqrt(r * r - d * d));
    }
    return b;
  },
  // キャビン（窓まわり）
  cabin: { front: 0.66, roofFront: 0.08, roofRear: -1.15, rear: -1.9, roofH: 1.3 },
  roof(x) {
    const c = this.cabin, belt = this.belt(x);
    if (x > c.roofFront) { const t = (x - c.roofFront) / (c.front - c.roofFront); return belt + (c.roofH - belt) * (1 - Math.pow(t, 1.25)); }
    if (x < c.roofRear) { const t = (c.roofRear - x) / (c.roofRear - c.rear); return belt + (c.roofH - belt) * (1 - Math.pow(t, 1.5)); }
    const m = (x - (c.roofFront + c.roofRear) / 2) / ((c.roofFront - c.roofRear) / 2);
    return c.roofH - 0.02 * m * m;
  },
};

function loft(stations, ringFn, ringN, closed, pickGroup) {
  const pos = [], idx = [[], []];
  for (const x of stations) for (const [y, z] of ringFn(x)) pos.push(x * U, y * U, z * U);
  const per = ringN;
  for (let i = 0; i < stations.length - 1; i++) {
    for (let j = 0; j < (closed ? per : per - 1); j++) {
      const j2 = (j + 1) % per;
      const a = i * per + j, b = i * per + j2, c = (i + 1) * per + j, d = (i + 1) * per + j2;
      const g = pickGroup ? pickGroup((stations[i] + stations[i + 1]) / 2, j, per) : 0;
      idx[g].push(a, c, b, b, c, d);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  geo.setIndex([...idx[0], ...idx[1]]);
  geo.addGroup(0, idx[0].length, 0);
  geo.addGroup(idx[0].length, idx[1].length, 1);
  geo.computeVertexNormals();
  return geo;
}

const carBodyGeo = (() => {
  const S = CAR_SHAPE, stations = [];
  for (let x = -S.halfLen; x <= S.halfLen + 1e-6; x += 0.15) stations.push(Math.max(-S.halfLen, Math.min(S.halfLen, x)));
  const N = 22, n = 5; // 断面の点数と角の丸さ（超楕円の指数）
  return loft(stations, (x) => {
    const hw = S.width(x) / 2, b = S.bottom(x), h = S.belt(x);
    const yc = (b + h) / 2, hh = (h - b) / 2;
    const pts = [];
    for (let k = 0; k < N; k++) {
      const th = (k / N) * Math.PI * 2;
      const c = Math.cos(th), s = Math.sin(th);
      const zz = Math.sign(c) * Math.pow(Math.abs(c), 2 / n), yy = Math.sign(s) * Math.pow(Math.abs(s), 2 / n);
      const tumble = 1 - 0.06 * Math.max(0, yy); // 上ほど少し内側へ
      pts.push([yc + hh * yy, hw * zz * tumble]);
    }
    return pts;
  }, N, true, null);
})();

// キャビン：ガラス（グループ 0）と塗装（グループ 1：ルーフ・ピラー）に塗り分ける
const carCabinGeo = (() => {
  const S = CAR_SHAPE, c = S.cabin, stations = [];
  for (let x = c.rear; x <= c.front + 1e-6; x += 0.1) stations.push(Math.min(c.front, x));
  const N = 12;
  const sideFront = 0.42, sideRear = -1.62, bPillar = -0.48;
  return loft(stations, (x) => {
    const belt = S.belt(x) - 0.01, top = S.roof(x);
    const wb = S.width(x) / 2 * 0.9, wt = S.width(x) / 2 * 0.66;
    const pts = [];
    for (let k = 0; k < N; k++) {
      const ph = (k / (N - 1)) * Math.PI;
      const s = Math.sin(ph), cc = Math.cos(ph);
      pts.push([belt + (top - belt) * Math.pow(s, 0.35), cc * (wt + (wb - wt) * (1 - Math.pow(s, 0.6)))]);
    }
    return pts;
  }, N, false, (x, j, per) => {
    const t = Math.abs((j + 0.5) / (per - 1) * 2 - 1); // 0 = 中央（屋根）、1 = 側面の下端
    const isTop = t < 0.62;
    if (isTop) return x <= c.roofFront && x >= c.roofRear ? 1 : 0;
    if (x > sideFront || x < sideRear) return 1;            // A ピラー・C ピラー
    if (Math.abs(x - bPillar) < 0.05) return 1;               // B ピラー
    return 0;
  });
})();

// ---- タイヤとホイール ----
const tyreGeo = (() => {
  const R = CAR.wheelR / U, w = 0.235 / 2, rim = 0.235;
  const prof = [[rim, -w * 0.98], [R - 0.035, -w], [R - 0.008, -w * 0.85], [R, -w * 0.55], [R, w * 0.55], [R - 0.008, w * 0.85], [R - 0.035, w], [rim, w * 0.98]]
    .map(([r, y]) => new THREE.Vector2(r * U, y * U));
  const g = new THREE.LatheGeometry(prof, 14);
  g.rotateX(Math.PI / 2); // 回転軸を z に
  return g;
})();
const rimBarrelGeo = new THREE.CylinderGeometry(0.235 * U, 0.235 * U, 0.22 * U, 28, 1, true); rimBarrelGeo.rotateX(Math.PI / 2);
const rimLipGeo = new THREE.RingGeometry(0.205 * U, 0.236 * U, 32);
const spokeGeo2 = (() => { const g = new THREE.BoxGeometry(0.17 * U, 0.032 * U, 0.03 * U); g.translate(0.115 * U, 0, 0); return g; })();
const hubGeo = new THREE.CylinderGeometry(0.06 * U, 0.065 * U, 0.04 * U, 16); hubGeo.rotateX(Math.PI / 2);
const discGeo = new THREE.CylinderGeometry(0.17 * U, 0.17 * U, 0.028 * U, 28); discGeo.rotateX(Math.PI / 2);
const caliperGeo = new THREE.BoxGeometry(0.1 * U, 0.07 * U, 0.06 * U);

const tyreMat = new THREE.MeshStandardMaterial({ color: 0x1a1a1a, roughness: 0.9, side: THREE.DoubleSide });
const rimMat = new THREE.MeshStandardMaterial({ color: 0xb9bec4, metalness: 1, roughness: 0.28, side: THREE.DoubleSide });
const rimDarkMat = new THREE.MeshStandardMaterial({ color: 0x2a2d31, metalness: 0.6, roughness: 0.5, side: THREE.DoubleSide });
const discMat = new THREE.MeshStandardMaterial({ color: 0x777b80, metalness: 0.8, roughness: 0.45 });
const caliperMat = new THREE.MeshStandardMaterial({ color: 0xc81e1e, roughness: 0.4 });

function makeWheel(outward) {
  // outward：+1 なら +z 側が外側。見た目のグループを z 方向に反転して左右を作る
  const spin = new THREE.Group();
  const vis = new THREE.Group();
  vis.scale.z = outward;
  spin.add(vis);
  const add = (geo, mat, z = 0) => { const m = new THREE.Mesh(geo, mat); m.position.z = z; m.castShadow = true; vis.add(m); return m; };
  add(tyreGeo, tyreMat);
  add(rimBarrelGeo, rimDarkMat);
  add(rimLipGeo, rimMat, 0.1 * U);
  for (let k = 0; k < 10; k++) {
    const s = add(spokeGeo2, rimMat, 0.085 * U);
    s.rotation.z = (k / 10) * Math.PI * 2;
    s.rotation.y = -0.12; // 外側へ少し反らせる
  }
  add(hubGeo, rimMat, 0.085 * U);
  add(discGeo, discMat, 0.0);
  return spin;
}

const glassMat = new THREE.MeshPhysicalMaterial({ color: 0x0b1016, roughness: 0.04, metalness: 0.1, clearcoat: 1, clearcoatRoughness: 0.02, envMapIntensity: 1.6 });
const blackMat = new THREE.MeshStandardMaterial({ color: 0x15171a, roughness: 0.6 });
const trimMat = new THREE.MeshStandardMaterial({ color: 0x0d0e10, roughness: 0.35, metalness: 0.3 });
const chromeMat = new THREE.MeshStandardMaterial({ color: 0xdddddd, metalness: 1, roughness: 0.15 });
const lightMat = new THREE.MeshPhysicalMaterial({ color: 0xcfd6de, emissive: 0xdfe8ff, emissiveIntensity: 0.35, metalness: 0.6, roughness: 0.05, clearcoat: 1 });
const tailMat = new THREE.MeshPhysicalMaterial({ color: 0x5a0000, emissive: 0xff1010, emissiveIntensity: 0.45, roughness: 0.1, clearcoat: 1 });
const brakeLitMat = new THREE.MeshStandardMaterial({ color: 0xff0000, emissive: 0xff0000, emissiveIntensity: 1.6 });
const sphereGeo = new THREE.SphereGeometry(1, 20, 12);
const plateTex = canvasTexture(256, 56, (g, w, h) => {
  g.fillStyle = '#f4f4f0'; g.fillRect(0, 0, w, h);
  g.strokeStyle = '#333'; g.lineWidth = 3; g.strokeRect(2, 2, w - 4, h - 4);
  g.fillStyle = '#222'; g.font = 'bold 36px "DotGothic16", ui-monospace, monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('TC · 01', w / 2, h / 2 + 2);
}, false);
const plateMat = new THREE.MeshStandardMaterial({ map: plateTex, roughness: 0.5 });

// 車の下の接地影（ぼかした楕円）
const contactTex = canvasTexture(128, 64, (g, w, h) => {
  const grad = g.createRadialGradient(w / 2, h / 2, 4, w / 2, h / 2, w / 2);
  grad.addColorStop(0, 'rgba(0,0,0,.9)'); grad.addColorStop(0.6, 'rgba(0,0,0,.5)'); grad.addColorStop(1, 'rgba(0,0,0,0)');
  g.save(); g.scale(1, h / w); g.fillStyle = grad; g.fillRect(0, 0, w, w); g.restore();
}, false);

function makeCarMesh(color) {
  const S = CAR_SHAPE;
  const root = new THREE.Group();     // 位置・向き
  const body = new THREE.Group();     // 傾き（ロール・ピッチ）
  root.add(body);
  const paint = new THREE.MeshPhysicalMaterial({ color, roughness: 0.38, metalness: 0.15, clearcoat: 1, clearcoatRoughness: 0.05, envMapIntensity: 0.8 });
  const mesh = (geo, mat) => { const m = new THREE.Mesh(geo, mat); m.castShadow = true; body.add(m); return m; };
  const blob = (mat, x, y, z, sx, sy, sz, ry = 0, rz = 0) => { // 楕円体のパーツ（ライト・ミラーなど）
    const m = mesh(sphereGeo, mat);
    m.position.set(x * U, y * U, z * U); m.scale.set(sx * U, sy * U, sz * U);
    m.rotation.set(0, ry, rz);
    return m;
  };
  const box = (mat, x, y, z, sx, sy, sz) => {
    const m = mesh(new THREE.BoxGeometry(sx * U, sy * U, sz * U), mat);
    m.position.set(x * U, y * U, z * U);
    return m;
  };

  mesh(carBodyGeo, paint);
  mesh(carCabinGeo, [glassMat, paint]);

  for (const s of [-1, 1]) {
    // ヘッドライト（車体の角に沿って少し斜め）
    const hx = 1.97, hz = s * (S.width(hx) / 2 - 0.2);
    blob(trimMat, hx - 0.01, S.belt(hx) - 0.065, hz, 0.21, 0.05, 0.19, s * 0.35);
    blob(lightMat, hx + 0.01, S.belt(hx) - 0.06, hz, 0.19, 0.035, 0.16, s * 0.35);
    // テールランプ
    const tx = -2.13, tz = s * (S.width(tx) / 2 - 0.2);
    blob(tailMat, tx, S.belt(tx) - 0.07, tz, 0.08, 0.05, 0.22, -s * 0.25);
    // ドアミラー
    const mx = 0.5, mz = s * (S.width(mx) / 2 + 0.05);
    blob(paint, mx, 0.98, mz, 0.09, 0.05, 0.075);
    box(trimMat, mx - 0.02, 0.95, mz - s * 0.06, 0.05, 0.03, 0.05);
    // サイドスカート
    box(trimMat, 0, 0.21, s * (S.width(0) / 2 - 0.04), 1.7, 0.05, 0.05);
    // マフラー
    const ex = mesh(new THREE.CylinderGeometry(0.045 * U, 0.045 * U, 0.12 * U, 14, 1, true), chromeMat);
    ex.rotation.z = Math.PI / 2; ex.position.set(-2.2 * U, 0.27 * U, s * 0.45 * U);
  }
  const brakeLights = [-1, 1].map((s) => {
    const tx = -2.14, tz = s * (S.width(tx) / 2 - 0.2);
    const m = blob(brakeLitMat, tx, S.belt(tx) - 0.07, tz, 0.081, 0.051, 0.221, -s * 0.25);
    m.visible = false; m.castShadow = false;
    return m;
  });
  // フロントグリル・エアインテーク
  blob(trimMat, 2.12, 0.42, 0, 0.12, 0.09, 0.42);
  blob(trimMat, 2.0, 0.3, 0, 0.18, 0.05, 0.6);
  // リア：ディフューザー・ナンバープレート・トランクのスポイラーリップ
  box(trimMat, -2.05, 0.24, 0, 0.35, 0.06, 1.1);
  const plate = mesh(new THREE.PlaneGeometry(0.5 * U, 0.11 * U), plateMat);
  plate.position.set(-2.262 * U, 0.52 * U, 0); plate.rotation.y = -Math.PI / 2;
  box(paint, -2.08, S.belt(-2.08) + 0.015, 0, 0.12, 0.025, S.width(-2.08) * 0.85);

  // タイヤ（前輪はハンドルで向きが変わる）。キャリパーは回転しない
  const wheels = [], steerPivots = [];
  const wx = CAR.wheelbase / 2, wz = CAR.track / 2;
  for (const [x, z, front] of [[wx, -wz, true], [wx, wz, true], [-wx, -wz, false], [-wx, wz, false]]) {
    const out = z > 0 ? 1 : -1;
    const pivot = new THREE.Group();
    pivot.position.set(x, CAR.wheelR, z);
    root.add(pivot);
    const w = makeWheel(out);
    pivot.add(w);
    const cal = new THREE.Mesh(caliperGeo, caliperMat);
    cal.position.set(-0.12 * U, 0.08 * U, out * 0.03 * U);
    cal.rotation.z = 0.6;
    pivot.add(cal);
    wheels.push(w);
    if (front) steerPivots.push(pivot);
  }
  const contact = new THREE.Mesh(new THREE.PlaneGeometry(CAR.length * 1.25, CAR.width * 1.5),
    new THREE.MeshBasicMaterial({ map: contactTex, transparent: true, opacity: 0.6, depthWrite: false }));
  contact.rotation.x = -Math.PI / 2; contact.position.y = 0.4;
  root.add(contact);
  scene.add(root);
  return { root, body, wheels, steerPivots, brakeLights, spin: 0, roll: 0, pitch: 0, lastVf: 0, acc: 0 };
}

const carMeshes = new Map();
function syncCarMeshes() {
  for (const car of game.cars) if (!carMeshes.has(car.id)) { const m = makeCarMesh(car.color); retroize(m.root); carMeshes.set(car.id, m); }
}

function updateCarMesh(car, dt) {
  const m = carMeshes.get(car.id);
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  const vf = car.vx * fx + car.vy * fy;
  const k = 1 - Math.exp(-6 * dt);
  const accel = dt > 0 ? (vf - m.lastVf) / dt : 0;
  m.lastVf = vf;
  m.acc += (accel - m.acc) * k;
  // 横 G でロール、前後 G でピッチ
  const latG = car.yaw * vf / G;
  m.roll += (Math.max(-0.06, Math.min(0.06, latG * 0.035)) - m.roll) * k;
  m.pitch += (Math.max(-0.035, Math.min(0.035, m.acc / G * 0.025)) - m.pitch) * k;
  const rough = SURFACES[car.surface].rough * Math.min(1, Math.abs(vf) / (15 * U));
  m.root.position.set(car.x, 0, car.y);
  m.root.rotation.y = -car.angle;
  m.body.rotation.set(m.roll, 0, m.pitch);
  m.body.position.y = rough ? (Math.random() - 0.5) * 0.25 * rough : 0;
  m.spin -= vf * dt / CAR.wheelR;
  for (const w of m.wheels) w.rotation.z = m.spin;
  for (const p of m.steerPivots) p.rotation.y = -car.steer * steerLimit(vf) * 1.2;
  for (const b of m.brakeLights) b.visible = car.input.down && vf > 1;
}

// ---- ブレーキ痕（リングバッファ）----
const SKID_MAX = 6000;
const skidGeo = new THREE.BufferGeometry();
const skidPos = new Float32Array(SKID_MAX * 18);
skidGeo.setAttribute('position', new THREE.BufferAttribute(skidPos, 3));
skidGeo.setDrawRange(0, 0);
const skidMesh = new THREE.Mesh(skidGeo, new THREE.MeshBasicMaterial({
  color: 0x0a0a0a, transparent: true, opacity: 0.45, depthWrite: false, side: THREE.DoubleSide,
  polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2,
}));
skidMesh.frustumCulled = false;
scene.add(skidMesh);
let skidHead = 0, skidCount = 0;
function pushSkidQuad(a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1];
  const len = Math.hypot(dx, dy);
  if (len < 0.01 || len > 5 * U) return;
  const hw = 0.11 * U;
  const nx = (-dy / len) * hw, ny = (dx / len) * hw;
  const y = 0.5;
  skidPos.set([
    a[0] + nx, y, a[1] + ny, b[0] + nx, y, b[1] + ny, a[0] - nx, y, a[1] - ny,
    a[0] - nx, y, a[1] - ny, b[0] + nx, y, b[1] + ny, b[0] - nx, y, b[1] - ny,
  ], skidHead * 18);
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
  const pm = carMeshes.get(p.id);
  if (pm) pm.root.visible = true;
  if (game.state === 'title') {
    game.titleT += dt * 0.12;
    const r = 22 * U;
    camera.position.set(p.x + Math.cos(game.titleT) * r, 7 * U, p.y + Math.sin(game.titleT) * r);
    camera.lookAt(p.x, 0.8 * U, p.y);
    camera.fov = 50; camera.updateProjectionMatrix();
    return;
  }
  // 車の向きと進行方向の中間を向く（ドリフト中に車の横が見える）
  const velA = spd > 3 * U ? Math.atan2(p.vy, p.vx) : p.angle;
  const aimA = p.angle + angleDiff(velA, p.angle) * 0.5;
  game.camAngle += angleDiff(aimA, game.camAngle) * (1 - Math.exp(-5 * dt));
  const ca = game.camAngle, fx = Math.cos(ca), fy = Math.sin(ca);
  const mode = CAM_MODES[game.camMode];
  let dist, height, ahead, lookH, snap = 1 - Math.exp(-12 * dt);
  if (mode === 'chase') { dist = 6.2 * U + spd * 0.004; height = 2.1 * U; ahead = 6 * U; lookH = 1.0 * U; }
  else if (mode === 'far') { dist = 13 * U + spd * 0.008; height = 5 * U; ahead = 8 * U; lookH = 0.5 * U; }
  else if (mode === 'hood') { dist = -0.6 * U; height = 1.15 * U; ahead = 30 * U; lookH = 0.9 * U; snap = 1; }
  else { // top
    camPos.set(p.x + p.vx * 0.25, 70 * U, p.y + p.vy * 0.25 + 1);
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
  // 縁石やグラベルの上では少し揺らす
  const rough = SURFACES[p.surface].rough * Math.min(1, spd / (20 * U));
  if (rough) camera.position.y += (Math.random() - 0.5) * 0.3 * rough;
  const fov = 58 + Math.min(1, spd / (70 * U)) * 12;
  camera.fov += (fov - camera.fov) * (1 - Math.exp(-3 * dt));
  camera.updateProjectionMatrix();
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
  ctx.lineWidth = 5 / sc;
  ctx.strokeStyle = '#ddd';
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

function drawTacho(cx, cy, r, p) {
  // タコメーター（回転数・速度・ギア）
  const maxRpm = 8500;
  const a0 = Math.PI * 0.75, a1 = Math.PI * 2.25;
  ctx.save();
  ctx.fillStyle = 'rgba(0,0,0,.5)';
  ctx.beginPath(); ctx.arc(cx, cy, r + 10, 0, Math.PI * 2); ctx.fill();
  ctx.lineWidth = 6;
  ctx.strokeStyle = 'rgba(255,255,255,.25)';
  ctx.beginPath(); ctx.arc(cx, cy, r, a0, a1); ctx.stroke();
  ctx.strokeStyle = '#e63946';
  ctx.beginPath(); ctx.arc(cx, cy, r, a0 + (a1 - a0) * 7000 / maxRpm, a1); ctx.stroke();
  ctx.fillStyle = 'rgba(255,255,255,.7)';
  ctx.font = '10px "DotGothic16", system-ui, sans-serif';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  for (let k = 0; k <= 8; k++) {
    const ang = a0 + (a1 - a0) * (k * 1000) / maxRpm;
    ctx.fillText(k, cx + Math.cos(ang) * (r - 14), cy + Math.sin(ang) * (r - 14));
  }
  const na = a0 + (a1 - a0) * Math.min(1, p.rpm / maxRpm);
  ctx.strokeStyle = '#ffd23f'; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.cos(na) * (r - 4), cy + Math.sin(na) * (r - 4)); ctx.stroke();
  ctx.fillStyle = '#fff';
  ctx.font = 'bold 30px "DotGothic16", system-ui, sans-serif';
  ctx.fillText(Math.round(p.speed * 0.36), cx, cy + r * 0.45);
  ctx.font = 'bold 10px "DotGothic16", system-ui, sans-serif';
  ctx.fillText('km/h', cx, cy + r * 0.78);
  ctx.font = 'bold 18px "DotGothic16", system-ui, sans-serif';
  ctx.fillStyle = '#ffd23f';
  ctx.fillText(p.gear === 0 ? 'R' : String(p.gear), cx, cy - r * 0.32);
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
  ctx.font = 'bold 34px "DotGothic16", system-ui, sans-serif';
  ctx.fillText(`${rank}/${game.cars.length}`, 24, 20);
  ctx.font = 'bold 18px "DotGothic16", system-ui, sans-serif';
  ctx.fillText(`LAP ${Math.max(1, Math.min(TOTAL_LAPS, p.lap))}/${TOTAL_LAPS}`, 130, 30);
  ctx.font = '16px "DotGothic16", ui-monospace, monospace';
  ctx.fillText(`TIME ${fmt(game.time)}`, 24, 66);
  const cur = p.lapStart != null && !p.finished ? game.time - p.lapStart : null;
  ctx.fillText(`LAP  ${fmt(cur)}`, 24, 86);
  ctx.fillText(`BEST ${fmt(bestLap)}`, 24, 106);

  const isTouch = matchMedia('(pointer: coarse)').matches;
  const r = 62;
  drawTacho(W - r - 26, (isTouch ? H - 110 : H - 20) - r - 10, r, p);
  ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
  ctx.font = '13px "DotGothic16", system-ui, sans-serif';
  ctx.fillStyle = 'rgba(255,255,255,.75)';
  if (!isTouch) ctx.fillText(`C：カメラ　P：画質（${gfxName}）`, 16, H - 16);

  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  if (p.offroad && game.state === 'race') {
    ctx.font = 'bold 20px "DotGothic16", system-ui, sans-serif';
    ctx.fillStyle = '#ffd23f';
    ctx.fillText(p.surface === 'gravel' ? 'グラベル！' : 'コースアウト！', W / 2, H * 0.22);
  }
  if (p.lap === TOTAL_LAPS && p.lapStart != null && game.time - p.lapStart < 2.5 && !p.finished) {
    ctx.font = 'bold 56px "DotGothic16", system-ui, sans-serif';
    ctx.fillStyle = '#ffd23f';
    ctx.strokeStyle = 'rgba(0,0,0,.6)'; ctx.lineWidth = 6;
    ctx.strokeText('FINAL LAP', W / 2, H * 0.3);
    ctx.fillText('FINAL LAP', W / 2, H * 0.3);
  }
  if (game.state === 'countdown' || game.goFlash > 0) {
    ctx.font = 'bold 120px "DotGothic16", system-ui, sans-serif';
    const txt = game.state === 'countdown' ? String(Math.ceil(game.countdown)) : 'GO!';
    ctx.fillStyle = game.state === 'countdown' ? '#fff' : `rgba(255,210,63,${game.goFlash})`;
    ctx.strokeStyle = 'rgba(0,0,0,.6)';
    ctx.lineWidth = 8;
    ctx.strokeText(txt, W / 2, H / 2);
    ctx.fillText(txt, W / 2, H / 2);
  }
  if (p.finished && game.state === 'race') {
    ctx.font = 'bold 80px "DotGothic16", system-ui, sans-serif';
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
  sun.target.position.set(p.x, 0, p.y);
  sun.position.copy(sun.target.position).add(SUN_OFFSET);
  sky.position.copy(camera.position);
  renderer.render(scene, camera);

  ctx.setTransform(HUD_SCALE, 0, 0, HUD_SCALE, 0, 0);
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

retroize(scene);
applyGfx();

// タイトル画面の背景用にグリッドを並べておく
(function preview() {
  startRace(false);
  game.state = 'title';
  document.getElementById('overlay').classList.remove('hidden');
})();
requestAnimationFrame(loop);
