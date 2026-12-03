'use strict';

// =====================================================================
//  単位：1 = 10cm（0.1m）。速度は 単位/秒（1 単位/秒 = 0.36 km/h）
// =====================================================================
const U = 10;                  // 1m あたりの単位数
const G = 9.81 * U;            // 重力加速度
const TOTAL_LAPS = 3;

// ===== コースと時間帯（タイトル画面で選ぶ。選び直すとページを読み込み直して作り直す）=====
// poly は [x, y, 角の半径] の折れ線（m）。角は円弧で丸める
const COURSES = {
  circuit: { name: 'TURBO CIRCUIT', ja: 'サーキット', desc: '山あいの本格サーキット。広い道幅とグラベル', roadHalf: 7.5, railGap: 17, gravel: true, theme: 'circuit' },
  town: { name: 'PORTO VECCHIO', ja: '市街地', desc: '港町の狭い路地。壁が近く、直角コーナーが続く', roadHalf: 5.5, railGap: 3, gravel: false, theme: 'town',
    poly: [[200, 0], [420, 0, 22], [420, 180, 18], [300, 180, 18], [300, 320, 18], [520, 320, 22], [520, 520, 25], [120, 520, 22], [120, 300, 18], [-60, 300, 20], [-60, 60, 30], [0, 0, 25]] },
  city: { name: 'NEO METRO', ja: '都会', desc: '高層ビルの谷間を抜ける広い大通り。長い直線で最高速勝負', roadHalf: 8, railGap: 3.5, gravel: false, theme: 'city',
    poly: [[240, 0], [800, 0, 70], [800, 400, 55], [610, 400, 35], [610, 640, 50], [160, 640, 70], [160, 340, 35], [0, 340, 40], [0, 0, 65]] },
};
const loadSetting = (k, def, ok) => { try { const v = localStorage.getItem(k); return ok(v) ? v : def; } catch (e) { return def; } };
const COURSE_ID = loadSetting('turbo-course', 'circuit', (v) => !!COURSES[v]);
const TIME_OF_DAY = loadSetting('turbo-time', 'day', (v) => v === 'day' || v === 'night');
const NIGHT = TIME_OF_DAY === 'night';
const COURSE = COURSES[COURSE_ID];
const URBAN = COURSE.theme !== 'circuit';

const ROAD_HALF = COURSE.roadHalf * U;          // 道幅の半分
const KERB_W = 1.2 * U;                          // 縁石の幅
const RAIL_OFF = ROAD_HALF + COURSE.railGap * U; // ガードレール（市街地は壁）までの距離（コース中心から）
const GRAVEL_W = 11 * U;                         // グラベル（砂利）ゾーンの幅
const SAMPLE_SPACING = 1 * U;                    // 中心線のサンプル間隔 1m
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

// 折れ線の角を半径 r の円弧で丸め、直線は細かく区切る（スプラインで通しても形が崩れないように）
function filletPath(poly) {
  const n = poly.length, out = [];
  const P = poly.map(([x, y, r]) => ({ x: x * U, y: y * U, r: (r || 0) * U }));
  for (let i = 0; i < n; i++) {
    const a = P[(i - 1 + n) % n], p = P[i], b = P[(i + 1) % n];
    if (!p.r) { out.push([p.x, p.y]); continue; }
    let d1x = p.x - a.x, d1y = p.y - a.y, d2x = b.x - p.x, d2y = b.y - p.y;
    const l1 = Math.hypot(d1x, d1y), l2 = Math.hypot(d2x, d2y);
    d1x /= l1; d1y /= l1; d2x /= l2; d2y /= l2;
    const th = Math.acos(Math.max(-1, Math.min(1, d1x * d2x + d1y * d2y)));
    const cross = Math.sign(d1x * d2y - d1y * d2x) || 1;
    const t = p.r * Math.tan(th / 2);
    const ax = p.x - d1x * t, ay = p.y - d1y * t;
    const cx = ax - d1y * p.r * cross, cy = ay + d1x * p.r * cross;
    const a0 = Math.atan2(ay - cy, ax - cx);
    const steps = Math.max(3, Math.ceil(th * p.r / (4 * U)));
    for (let k = 0; k <= steps; k++) {
      const ang = a0 + cross * th * k / steps;
      out.push([cx + Math.cos(ang) * p.r, cy + Math.sin(ang) * p.r]);
    }
  }
  // 長い直線に中間点を入れる
  const dense = [];
  for (let i = 0; i < out.length; i++) {
    const a = out[i], b = out[(i + 1) % out.length];
    dense.push(a);
    const len = Math.hypot(b[0] - a[0], b[1] - a[1]), k = Math.floor(len / (25 * U));
    for (let j = 1; j < k; j++) dense.push([a[0] + (b[0] - a[0]) * j / k, a[1] + (b[1] - a[1]) * j / k]);
  }
  return dense;
}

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
  if (COURSE.gravel) for (let i = 0; i < N; i++) if (Math.abs(curv[i]) > 1 / (90 * U)) {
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

const track = buildTrack(COURSE.poly ? filletPath(COURSE.poly) : CONTROL_POINTS);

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
const COLORS = ['#d7263d', '#1e5bd8', '#1f9e57', '#f29e1d', '#7a3fb0', '#0fb5c9'];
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
  // 抵抗は主に速度に比例：速いと大きく減速するが、低速からは自力で抜け出せる
  grass: { mu: 0.7, drag: 0.5 * U, dragV: 0.2, rough: 0.4 },    // 最高 約 80km/h
  sidewalk: { mu: 0.85, drag: 0.4 * U, dragV: 0.05, rough: 0.5 }, // 市街地の歩道（段差あり）
  gravel: { mu: 0.6, drag: 1 * U, dragV: 0.35, rough: 1 },      // 最高 約 35km/h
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



// ===== 車種（架空のメーカー・架空の車）=====
// mod は性能（基準に対する倍率）、shape は見た目の形のパラメーター
const CAR_MODELS = [
  { id: 'hayate', maker: 'HAYATE', makerJa: 'ハヤテ', name: 'ZR-4', country: '日本',
    desc: '2 ドアのスポーツクーペ。素直で何でもそつなくこなす基準の 1 台', mod: {},
    shape: {} },
  { id: 'arcadia', maker: 'ARCADIA', makerJa: 'アルカディア', name: 'Furia V12', country: 'イタリア',
    desc: 'ミッドシップのスーパーカー。最高速とグリップは一級品だが、車高が低くコースを外れると弱い。軽いので当たり負けする',
    mod: { power: 1.08, drag: 0.9, grip: 1.02, mass: 0.94, off: 0.75, roughDrag: 0.8 * U, bump: 1.25 },
    shape: { w: 1.95, pf: 2.6, pr: 6, cowlX: 0.3, beltF: 0.8, noseH: 0.45, noseExp: 1.3, beltR: 0.98, tailX: -1.95, tailDrop: 0.08, clear: 0.15,
      cabin: { front: 0.55, roofFront: -0.08, roofRear: -0.75, rear: -1.95, roofH: 1.12 }, frontExp: 1.1, rearExp: 0.9, topW: 0.6 } },
  { id: 'brenner', maker: 'BRENNER', makerJa: 'ブレンナー', name: '380 Touring', country: 'ドイツ',
    desc: '4WD の高性能ツーリングワゴン。パワーがあり安定していて、ぶつかっても負けない。そのぶん重く、ブレーキが弱い',
    mod: { power: 1.18, mass: 1.12, drag: 1.06, grip: 1.04, bump: 0.8, off: 1.05 },
    shape: { len: 2.35, w: 1.82, pf: 4, pr: 7, cowlX: 0.9, beltF: 0.95, noseH: 0.68, noseExp: 2, beltR: 0.98, tailX: -2.1, tailDrop: 0.12, clear: 0.2,
      cabin: { front: 0.85, roofFront: 0.25, roofRear: -1.85, rear: -2.18, roofH: 1.42 }, frontExp: 1.3, rearExp: 2.5, topW: 0.75 } },
  { id: 'kodiak', maker: 'KODIAK', makerJa: 'コディアック', name: 'Rampart 7.0', country: 'アメリカ',
    desc: '長いボンネットのマッスルカー。直線は圧倒的に速いが、重くてコーナーとブレーキが苦手',
    mod: { power: 1.32, mass: 1.2, grip: 0.93, drag: 1.1, bump: 0.75 },
    shape: { len: 2.4, w: 1.92, pf: 6, pr: 8, cowlX: -0.1, beltF: 0.92, noseH: 0.78, noseExp: 2.5, beltR: 0.96, tailX: -1.95, tailDrop: 0.06, clear: 0.2,
      cabin: { front: -0.05, roofFront: -0.55, roofRear: -1.25, rear: -1.95, roofH: 1.3 }, frontExp: 1.2, rearExp: 1.0, topW: 0.68 } },
  { id: 'mossgrove', maker: 'MOSSGROVE', makerJa: 'モスグローブ', name: 'Ridge R', country: 'イギリス',
    desc: 'ラリー生まれのホットハッチ。軽くて芝や砂利でも速いが、パワーは控えめで空気抵抗が大きい',
    mod: { power: 0.88, mass: 0.88, off: 1.5, offDrag: 0.6, grip: 0.98, drag: 1.12 },
    shape: { len: 2.0, w: 1.8, pf: 3.5, pr: 9, cowlX: 0.85, beltF: 0.92, noseH: 0.66, noseExp: 1.8, beltR: 0.98, tailX: -1.85, tailDrop: 0.05, clear: 0.3,
      cabin: { front: 0.85, roofFront: 0.28, roofRear: -1.5, rear: -1.8, roofH: 1.45 }, frontExp: 1.3, rearExp: 3, topW: 0.72 } },
];
const AI_MODELS = ['brenner', 'mossgrove', 'kodiak', 'arcadia', 'hayate'];
const modelById = (id) => CAR_MODELS.find((m) => m.id === id) || CAR_MODELS[0];
let playerModel = (() => { try { return modelById(localStorage.getItem('turbo-model')).id; } catch (e) { return 'hayate'; } })();
function savePlayerModel() { try { localStorage.setItem('turbo-model', playerModel); } catch (e) { /* 無視 */ } }

// ===== カスタマイズ（パーツ）=====
// それぞれ一長一短。数値は基準（ノーマル）に対する倍率
const PARTS = {
  tyre: { label: 'タイヤ', items: [
    { id: 'sport', name: 'スポーツ', desc: 'バランス型。舗装路でも芝でもそこそこ走れる', mod: {} },
    { id: 'hgrip', name: 'ハイグリップ', desc: '舗装路のグリップとブレーキが最強。転がり抵抗が大きく最高速が落ち、芝・砂利ではよく滑る', mod: { grip: 1.1, off: 0.8, tyreDragV: 0.009 } },
    { id: 'rally', name: 'オールテレーン', desc: '芝・砂利でもグイグイ走れる。舗装路のグリップは低め', mod: { grip: 0.93, off: 1.45, offDrag: 0.5, tyreDragV: 0.003 } },
    { id: 'eco', name: 'エコ', desc: '転がり抵抗が小さく、最高速と加速が伸びる。グリップとブレーキは弱い', mod: { grip: 0.88, roll: 0.3, tyreDragV: -0.004 } },
  ] },
  body: { label: 'エアロ', items: [
    { id: 'std', name: 'ストック', desc: '標準のボディ', mod: {} },
    { id: 'wing', name: 'GT ウイング', desc: '高速域ほどダウンフォースでグリップが増える。空気抵抗が増えて最高速が落ちる', mod: { down: 0.24, drag: 1.25, mass: 1.02 } },
    { id: 'carbon', name: 'カーボン軽量化', desc: '軽くて加速・ブレーキ・コーナリングが良くなる。ぶつかると大きく弾かれる', mod: { mass: 0.86, bump: 1.7, grip: 0.97 } },
    { id: 'aero', name: 'ローダウンエアロ', desc: '空気抵抗が少なく最高速が伸びる。車高が低く、縁石・芝・砂利で底を擦って減速する', mod: { drag: 0.8, grip: 1.02, roughDrag: 1.6 * U } },
  ] },
  engine: { label: 'エンジン', items: [
    { id: 'std', name: 'ノーマル直 4', desc: '扱いやすい標準のエンジン', mod: {} },
    { id: 'v8', name: '大排気量 V8', desc: 'どの速度でも力強い。重くてブレーキとコーナリングが鈍る', mod: { power: 1.25, mass: 1.1, cyl: 8 } },
    { id: 'turbo', name: 'ターボ', desc: '踏み続けると最強のパワー。踏んでから効くまで遅れる（ターボラグ）', mod: { turbo: 1, mass: 1.03 } },
    { id: 'na', name: '高回転 NA', desc: '軽くて高速域で伸びる。低速の加速は弱い', mod: { mass: 0.97, low: 0.75, high: 1.13, rev: 1 } },
  ] },
  muffler: { label: 'マフラー', items: [
    { id: 'std', name: 'ノーマル', desc: '静かで標準的', mod: {} },
    { id: 'sport', name: 'スポーツ', desc: '少しパワーアップ。音が大きめ', mod: { power: 1.04, loud: 1.4 } },
    { id: 'straight', name: 'ストレート', desc: '高速域でパワーが出るが、低速トルクが落ちる。爆音とアフターファイア', mod: { low: 0.82, high: 1.1, loud: 2, pops: 1 } },
    { id: 'dual', name: 'デュアル 4 本出し', desc: '全域でパワーアップ。そのぶん重い', mod: { power: 1.07, mass: 1.04, loud: 1.3 } },
  ] },
  paint: { label: 'カラー', items: [ // 見た目だけ
    ...[['red', 'レッド', '#d7263d'], ['blue', 'ブルー', '#1e5bd8'], ['yellow', 'イエロー', '#f2c40f'], ['orange', 'オレンジ', '#f2771d'],
      ['green', 'グリーン', '#1f9e57'], ['purple', 'パープル', '#7a3fb0'], ['pink', 'ピンク', '#e8509a'], ['teal', 'ターコイズ', '#0fb5c9'],
      ['black', 'ブラック', '#1a1c20'], ['gunmetal', 'ガンメタ', '#4a5058'], ['silver', 'シルバー', '#a8adb3'], ['white', 'パールホワイト', '#e9edf0']]
      .map(([id, name, color]) => ({ id, name, desc: '', mod: {}, color })),
  ] },
  wheel: { label: 'ホイール', items: [ // 見た目だけ
    { id: 'spoke10', name: '10 本スポーク', desc: 'シルバーの細い 10 本スポーク', mod: {}, color: '#c9ced3' },
    { id: 'gold6', name: 'ゴールド 6 本', desc: '金色の太い 6 本スポーク', mod: {}, color: '#d4a72c' },
    { id: 'white5', name: 'ホワイト 5 本', desc: 'ラリー風の白い 5 本スポーク', mod: {}, color: '#f2f2f2' },
    { id: 'mesh', name: 'メッシュ', desc: '細いスポークが網目状に並ぶクラシックなデザイン', mod: {}, color: '#d5d9dd' },
    { id: 'deep', name: 'ディープリム', desc: '磨いたリムと黒いスポーク', mod: {}, color: '#1b1d20' },
    { id: 'bronze', name: 'ブロンズ 7 本', desc: 'ブロンズの鍛造 7 本スポーク', mod: {}, color: '#9a6b3a' },
    { id: 'black10', name: 'ブラック 10 本', desc: 'マットブラックの 10 本スポーク', mod: {}, color: '#25282c' },
    { id: 'aero', name: 'エアロカバー', desc: '空力カバー付きのホイール', mod: {}, color: '#5c636b' },
  ] },
  light: { label: 'ライト', items: [ // 見た目だけ（夜のコースで路面を照らす色が変わる）
    { id: 'halogen', name: 'ハロゲン', desc: '暖かみのある電球色', mod: {}, color: 0xffe2a8 },
    { id: 'hid', name: 'HID', desc: '青白くシャープな光', mod: {}, color: 0xdfeaff },
    { id: 'yellow', name: 'イエロー', desc: 'ラリー風の黄色いライト', mod: {}, color: 0xffc72e },
    { id: 'blue', name: 'ブルー', desc: '青いライト', mod: {}, color: 0x4f8cff },
    { id: 'purple', name: 'パープル', desc: '紫のライト', mod: {}, color: 0xb56bff },
    { id: 'green', name: 'グリーン', desc: '緑のライト', mod: {}, color: 0x4dff8a },
  ] },
};
const PART_CATS = Object.keys(PARTS);
const partItem = (cat, id) => PARTS[cat].items.find((i) => i.id === id);
const paintColor = (parts) => (partItem('paint', parts.paint) || PARTS.paint.items[0]).color;
const DEFAULT_PARTS = { tyre: 'sport', body: 'std', engine: 'std', muffler: 'std', paint: 'red', wheel: 'spoke10', light: 'halogen' };
const MUL_KEYS = ['grip', 'off', 'offDrag', 'roll', 'drag', 'mass', 'bump', 'power', 'low', 'high', 'loud'];
function makeTune(parts, modelId = 'hayate') {
  const t = { grip: 1, off: 1, offDrag: 1, roll: 1, drag: 1, mass: 1, bump: 1, power: 1, low: 1, high: 1, loud: 1, tyreDragV: 0, down: 0, roughDrag: 0, turbo: 0, pops: 0, rev: 0, cyl: 4 };
  const mods = [modelById(modelId).mod, ...PART_CATS.map((c) => (PARTS[c].items.find((i) => i.id === parts[c]) || PARTS[c].items[0]).mod)];
  for (const mod of mods) {
    for (const [k, v] of Object.entries(mod)) {
      if (MUL_KEYS.includes(k)) t[k] *= v;
      else if (k === 'tyreDragV' || k === 'down' || k === 'roughDrag') t[k] += v;
      else t[k] = v;
    }
  }
  return t;
}
const BASE_TUNE = makeTune(DEFAULT_PARTS);
function loadParts() {
  try { const p = JSON.parse(localStorage.getItem('turbo-parts')); if (p) return Object.assign({}, DEFAULT_PARTS, p); } catch (e) { /* 無視 */ }
  return { ...DEFAULT_PARTS };
}
let playerParts = loadParts();
function saveParts() { try { localStorage.setItem('turbo-parts', JSON.stringify(playerParts)); } catch (e) { /* 無視 */ } }

function steerLimit(v) { return PHYS.steerMax / (1 + Math.abs(v) / (25 * U)); }

function updateCar(car, dt, raceTime, frozen) {
  const inp = car.input;
  const surf = SURFACES[car.surface];
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  let vf = car.vx * fx + car.vy * fy;
  let vr = car.vx * -fy + car.vy * fx;
  const v = Math.abs(vf);

  if (car.finished && car.isPlayer) { inp.up = false; inp.down = vf > 20; inp.drift = false; }
  // パーツによる性能（AI は標準）
  const tn = car.tune || BASE_TUNE;
  const offSurf = car.surface === 'grass' || car.surface === 'gravel';
  const surfMu = surf.mu * (offSurf ? tn.off : 1);
  const downforce = 1 + tn.down * Math.min(1.5, (v / (50 * U)) ** 2);
  const mu = PHYS.mu * surfMu * tn.grip * downforce * Math.pow(tn.mass, -0.25) * (car.isPlayer ? 1 : (car.muMul || 1));
  // ターボ：踏み続けると過給圧が上がる（ターボラグ）
  if (tn.turbo) car.boost = (car.boost || 0) + ((inp.up && !frozen ? 1 : 0) - (car.boost || 0)) * (1 - Math.exp(-dt / (inp.up ? 2.4 : 0.15)));
  const band = tn.low + (tn.high - tn.low) * Math.min(1, v / (55 * U)); // 低速〜高速のパワーの出方
  const power = PHYS.powerPerMass * (car.isPlayer ? 1 : car.powerMul || 1) * tn.power * band * (tn.turbo ? 0.65 + 0.7 * (car.boost || 0) : 1) / tn.mass;

  // 縦方向：エンジン（出力制限＋トラクション制限）・ブレーキ・抵抗
  let a = 0;
  if (frozen) {
    vf = 0;
  } else if (inp.up) {
    // 復帰直後のペナルティ中はパワーを落とし、PENALTY_KMH 以上は加速しない
    const pen = car.penalty > 0 ? (v * 0.36 < PENALTY_KMH ? 0.45 : 0) : 1;
    if (vf >= -5) a += Math.min(PHYS.tractionAccel * surfMu * tn.grip, power / Math.max(v, 1)) * pen;
    else a += PHYS.brake;
  } else if (inp.down) {
    if (vf > 5) a -= PHYS.brake * Math.min(1, surfMu * 1.05) * Math.min(1.12, tn.grip) / Math.sqrt(tn.mass);
    else if (vf > -PHYS.maxReverse) a -= PHYS.reverseAccel;
  }
  const offK = offSurf ? tn.offDrag : 1;
  const resist = PHYS.dragK * tn.drag / tn.mass * vf * vf + PHYS.rolling * tn.roll + tn.tyreDragV * v
    + ((surf.drag || 0) + (surf.dragV || 0) * v) * offK + (car.surface !== 'asphalt' ? tn.roughDrag : 0);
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
  const muTurn = mu;
  const yawLimit = muTurn * G / Math.max(v, 1);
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
  const latMu = drifting ? PHYS.driftMu * surf.mu : muTurn;
  const latFix = latMu * G * dt;
  vr = Math.abs(vr) <= latFix ? 0 : vr - Math.sign(vr) * latFix;
  if (drifting) vf -= Math.sign(vf) * 1.2 * U * dt;
  car.slip = vr;
  // タイヤの鳴き具合（0〜1）：横滑り・グリップ限界近くの旋回・ドリフト。音に使う
  const gripUse = Math.abs(yaw * vf) / (muTurn * G);
  const onTarmac = car.surface === 'asphalt' || car.surface === 'kerb';
  car.squeal = onTarmac && v > 8 * U && !frozen
    ? Math.min(1, Math.max(0, (Math.abs(vr) - 1.5 * U) / (6 * U), (gripUse - 0.8) / 0.2, drifting ? 0.8 : 0)) : 0;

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
  else car.surface = URBAN ? 'sidewalk' : 'grass';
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
      if (car.isPlayer) sound.bump(Math.min(1, vn / (15 * U)), 'wall');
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
          // 重さで弾かれ方が変わる（カーボンは軽いぶん大きく弾かれる）
          const ta = a.tune || BASE_TUNE, tb = b.tune || BASE_TUNE;
          const imp = -rel * 0.6 / 2, share = 2 / (ta.mass + tb.mass);
          const ia = imp * share * tb.mass * ta.bump, ib = imp * share * ta.mass * tb.bump;
          a.vx -= nx * ia; a.vy -= ny * ia;
          b.vx += nx * ib; b.vy += ny * ib;
          if (a.isPlayer || b.isPlayer) sound.bump(Math.min(1, -rel / (10 * U)), 'car', a.isPlayer ? b : a);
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
        if (car.isPlayer) sound.bump(Math.min(1, -vn / (10 * U)), 'wall');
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
// ===== 効果音（sounds/ の mp3）=====
// http(s) で開いたときは Web Audio で再生（左右の定位つき）。file:// で fetch できないときは <audio> で鳴らす
const SAMPLE_NAMES = ['crash', 'accident', 'race_start', 'rev', 'supercar_pass', 'pass', 'truck_idle', 'idle', 'hatch', 'stop', 'sharp_turn',
  'blinker', 'engine_start1', 'engine_start2', 'engine_stop', 'gear', 'horn', 'door_close', 'door_open', 'brake', 'rocket_start', 'interior',
  'skid1', 'skid2', 'unlock'];
const samples = {
  buf: {}, el: {},
  load(ctx) {
    if (this.loaded) return;
    this.loaded = true;
    for (const n of SAMPLE_NAMES) {
      const url = `sounds/${n}.mp3`;
      (location.protocol === 'file:' ? Promise.reject() : fetch(url)).then((r) => { if (!r.ok) throw new Error(); return r.arrayBuffer(); })
        .then((b) => ctx.decodeAudioData(b)).then((buf) => { this.buf[n] = buf; })
        .catch(() => { const a = new Audio(url); a.preload = 'auto'; this.el[n] = a; });
    }
  },
  // 鳴らす。戻り値の stop(フェード秒) と vol(音量) で後から操作できる
  play(n, { vol = 1, pan = 0, rate = 1, loop = false, offset = 0, dur } = {}) {
    const ctx = sound.ctx;
    if (!ctx) return null;
    const none = { stop() {}, vol() {} };
    if (this.buf[n]) {
      const src = ctx.createBufferSource(), g = ctx.createGain();
      src.buffer = this.buf[n]; src.loop = loop; src.playbackRate.value = rate;
      g.gain.value = vol;
      let out = g;
      if (ctx.createStereoPanner && pan) { const pn = ctx.createStereoPanner(); pn.pan.value = pan; g.connect(pn); out = pn; }
      src.connect(g); out.connect(sound.sfx);
      const t = ctx.currentTime;
      src.start(t, offset);
      if (dur) { g.gain.setValueAtTime(vol, t + dur - 0.15); g.gain.linearRampToValueAtTime(0, t + dur); src.stop(t + dur + 0.05); }
      return {
        stop(fade = 0.1) { const t = ctx.currentTime; g.gain.cancelScheduledValues(t); g.gain.setValueAtTime(g.gain.value, t); g.gain.linearRampToValueAtTime(0, t + fade); try { src.stop(t + fade + 0.05); } catch (e) { /* 停止済み */ } },
        vol(v) { g.gain.setTargetAtTime(v, ctx.currentTime, 0.1); },
      };
    }
    if (this.el[n]) {
      const a = this.el[n].cloneNode();
      const set = (v) => { a.volume = Math.max(0, Math.min(1, v * 0.8)); };
      set(vol); a.loop = loop; a.playbackRate = rate; a.currentTime = offset;
      a.play().catch(() => {});
      let timer = dur ? setTimeout(() => a.pause(), dur * 1000) : null;
      return {
        stop(fade = 0.1) {
          clearTimeout(timer);
          const v0 = a.volume, t0 = performance.now();
          const step = () => { const k = (performance.now() - t0) / (fade * 1000); if (k >= 1) { a.pause(); return; } a.volume = v0 * (1 - k); requestAnimationFrame(step); };
          step();
        },
        vol: set,
      };
    }
    return none;
  },
};

// 最初に画面を触った・キーを押した時点で音を準備して、効果音を先に読み込んでおく
// （スタートを押してから読み込むと、最初のレースのエンジン始動音などが間に合わない）
for (const ev of ['pointerdown', 'keydown', 'touchstart']) addEventListener(ev, function unlock() {
  if (!sound.ctx) sound.init();
  if (sound.ctx && sound.ctx.state === 'suspended') sound.ctx.resume();
  if (sound.ctx && sound.ctx.state === 'running') for (const e of ['pointerdown', 'keydown', 'touchstart']) removeEventListener(e, unlock, true);
}, true);
const sound = {
  ctx: null,
  bgmOn: (() => { try { return localStorage.getItem('turbo-bgm') !== 'off'; } catch (e) { return true; } })(),
  init() {
    try {
      const ctx = this.ctx = new (window.AudioContext || window.webkitAudioContext)();
      // 全体：コンプレッサーで音割れを防ぐ
      const comp = ctx.createDynamicsCompressor();
      comp.threshold.value = -14; comp.ratio.value = 4;
      comp.connect(ctx.destination);
      this.sfx = ctx.createGain(); this.sfx.gain.value = 1; this.sfx.connect(comp);
      this.bgmBus = ctx.createGain(); this.bgmBus.gain.value = this.bgmOn ? 0.55 : 0; this.bgmBus.connect(comp);

      // ノイズ（スキール音・ドラムで共用）
      const buf = ctx.createBuffer(1, ctx.sampleRate, ctx.sampleRate);
      const d = buf.getChannelData(0);
      for (let i = 0; i < d.length; i++) d[i] = Math.random() * 2 - 1;
      this.noiseBuf = buf;

      // エンジン音：車ごとに 1 つ（ほかの車は距離で音量、左右の位置でパン、ドップラー効果つき）
      this.voices = new Map();

      // タイヤのスキール音「キキーッ」：揺れる高い音＋帯域ノイズ
      this.squeal = ctx.createGain(); this.squeal.gain.value = 0;
      const sqTone = ctx.createOscillator(); sqTone.type = 'triangle'; sqTone.frequency.value = 1150;
      const vib = ctx.createOscillator(); vib.frequency.value = 9;
      const vibAmt = ctx.createGain(); vibAmt.gain.value = 60;
      vib.connect(vibAmt).connect(sqTone.frequency);
      const toneG = ctx.createGain(); toneG.gain.value = 0.5;
      sqTone.connect(toneG).connect(this.squeal);
      const noise = ctx.createBufferSource(); noise.buffer = buf; noise.loop = true;
      const bp = ctx.createBiquadFilter(); bp.type = 'bandpass'; bp.frequency.value = 2300; bp.Q.value = 5;
      noise.connect(bp).connect(this.squeal);
      this.sqTone = sqTone;
      this.squeal.connect(this.sfx);
      sqTone.start(); vib.start(); noise.start();
      samples.load(ctx);
    } catch (e) { this.ctx = null; }
  },
  voice(car) {
    let v = this.voices.get(car.id);
    if (v) return v;
    const ctx = this.ctx;
    v = {};
    v.o1 = ctx.createOscillator(); v.o1.type = 'sawtooth';
    v.o2 = ctx.createOscillator(); v.o2.type = 'square';
    const g2 = ctx.createGain(); g2.gain.value = 0.35;
    v.lp = ctx.createBiquadFilter(); v.lp.type = 'lowpass'; v.lp.frequency.value = 1000; v.lp.Q.value = 2;
    v.gain = ctx.createGain(); v.gain.gain.value = 0;
    v.pan = ctx.createStereoPanner ? ctx.createStereoPanner() : null;
    v.o1.connect(v.lp); v.o2.connect(g2).connect(v.lp);
    v.lp.connect(v.gain);
    if (v.pan) v.gain.connect(v.pan).connect(this.sfx); else v.gain.connect(this.sfx);
    v.o1.start(); v.o2.start();
    this.voices.set(car.id, v);
    return v;
  },
  // 毎フレーム：自分の車と、ほかの車のエンジン音・スキール音
  update(player, cars, dt = 1 / 60) {
    if (!this.ctx) return;
    const t = this.ctx.currentTime;
    this.partsFx(player, dt);
    const ra = player.angle, rx = -Math.sin(ra), ry = Math.cos(ra);
    const C = 343 * U; // 音速
    for (const car of cars) {
      const v = this.voice(car);
      const tn = car.tune || BASE_TUNE;
      let f = car.rpm / 60 * tn.cyl / 2; // 4 ストローク：回転数 × 気筒数 / 2 が点火周波数
      let gain, pan = 0, cut = (600 + car.rpm * 0.25 + (car.input.up ? 600 : 0)) * (tn.rev ? 1.3 : 1) * (tn.cyl === 8 ? 0.7 : 1) + (tn.pops ? 500 : 0);
      if (car === player) {
        gain = (car.input.up ? 0.07 : 0.04) * Math.min(1.8, tn.loud);
      } else {
        const dx = car.x - player.x, dy = car.y - player.y;
        const dist = Math.hypot(dx, dy) || 1;
        gain = (car.input.up ? 0.06 : 0.035) / (1 + (dist / (12 * U)) ** 2);
        pan = Math.max(-0.9, Math.min(0.9, (dx * rx + dy * ry) / dist));
        const away = ((car.vx - player.vx) * dx + (car.vy - player.vy) * dy) / dist;
        f *= C / (C + Math.max(-0.5 * C, Math.min(0.5 * C, away)));
        cut *= 0.7; // 遠くの音はこもる
      }
      v.o1.frequency.setTargetAtTime(f, t, 0.03);
      v.o2.frequency.setTargetAtTime(f * 0.5, t, 0.03);
      v.lp.frequency.setTargetAtTime(cut, t, 0.05);
      v.gain.gain.setTargetAtTime(gain, t, 0.08);
      if (v.pan) v.pan.pan.setTargetAtTime(pan, t, 0.05);
    }
    // スキール音：自分の車＋近くの車
    let sq = player.squeal || 0;
    for (const car of cars) {
      if (car === player || !car.squeal) continue;
      const dist = Math.hypot(car.x - player.x, car.y - player.y);
      sq = Math.max(sq, car.squeal / (1 + (dist / (10 * U)) ** 2));
    }
    this.squeal.gain.setTargetAtTime(sq * 0.09, t, sq > 0 ? 0.03 : 0.08);
    this.sqTone.frequency.setTargetAtTime(1000 + sq * 350, t, 0.1);
  },
  // パーツに応じた音：ターボのヒューン／ブローオフ、ストレートマフラーのアフターファイア
  partsFx(p, dt) {
    const ctx = this.ctx, t = ctx.currentTime, tn = p.tune || BASE_TUNE;
    if (!this.whistle) {
      this.whistle = ctx.createOscillator(); this.whistle.type = 'sine';
      this.whistleG = ctx.createGain(); this.whistleG.gain.value = 0;
      this.whistle.connect(this.whistleG).connect(this.sfx); this.whistle.start();
    }
    const boost = tn.turbo ? (p.boost || 0) : 0;
    this.whistleG.gain.setTargetAtTime(boost * 0.012 * Math.min(1, p.rpm / 5000), t, 0.05);
    this.whistle.frequency.setTargetAtTime(1800 + boost * 2600 + p.rpm * 0.15, t, 0.05);
    const up = p.input.up;
    if (tn.turbo && this.prevUp && !up && (this.prevBoost || 0) > 0.5) this.burst(t, 'highpass', 2500, 0.08, 0.35); // プシュー
    if (tn.pops && !up && p.rpm > 4200 && Math.random() < dt * 9) {               // パンパン
      this.burst(t, 'lowpass', 900, 0.22, 0.06);
      this.beep(55 + Math.random() * 30, 0.06, 0.12);
    }
    this.prevUp = up; this.prevBoost = boost;
  },
  burst(t, type, freq, vol, dur) {
    const n = this.ctx.createBufferSource(), f = this.ctx.createBiquadFilter(), g = this.ctx.createGain();
    n.buffer = this.noiseBuf; f.type = type; f.frequency.value = freq;
    g.gain.setValueAtTime(vol, t); g.gain.exponentialRampToValueAtTime(0.001, t + dur);
    n.connect(f).connect(g).connect(this.sfx);
    n.start(t, Math.random() * 0.5); n.stop(t + dur + 0.02);
  },
  beep(freq, dur = 0.15, vol = 0.08, when = 0) {
    if (!this.ctx) return;
    const t = this.ctx.currentTime + when;
    const o = this.ctx.createOscillator(), g = this.ctx.createGain();
    o.frequency.value = freq; o.type = 'square';
    g.gain.setValueAtTime(vol, t);
    g.gain.exponentialRampToValueAtTime(0.001, t + dur);
    o.connect(g).connect(this.sfx);
    o.start(t); o.stop(t + dur);
  },
  // 1 周ごとの「ピッ」（ベストラップ更新なら「ピピッ」）
  lap(best) {
    this.beep(1760, 0.14, 0.09);
    if (best) this.beep(2349, 0.2, 0.09, 0.12);
  },
  // ぶつかった音：壁は「自動車事故」、車どうしは「カークラッシュ」。弱い当たりは小さく短く
  bump(v, kind = 'wall', other = null) {
    if (!this.ctx || v < 0.12) return;
    const t = this.ctx.currentTime;
    if (t - (this.lastBump || 0) < 0.35) return;
    this.lastBump = t;
    if (v > 0.55 && kind === 'wall') samples.play('accident', { vol: 0.5 + 0.4 * v, offset: 0.05 });
    else samples.play('crash', { vol: 0.25 + 0.6 * v, rate: 1.1 - 0.2 * v, dur: v > 0.4 ? undefined : 0.6 });
    // ぶつけられた AI はクラクションで怒る
    if (other && v > 0.3 && Math.random() < 0.6) setTimeout(() => samples.play('horn', { vol: 0.45, pan: other.pan || 0, rate: 0.9 + Math.random() * 0.25 }), 350);
  },
  // 1 回だけ鳴らす（cool 秒は同じ音を鳴らさない）
  once(key, cool, n, opt) {
    if (!this.ctx) return null;
    const t = this.ctx.currentTime;
    this.cool = this.cool || {};
    if (t < (this.cool[key] || 0)) return null;
    this.cool[key] = t + cool;
    return samples.play(n, opt);
  },
  // 走行中の効果音：ギアチェンジ・ブレーキ・急カーブ・ほかの車の通過・車内の音
  driveFx(p, cars, dt) {
    if (!this.ctx) return;
    const kmh = Math.hypot(p.vx, p.vy) * 0.36;
    const fx = Math.cos(p.angle), fy = Math.sin(p.angle);
    const vf = p.vx * fx + p.vy * fy;
    if (game.state === 'race') {
      if (p.gear > (this.prevGear || 1) && p.gear > 1 && p.input.up) samples.play('gear', { vol: 0.35 });
      const braking = p.input.down && vf > 5 * U;
      if (braking && !this.braking) {
        if (kmh > 90) this.skid = this.once('skid', 1.5, Math.random() < 0.5 ? 'skid1' : 'skid2', { vol: 0.25 + 0.3 * Math.min(1, (kmh - 90) / 100) });
        else if (kmh > 30) this.once('brake', 1, 'brake', { vol: 0.4 });
      }
      if (!braking && this.braking && this.skid) { this.skid.stop(0.15); this.skid = null; }
      this.braking = braking;
      if ((p.squeal || 0) > 0.7 && kmh > 90) this.once('turn', 10, 'sharp_turn', { vol: 0.3, dur: 4 });
      // 横を抜いた・抜かれた：前後が入れ替わった瞬間に近ければ通過音
      for (const c of cars) {
        if (c === p) continue;
        const dx = c.x - p.x, dy = c.y - p.y;
        const ahead = dx * fx + dy * fy, side = -dx * fy + dy * fx;
        const sign = Math.sign(ahead);
        if (c.passSign && sign !== c.passSign && Math.abs(side) < 7 * U && Math.abs(ahead) < 6 * U) {
          const rel = Math.abs((c.vx - p.vx) * fx + (c.vy - p.vy) * fy) * 0.36;
          if (rel > 12) this.once('pass', 1.2, Math.random() < 0.5 ? 'pass' : 'supercar_pass', { vol: Math.min(0.7, 0.25 + rel / 80), pan: Math.max(-0.8, Math.min(0.8, side / (5 * U))), dur: 3 });
        }
        c.passSign = sign;
        c.pan = Math.max(-0.8, Math.min(0.8, side / (8 * U)));
      }
    }
    this.prevGear = p.gear;
    // 運転席カメラでは車内の音を小さく流す
    const inside = CAM_MODES[game.camMode] === 'hood' && (game.state === 'race' || game.state === 'countdown');
    if (inside && !this.interior) this.interior = samples.play('interior', { vol: 0.35, loop: true });
    if (!inside && this.interior) { this.interior.stop(0.3); this.interior = null; }
  },
  // レースの区切りの音
  raceStart() {
    this.stopLoops();
    this.ignition = samples.play(Math.random() < 0.5 ? 'engine_start1' : 'engine_start2', { vol: 0.7 });
  },
  raceGo(rocket) {
    if (this.ignition) { this.ignition.stop(0.6); this.ignition = null; }
    this.crowd = samples.play('race_start', { vol: 0.55 });
    if (this.crowd) setTimeout(() => { if (this.crowd) { this.crowd.stop(2.5); this.crowd = null; } }, 6000);
    if (rocket) samples.play('rocket_start', { vol: 0.6 });
  },
  raceEnd() {
    this.stopLoops();
    samples.play('stop', { vol: 0.6 });
    setTimeout(() => samples.play('engine_stop', { vol: 0.6 }), 1800);
  },
  stopLoops() {
    for (const k of ['ignition', 'crowd', 'interior', 'skid']) if (this[k]) { this[k].stop(0.3); this[k] = null; }
  },
  mute() {
    if (!this.ctx) return;
    const t = this.ctx.currentTime;
    for (const v of this.voices.values()) v.gain.gain.setTargetAtTime(0, t, 0.1);
    this.squeal.gain.setTargetAtTime(0, t, 0.05);
    if (this.whistleG) this.whistleG.gain.setTargetAtTime(0, t, 0.05);
    this.stopLoops();
  },
  toggleBgm() {
    this.bgmOn = !this.bgmOn;
    try { localStorage.setItem('turbo-bgm', this.bgmOn ? 'on' : 'off'); } catch (e) { /* 無視 */ }
    if (this.ctx) this.bgmBus.gain.setTargetAtTime(this.bgmOn ? 0.55 : 0, this.ctx.currentTime, 0.1);
    updateBgmButton();
  },

  // ===== BGM：オリジナルのユーロビート風（155BPM・Am）をその場で合成 =====
  // レース開始（GO!）で頭から再生する
  // track：'race'（ユーロビート）または 'garage'（ガレージのファンキーなラウンジ曲）
  startBgm(track = 'race') {
    if (!this.ctx) return;
    const ctx = this.ctx;
    const song = track === 'garage' ? GARAGE_BGM : BGM;
    if (!this.echo) {
      // リード・アルペジオ用の付点 8 分ディレイ
      this.echo = ctx.createDelay(1);
      this.echo.delayTime.value = 60 / BGM.bpm * 0.75;
      const fb = ctx.createGain(); fb.gain.value = 0.3;
      const wet = ctx.createGain(); wet.gain.value = 0.35;
      this.echo.connect(fb).connect(this.echo);
      this.echo.connect(wet).connect(this.bgmBus);
    }
    this.echo.delayTime.setValueAtTime(60 / song.bpm * 0.75, ctx.currentTime);
    this.stopBgm();
    this.track = track;
    this.step = 0;
    this.nextTime = ctx.currentTime + 0.03;
    const tick = () => {
      // 0.12 秒先までの 16 分音符を予約する
      while (this.nextTime < ctx.currentTime + 0.12) {
        if (track === 'garage') this.playGarageStep(this.step, this.nextTime); else this.playStep(this.step, this.nextTime);
        this.nextTime += 60 / song.bpm / 4; this.step++;
      }
    };
    tick();
    this.bgmTimer = setInterval(tick, 25);
  },
  stopBgm() {
    if (this.bgmTimer) { clearInterval(this.bgmTimer); this.bgmTimer = null; }
  },
  playStep(step, t) {
    const s = step % 16, bar = Math.floor(step / 16) % 16;
    const section = bar < 8 ? 'A' : 'B';
    const ch = BGM.chords[BGM.prog[bar % 8]];
    const sp = 60 / BGM.bpm / 4;
    // ドラム：4 つ打ちのキック、裏のオープンハイハット、2・4 拍のスネア
    if (s % 4 === 0) this.kick(t);
    if (s % 4 === 2) this.hat(t, 0.12, 0.16);
    else this.hat(t, 0.025, 0.05);
    if (s === 4 || s === 12) this.snare(t);
    if (bar % 8 === 7 && s >= 12) this.snare(t, 0.5); // 8 小節ごとのフィル
    // ベース：オクターブを行き来する 8 分
    if (s % 2 === 0) this.synth(t, ch.root + (s % 4 === 2 ? 12 : 0), sp * 1.7, 'sawtooth', 0.22, 700, false);
    // アルペジオ（16 分）
    const arp = [ch.notes[0] + 12, ch.notes[1] + 12, ch.notes[2] + 12, ch.notes[0] + 24];
    this.synth(t, arp[s % 4], sp * 0.8, 'square', section === 'A' ? 0.045 : 0.025, 3200, true);
    if (section === 'A') {
      // シンコペーションのコード・スタブ
      if ([0, 3, 6, 10, 12].includes(s)) for (const n of ch.notes) { this.synth(t, n, sp * 1.5, 'sawtooth', 0.035, 2600, false, 8); this.synth(t, n, sp * 1.5, 'sawtooth', 0.035, 2600, false, -8); }
    } else if (s % 2 === 0) {
      // リードのメロディ（8 分単位。0 = 前の音を伸ばす、-1 = 休み）
      const mel = BGM.melody[bar % 8], i = s / 2, n = mel[i];
      if (n > 0) {
        let len = 1;
        while (i + len < 8 && mel[i + len] === 0) len++;
        this.synth(t, n, sp * 2 * len * 0.92, 'sawtooth', 0.07, 3800, true, 6);
        this.synth(t, n, sp * 2 * len * 0.92, 'square', 0.05, 3800, true, -6);
      }
    }
  },
  // ガレージの曲：108BPM のシャッフル。エレピのコード、跳ねるベース、ビブラフォン風のメロディ
  playGarageStep(step, t) {
    const G = GARAGE_BGM;
    const s = step % 16, bar = Math.floor(step / 16) % 16;
    const ch = G.chords[G.prog[bar % 4]];
    const sp = 60 / G.bpm / 4;
    const sw = s % 4 === 2 ? sp * 0.33 : 0; // 裏拍を後ろにずらしてシャッフルにする
    const tt = t + sw;
    // ドラム：軽いキック、2・4 拍の柔らかいスネア、跳ねるハイハット
    if (s === 0 || s === 8 || (s === 10 && bar % 2)) this.kick(tt);
    if (s === 4 || s === 12) this.snare(tt, 0.4);
    if (s % 2 === 0) this.hat(tt, s % 4 === 2 ? 0.05 : 0.025, s % 4 === 2 ? 0.07 : 0.04);
    // ベース
    const b = G.bass[s];
    if (b != null) this.synth(tt, ch.root + b, sp * (b === 12 ? 0.8 : 1.6), 'triangle', 0.32, 900, false);
    // エレピのコード
    const hit = G.comp[s];
    if (hit) for (const n of ch.notes) { this.synth(tt, n, sp * hit, 'triangle', 0.03, 2000, false, 5); this.synth(tt, n + 12, sp * hit, 'sine', 0.012, 3000, false, -5); }
    // メロディ（後半 8 小節）
    if (bar >= 8 && s % 2 === 0) {
      const mel = G.melody[bar - 8], i = s / 2, n = mel[i];
      if (n > 0) {
        let len = 1;
        while (i + len < 8 && mel[i + len] === 0) len++;
        this.synth(tt, n, sp * 2 * len * 0.9, 'sine', 0.08, 4000, true);
        this.synth(tt, n + 12, sp * 0.8, 'triangle', 0.02, 5000, true); // 叩いた瞬間のきらっとした音
      }
    }
  },
  synth(t, midi, dur, type, vol, cutoff, echo, detune = 0) {
    const ctx = this.ctx;
    const o = ctx.createOscillator(); o.type = type;
    o.frequency.value = 440 * Math.pow(2, (midi - 69) / 12); o.detune.value = detune;
    const f = ctx.createBiquadFilter(); f.type = 'lowpass'; f.frequency.value = cutoff; f.Q.value = 3;
    const g = ctx.createGain();
    g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(vol, t + 0.005);
    g.gain.setTargetAtTime(vol * 0.6, t + 0.01, dur * 0.4);
    g.gain.setTargetAtTime(0, t + dur, 0.03);
    o.connect(f).connect(g).connect(this.bgmBus);
    if (echo) g.connect(this.echo);
    o.start(t); o.stop(t + dur + 0.2);
  },
  kick(t) {
    const ctx = this.ctx, o = ctx.createOscillator(), g = ctx.createGain();
    o.frequency.setValueAtTime(160, t); o.frequency.exponentialRampToValueAtTime(42, t + 0.12);
    g.gain.setValueAtTime(0.55, t); g.gain.exponentialRampToValueAtTime(0.001, t + 0.28);
    o.connect(g).connect(this.bgmBus); o.start(t); o.stop(t + 0.3);
  },
  noiseHit(t, type, freq, vol, dur) {
    const ctx = this.ctx, n = ctx.createBufferSource(), f = ctx.createBiquadFilter(), g = ctx.createGain();
    n.buffer = this.noiseBuf; f.type = type; f.frequency.value = freq;
    g.gain.setValueAtTime(vol, t); g.gain.exponentialRampToValueAtTime(0.001, t + dur);
    n.connect(f).connect(g).connect(this.bgmBus);
    n.start(t, Math.random() * 0.5); n.stop(t + dur + 0.02);
  },
  hat(t, dur, vol) { this.noiseHit(t, 'highpass', 7500, vol, dur); },
  snare(t, k = 1) {
    this.noiseHit(t, 'bandpass', 1900, 0.3 * k, 0.16);
    const o = this.ctx.createOscillator(), g = this.ctx.createGain();
    o.type = 'triangle'; o.frequency.setValueAtTime(220, t); o.frequency.exponentialRampToValueAtTime(140, t + 0.08);
    g.gain.setValueAtTime(0.18 * k, t); g.gain.exponentialRampToValueAtTime(0.001, t + 0.1);
    o.connect(g).connect(this.bgmBus); o.start(t); o.stop(t + 0.12);
  },
};
// BGM の譜面（オリジナル）。コード進行 F - G - Em - Am - F - G - Am - Am
const BGM = {
  bpm: 155,
  chords: {
    F: { root: 29, notes: [53, 57, 60] },
    G: { root: 31, notes: [55, 59, 62] },
    Em: { root: 28, notes: [52, 55, 59] },
    Am: { root: 33, notes: [57, 60, 64] },
  },
  prog: ['F', 'G', 'Em', 'Am', 'F', 'G', 'Am', 'Am'],
  melody: [
    [72, 0, 72, 74, 76, 0, 74, 72],
    [74, 0, 74, 76, 79, 0, 76, 74],
    [76, 0, 79, 0, 83, 0, 81, 79],
    [81, 0, 0, 0, 76, 0, 72, 0],
    [77, 0, 76, 77, 81, 0, 79, 77],
    [79, 0, 77, 79, 83, 0, 81, 79],
    [84, 0, 83, 81, 76, 0, 79, 81],
    [81, 0, 0, 0, 0, 0, -1, -1],
  ],
};
// ガレージの曲（オリジナル）。Dm9 - G13 - Cmaj9 - A7 の繰り返し
const GARAGE_BGM = {
  bpm: 108,
  chords: {
    Dm9: { root: 38, notes: [53, 57, 60, 64] },
    G13: { root: 43, notes: [53, 57, 59, 64] },
    Cmaj9: { root: 36, notes: [52, 55, 59, 62] },
    A7: { root: 45, notes: [55, 61, 65] },
  },
  prog: ['Dm9', 'G13', 'Cmaj9', 'A7'],
  bass: { 0: 0, 3: 12, 6: 0, 8: 7, 10: 12, 11: 10, 14: 7 }, // 16 分の位置 → ルートからの半音
  comp: { 0: 3, 6: 1, 10: 1.5 },                               // エレピを鳴らす位置 → 長さ（16 分いくつ分）
  melody: [
    [-1, -1, 69, 72, 76, 0, 74, 72],
    [71, 0, 0, 0, -1, 67, 69, 71],
    [72, 0, 76, 0, 79, 0, 76, 74],
    [73, 0, 0, 0, 76, 0, 73, -1],
    [-1, 77, 0, 76, 74, 0, 72, 69],
    [71, 0, 74, 0, 77, 0, 76, 74],
    [76, 0, 0, 0, 79, 0, 83, 0],
    [81, 0, 0, 0, -1, -1, -1, -1],
  ],
};
function updateBgmButton() {
  const b = document.getElementById('bgm');
  if (b) b.textContent = sound.bgmOn ? '♪ BGM ON' : '♪ BGM OFF';
}

// ===== 入力 =====
const keys = { up: false, down: false, left: false, right: false, drift: false };
const KEYMAP = {
  ArrowUp: 'up', KeyW: 'up', ArrowDown: 'down', KeyS: 'down',
  ArrowLeft: 'left', KeyA: 'left', ArrowRight: 'right', KeyD: 'right', Space: 'drift',
};
addEventListener('keydown', (e) => {
  if (KEYMAP[e.code]) { keys[KEYMAP[e.code]] = true; e.preventDefault(); }
  if (e.code === 'KeyM') sound.toggleBgm();
  if (garage.open) return;
  if (e.code === 'KeyR' && game.state !== 'title') startRace();
  if (e.code === 'KeyH' && !e.repeat) { if (!sound.ctx) sound.init(); samples.play('horn', { vol: 0.6 }); }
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

const BEST_KEY = `turbo-best-lap-v2-${COURSE_ID}`;
function loadBest() { try { return parseFloat(localStorage.getItem(BEST_KEY)) || null; } catch (e) { return null; } }
function saveBest(t) { try { localStorage.setItem(BEST_KEY, String(t)); } catch (e) { /* 保存できない環境では無視 */ } }
let bestLap = loadBest();

const GRID = Array.from({ length: 6 }, (_, i) => ({ back: 6 + i * 8, lat: (i % 2 ? 1 : -1) * 3.2 * U }));

function startRace(byUser = true) {
  if (byUser && !sound.ctx) sound.init();
  if (sound.ctx && sound.ctx.state === 'suspended') sound.ctx.resume();
  sound.stopBgm(); // BGM はカウントダウンが終わってから
  sound.raceStart(); // エンジンをかける音
  clearSkids();
  game.lapPopup = null;
  aiProfile = aiProfile || track.speedProfile(PHYS.mu * 0.97, PHYS.brake * 0.8, 72 * U);
  const N = track.N;
  game.cars = [];
  // 実際のスターティンググリッドのように左右交互・8m 間隔で並べる（プレイヤーは最後尾）
  const order = [1, 2, 3, 4, 5, 0];
  order.forEach((id, i) => {
    const car = new Car(id, id === 0, N - GRID[i].back, GRID[i].lat);
    car.homeLane = (i % 3 - 1) * 1.5 * U;
    // AI は見た目だけ車種を変える（性能は共通）
    if (id !== 0) car.model = AI_MODELS[(id - 1) % AI_MODELS.length];
    game.cars.push(car);
  });
  game.player = game.cars.find((c) => c.isPlayer);
  game.player.parts = { ...playerParts };
  game.player.color = paintColor(playerParts);
  game.player.model = playerModel;
  game.player.tune = makeTune(playerParts, playerModel);
  game.player.body = playerBody;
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
  sound.raceEnd();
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
document.getElementById('bgm').addEventListener('click', (e) => { sound.toggleBgm(); e.currentTarget.blur(); });
updateBgmButton();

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
// コースアウトが続いたら、その地点のコース上へ自動で戻す
const RESPAWN_DELAY = 5;   // コースアウトしてから自動でコースに戻るまで（秒）
const RESPAWN_PENALTY = 3; // 戻ったあとの低速走行（秒）
const PENALTY_KMH = 60;    // 低速走行中の最高速度
function respawnOnTrack(car) {
  const i = car.idx, p = track.pts[i], a = track.tangents[i];
  const rx = -Math.sin(a), ry = Math.cos(a);
  const side = Math.sign(car.lat) || 1;
  // 出た側の路肩から順に、ほかの車と重ならない位置を探す
  let lat = side * ROAD_HALF * 0.55;
  for (const cand of [0.55, 0, -0.55].map((k) => side * ROAD_HALF * k)) {
    const x = p[0] + rx * cand, y = p[1] + ry * cand;
    if (game.cars.every((o) => o === car || Math.hypot(o.x - x, o.y - y) > CAR.length * 1.6)) { lat = cand; break; }
  }
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  const v = Math.max(0, Math.min(car.vx * fx + car.vy * fy, 40 / 3.6 * U)); // 復帰後は最大 40km/h
  car.x = p[0] + rx * lat; car.y = p[1] + ry * lat;
  car.angle = a;
  car.vx = Math.cos(a) * v; car.vy = Math.sin(a) * v;
  car.steer = 0; car.yaw = 0; car.slip = 0; car.lat = lat;
  car.surface = 'asphalt'; car.offroad = false; car.offTime = 0;
  car.lastSkid = null;
  car.respawnFlash = 1;
  car.penalty = RESPAWN_PENALTY;
  if (car.isPlayer) game.camSnap = true;
}

function update(dt) {
  if (game.state === 'countdown') {
    game.countdown -= dt;
    const n = Math.ceil(game.countdown);
    if (n < game.lastBeep) { game.lastBeep = n; sound.beep(n > 0 ? 440 : 880, n > 0 ? 0.15 : 0.4); }
    if (game.countdown <= 0) { game.state = 'race'; game.goFlash = 1; sound.startBgm(); sound.raceGo(keys.up); }
  }
  const racing = game.state === 'race' || game.state === 'result';
  if (racing) game.time += dt;

  const p = game.player;
  for (const car of game.cars) {
    if (car.isPlayer) Object.assign(car.input, keys, { steer: 0 });
    else if (racing) updateAI(car, dt, p);
    else Object.assign(car.input, { up: false, down: false, steer: 0 });
    // スタート前は車を止めておく（アクセルで空ぶかしだけできる）
    const laps = car.lapTimes.length;
    updateCar(car, dt, game.time, !racing);
    if (car.isPlayer && car.lapTimes.length > laps) {
      const t = car.lapTimes[car.lapTimes.length - 1];
      const best = t <= Math.min(...car.lapTimes);
      game.lapPopup = { time: t, best, num: car.lapTimes.length, life: 3 };
      sound.lap(best);
    }
  }
  collideCars(game.cars);
  for (const car of game.cars) collideObstacles(car);
  if (racing) for (const car of game.cars) {
    car.offTime = car.offroad && !car.finished ? (car.offTime || 0) + dt : 0;
    if (car.offTime >= RESPAWN_DELAY) respawnOnTrack(car);
  }

  if (game.state === 'race' && p.finished) {
    game.resultDelay = (game.resultDelay ?? 1.5) - dt;
    if (game.resultDelay <= 0) { game.resultDelay = null; finishRace(); }
  }
  if (game.goFlash) game.goFlash = Math.max(0, game.goFlash - dt);
  if (game.lapPopup) { game.lapPopup.life -= dt; if (game.lapPopup.life <= 0) game.lapPopup = null; }
  for (const car of game.cars) if (car.respawnFlash) car.respawnFlash = Math.max(0, car.respawnFlash - dt * 3);
  for (const car of game.cars) if (car.penalty > 0) car.penalty = Math.max(0, car.penalty - dt);
  if (game.state === 'race' || game.state === 'countdown') { sound.update(p, game.cars, dt); sound.driveFx(p, game.cars, dt); }
}

// =====================================================================
//  3D 描画（Three.js）。2D の (x, y) を 3D の (x, z) に対応させる
//  PS1 / PS2 時代のレースゲーム風：低解像度、テクスチャ主体、書き割りの空と山、
//  ビルボードの木、頂点のガタつき、アフィンテクスチャ、減色ディザ、レンズフレア
// =====================================================================
const canvas = document.getElementById('c');
const hud = document.getElementById('hud');
const ctx = hud.getContext('2d');
let W = 0, H = 0, DPR = 1;

// 色指定（#rrggbb）を sRGB として正しく扱う
THREE.ColorManagement.legacyMode = false;
// アンチエイリアス（MSAA）でポリゴンの縁のギザギザを抑える（PS2 のフリッカーフィルタ相当）
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, logarithmicDepthBuffer: true });
renderer.outputEncoding = THREE.sRGBEncoding;

const scene = new THREE.Scene();
const HORIZON = new THREE.Color(NIGHT ? '#0e1526' : '#c3d0db');
const HORIZON_RGB = NIGHT ? '14,21,38' : '195,208,219';
scene.fog = new THREE.Fog(HORIZON, 120 * U, 600 * U);
scene.background = HORIZON;
const camera = new THREE.PerspectiveCamera(60, 1, 0.5, 6000 * U);

const SUN_DIR = new THREE.Vector3(-0.35, 0.42, -0.84).normalize();
// 夜は月明かりと街の明かりだけ（暗めの環境光＋青い月光）
scene.add(NIGHT ? new THREE.HemisphereLight(0x5a6f9e, 0x15151c, COURSE.theme === 'circuit' ? 0.55 : 0.42) : new THREE.HemisphereLight(0xe4eeff, 0x56663c, 0.95));
const sun = NIGHT ? new THREE.DirectionalLight(0x9fb4ff, 0.3) : new THREE.DirectionalLight(0xfff0d8, 1.0);
sun.position.copy(SUN_DIR);
scene.add(sun);

// ---- 画質モード（PS1 / PS2 / HD）----
const GFX_MODES = {
  PS1: { lines: 288, hudLines: 0, snap: 1, affine: 0.85, colorLevels: 31, fog: [110, 600], nearest: true, flare: false, shine: 0.05 },
  PS2: { lines: 540, hudLines: 0, snap: 0, affine: 0, colorLevels: 63, fog: [200, 1300], nearest: false, flare: true, shine: 0.14 },
  HD: { lines: 0, hudLines: 0, snap: 0, affine: 0, colorLevels: 0, fog: [350, 2000], nearest: false, flare: true, shine: 0.14 },
};
const GFX_ORDER = ['PS1', 'PS2', 'HD'];
let gfxName = 'PS2';
try { const saved = localStorage.getItem('turbo-gfx2'); if (GFX_MODES[saved]) gfxName = saved; } catch (e) { /* 無視 */ }
const RETRO_UNIFORMS = {
  uSnap: { value: 1 },
  uSnapRes: { value: new THREE.Vector2(320, 240) },
  uAffine: { value: 0 },
  uColorLevels: { value: 31 },
};
// 頂点を画面のピクセル格子にスナップ（PS1 の「ポリゴンのガタつき」）
const RETRO_VERT = `
  if (uSnap > 0.5 && gl_Position.w > 0.0) {
    vec2 grid = uSnapRes * 0.5;
    gl_Position.xy = floor(gl_Position.xy / gl_Position.w * grid + 0.5) / grid * gl_Position.w;
  }
  #ifdef USE_MAP
    vAffUv = vec3(vUv * gl_Position.w, gl_Position.w);
  #endif`;
// テクスチャを遠近補正なし（アフィン）で貼る（PS1 の「テクスチャの歪み」）
const RETRO_MAP = `
  #ifdef USE_MAP
    vec4 sampledDiffuseColor = texture2D( map, mix( vUv, vAffUv.xy / vAffUv.z, uAffine ) );
    diffuseColor *= sampledDiffuseColor;
  #endif`;
// 15bit カラー＋ 4×4 ベイヤーディザ
const RETRO_FRAG = `
  if (uColorLevels > 0.5) {
    ivec2 q = ivec2(mod(gl_FragCoord.xy, 4.0));
    float bayer[16] = float[16](0.,8.,2.,10.,12.,4.,14.,6.,3.,11.,1.,9.,15.,7.,13.,5.);
    float d = (bayer[q.x + q.y * 4] + 0.5) / 16.0 - 0.5;
    gl_FragColor.rgb = floor(clamp(gl_FragColor.rgb, 0.0, 1.0) * uColorLevels + 0.5 + d) / uColorLevels;
  }`;
function retroizeMaterial(mat) {
  if (!mat || mat.userData.retro) return;
  mat.userData.retro = true;
  mat.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, RETRO_UNIFORMS);
    const decl = '#ifdef USE_MAP\nvarying vec3 vAffUv;\n#endif\n';
    shader.vertexShader = 'uniform float uSnap;\nuniform vec2 uSnapRes;\n' + decl
      + shader.vertexShader.replace('#include <project_vertex>', '#include <project_vertex>' + RETRO_VERT);
    shader.fragmentShader = 'uniform float uColorLevels;\nuniform float uAffine;\n' + decl
      + shader.fragmentShader.replace('#include <map_fragment>', RETRO_MAP).replace('#include <dithering_fragment>', '#include <dithering_fragment>' + RETRO_FRAG);
  };
  mat.customProgramCacheKey = () => 'retro2';
}
function retroize(obj) {
  obj.traverse((o) => {
    if (o.material) (Array.isArray(o.material) ? o.material : [o.material]).forEach(retroizeMaterial);
  });
}
const allTextures = [];
const shinyMats = []; // 映り込みの強さをモードで変える（PS2 は強め）

let HUD_SCALE = 1;
let UI_SCALE = 1;
function resize() {
  const g = GFX_MODES[gfxName];
  W = innerWidth; H = innerHeight;
  const dev = Math.min(2, window.devicePixelRatio || 1);
  DPR = g.lines ? g.lines / H : dev;
  HUD_SCALE = g.hudLines ? g.hudLines / H : dev;
  renderer.setPixelRatio(DPR);
  renderer.setSize(W, H, false);
  RETRO_UNIFORMS.uSnapRes.value.set(Math.round(W * DPR), Math.round(H * DPR));
  hud.width = Math.round(W * HUD_SCALE); hud.height = Math.round(H * HUD_SCALE);
  camera.aspect = W / H;
  camera.updateProjectionMatrix();
}
function applyGfx() {
  const g = GFX_MODES[gfxName];
  RETRO_UNIFORMS.uSnap.value = g.snap;
  RETRO_UNIFORMS.uAffine.value = g.affine;
  RETRO_UNIFORMS.uColorLevels.value = g.colorLevels;
  scene.fog.near = g.fog[0] * U; scene.fog.far = g.fog[1] * U;
  for (const t of allTextures) {
    t.magFilter = g.nearest ? THREE.NearestFilter : THREE.LinearFilter;
    t.minFilter = g.nearest ? THREE.NearestMipmapNearestFilter : THREE.LinearMipmapLinearFilter;
    t.anisotropy = g.nearest ? 1 : Math.min(4, renderer.capabilities.getMaxAnisotropy());
    t.needsUpdate = true;
  }
  for (const [m, k] of shinyMats) m.reflectivity = g.shine * k;
  // 低解像度の画面はドットのまま拡大せず、ブラウン管のようになめらかに拡大する
  canvas.style.imageRendering = 'auto';
  hud.style.imageRendering = 'auto';
  try { localStorage.setItem('turbo-gfx2', gfxName); } catch (e) { /* 無視 */ }
  resize();
}
addEventListener('keydown', (e) => {
  if (e.code === 'KeyP') { gfxName = GFX_ORDER[(GFX_ORDER.indexOf(gfxName) + 1) % GFX_ORDER.length]; applyGfx(); }
});
addEventListener('resize', resize);
resize();

// ---- テクスチャ（Canvas で描いてから当時風に縮小）----
function canvasTexture(w, h, draw, { repeat = true, scale = 0.25 } = {}) {
  const src = document.createElement('canvas');
  src.width = w; src.height = h;
  draw(src.getContext('2d'), w, h);
  const c = document.createElement('canvas');
  c.width = Math.max(2, Math.round(w * scale)); c.height = Math.max(2, Math.round(h * scale));
  c.getContext('2d').drawImage(src, 0, 0, c.width, c.height);
  const t = new THREE.CanvasTexture(c);
  if (repeat) t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.encoding = THREE.sRGBEncoding;
  allTextures.push(t);
  return t;
}
const rnd = (a, b) => a + Math.random() * (b - a);
function speckle(g, w, h, base, amount, n, size = 2) {
  g.fillStyle = base; g.fillRect(0, 0, w, h);
  for (let i = 0; i < n; i++) {
    const v = Math.random() * amount;
    g.fillStyle = Math.random() < 0.5 ? `rgba(255,255,255,${v})` : `rgba(0,0,0,${v})`;
    g.fillRect(Math.random() * w, Math.random() * h, size, size);
  }
}
function blotches(g, w, h, colors, n, rMin, rMax) {
  for (let i = 0; i < n; i++) {
    g.fillStyle = colors[(Math.random() * colors.length) | 0];
    g.beginPath();
    const x = Math.random() * w, y = Math.random() * h, r = rnd(rMin, rMax);
    for (const dx of [-w, 0, w]) for (const dy of [-h, 0, h]) { g.moveTo(x + dx + r, y + dy); g.ellipse(x + dx, y + dy, r, r * rnd(0.5, 1), 0, 0, Math.PI * 2); }
    g.fill();
  }
}

const roadTex = canvasTexture(512, 512, (g, w, h) => {
  speckle(g, w, h, '#5a5d61', 0.14, 60000, 2);
  blotches(g, w, h, ['rgba(0,0,0,.05)', 'rgba(255,255,255,.03)'], 60, 10, 50); // 補修跡のムラ
  const grad = g.createLinearGradient(0, 0, w, 0); // 走行ラインのタイヤ跡
  grad.addColorStop(0, 'rgba(0,0,0,0)'); grad.addColorStop(0.3, 'rgba(0,0,0,.18)'); grad.addColorStop(0.45, 'rgba(0,0,0,.08)');
  grad.addColorStop(0.55, 'rgba(0,0,0,.08)'); grad.addColorStop(0.7, 'rgba(0,0,0,.18)'); grad.addColorStop(1, 'rgba(0,0,0,0)');
  g.fillStyle = grad; g.fillRect(0, 0, w, h);
  g.fillStyle = '#ececec';
  g.fillRect(6, 0, 14, h); g.fillRect(w - 20, 0, 14, h);
});
const kerbTex = canvasTexture(32, 128, (g, w, h) => {
  g.fillStyle = '#f0f0f0'; g.fillRect(0, 0, w, h);
  g.fillStyle = '#d0242c'; g.fillRect(0, 0, w, h / 2);
  g.fillStyle = 'rgba(0,0,0,.25)'; g.fillRect(0, 0, 4, h);
}, { scale: 0.5 });
const grassTex = canvasTexture(512, 512, (g, w, h) => {
  speckle(g, w, h, '#5b8a3a', 0.12, 40000, 3);
  blotches(g, w, h, ['rgba(40,70,20,.25)', 'rgba(150,170,70,.18)', 'rgba(90,120,40,.2)'], 90, 15, 60);
});
grassTex.repeat.set(1 / (25 * U), 1 / (25 * U));
// 市街地の地面（石畳 / コンクリート）と歩道
const pavingTex = canvasTexture(256, 256, (g, w, h) => {
  speckle(g, w, h, COURSE.theme === 'town' ? '#a89c88' : '#7d8186', 0.12, 12000, 2);
  g.strokeStyle = 'rgba(0,0,0,.25)'; g.lineWidth = 2;
  const s = COURSE.theme === 'town' ? 16 : 64;
  for (let y = 0; y < h; y += s) { g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); for (let x = (y / s) % 2 ? s / 2 : 0; x < w; x += s) { g.beginPath(); g.moveTo(x, y); g.lineTo(x, y + s); g.stroke(); } }
});
pavingTex.repeat.set(1 / (8 * U), 1 / (8 * U));
const sidewalkTex = canvasTexture(128, 128, (g, w, h) => {
  speckle(g, w, h, COURSE.theme === 'town' ? '#b9ae9b' : '#9a9ea3', 0.1, 4000, 2);
  g.strokeStyle = 'rgba(0,0,0,.3)'; g.lineWidth = 2;
  for (let y = 0; y < h; y += 32) { g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); }
  g.fillStyle = '#d7d9db'; g.fillRect(0, 0, 10, h); // 縁石
}, { scale: 0.5 });
const gravelTex = canvasTexture(256, 256, (g, w, h) => {
  speckle(g, w, h, '#bfae8a', 0.35, 30000, 3);
  blotches(g, w, h, ['rgba(120,100,70,.15)'], 30, 8, 30);
});
gravelTex.repeat.set(6, 1);
const checkerTex = canvasTexture(64, 64, (g, w, h) => {
  const s = 16;
  for (let i = 0; i < w / s; i++) for (let j = 0; j < h / s; j++) { g.fillStyle = (i + j) % 2 ? '#111' : '#f4f4f4'; g.fillRect(i * s, j * s, s, s); }
}, { scale: 0.5 });
const railTex = canvasTexture(64, 32, (g, w, h) => {
  const gr = g.createLinearGradient(0, 0, 0, h);
  gr.addColorStop(0, '#e8ecef'); gr.addColorStop(0.45, '#9aa1a8'); gr.addColorStop(0.55, '#c8cdd2'); gr.addColorStop(1, '#7d848b');
  g.fillStyle = gr; g.fillRect(0, 0, w, h);
  g.fillStyle = 'rgba(0,0,0,.25)'; g.fillRect(0, 0, 2, h);
}, { scale: 0.5 });
const tyreWallTex = canvasTexture(128, 96, (g, w, h) => {
  g.fillStyle = '#18181a'; g.fillRect(0, 0, w, h);
  for (let r = 0; r < 3; r++) for (let c = 0; c < 4; c++) {
    const x = c * 32 + 16 + (r % 2) * 8, y = r * 32 + 16;
    g.fillStyle = '#2b2b2e'; g.beginPath(); g.arc(x, y, 15, 0, 7); g.fill();
    g.fillStyle = r === 0 ? (c % 2 ? '#d0242c' : '#f0f0f0') : '#0c0c0d'; g.beginPath(); g.arc(x, y, 7, 0, 7); g.fill();
  }
}, { scale: 0.5 });

// ---- 空（雲を描いたドーム）と遠景の山（書き割り）----
const skyTex = canvasTexture(1024, 512, (g, w, h) => {
  if (NIGHT) { // 夜空：星と月
    const gr = g.createLinearGradient(0, 0, 0, h / 2);
    gr.addColorStop(0, '#02040b'); gr.addColorStop(0.7, '#0b1430'); gr.addColorStop(1, '#1d2a4a');
    g.fillStyle = gr; g.fillRect(0, 0, w, h / 2);
    g.fillStyle = '#0e1526'; g.fillRect(0, h / 2, w, h / 2);
    for (let i = 0; i < 260; i++) { g.fillStyle = `rgba(255,255,255,${rnd(0.15, 0.6)})`; const y = Math.pow(Math.random(), 1.5) * h * 0.42; g.fillRect(Math.random() * w, y, Math.random() < 0.1 ? 4 : 3, 3); }
    const mx = w * 0.62, my = h * 0.22;
    const glow = g.createRadialGradient(mx, my, 0, mx, my, 60); glow.addColorStop(0, 'rgba(220,230,255,.5)'); glow.addColorStop(1, 'rgba(220,230,255,0)');
    g.fillStyle = glow; g.fillRect(mx - 60, my - 60, 120, 120);
    g.fillStyle = '#f4f1e2'; g.beginPath(); g.arc(mx, my, 14, 0, 7); g.fill();
    if (URBAN) { const city = g.createLinearGradient(0, h * 0.38, 0, h / 2); city.addColorStop(0, 'rgba(255,140,60,0)'); city.addColorStop(1, 'rgba(255,140,60,.25)'); g.fillStyle = city; g.fillRect(0, h * 0.38, w, h * 0.12); } // 街明かりで地平線が赤い
    return;
  }
  const gr = g.createLinearGradient(0, 0, 0, h / 2);
  gr.addColorStop(0, '#2c64b8'); gr.addColorStop(0.6, '#6f9fd8'); gr.addColorStop(1, '#c3d0db');
  g.fillStyle = gr; g.fillRect(0, 0, w, h / 2);
  g.fillStyle = '#c3d0db'; g.fillRect(0, h / 2, w, h / 2);
  // 雲：やわらかい楕円を重ねる
  for (let i = 0; i < 70; i++) {
    const cx = Math.random() * w, cy = rnd(h * 0.18, h * 0.46), s = rnd(20, 70) * (cy / (h * 0.46));
    for (let k = 0; k < 7; k++) {
      const x = cx + rnd(-2, 2) * s, y = cy + rnd(-0.3, 0.3) * s, r = s * rnd(0.5, 1);
      for (const dx of [-w, 0, w]) {
        const cg = g.createRadialGradient(x + dx, y, 0, x + dx, y, r);
        cg.addColorStop(0, 'rgba(255,255,255,.55)'); cg.addColorStop(1, 'rgba(255,255,255,0)');
        g.fillStyle = cg; g.beginPath(); g.ellipse(x + dx, y, r * 1.8, r * 0.6, 0, 0, 7); g.fill();
      }
    }
  }
}, { repeat: false, scale: 0.5 });
const sky = new THREE.Mesh(new THREE.SphereGeometry(4000 * U, 24, 12),
  new THREE.MeshBasicMaterial({ map: skyTex, side: THREE.BackSide, fog: false, depthWrite: false }));
sky.renderOrder = -2;
scene.add(sky);

const mountainTex = canvasTexture(2048, 256, (g, w, h) => {
  const ridge = (base, amp, color, seed, rough) => {
    g.fillStyle = color; g.beginPath(); g.moveTo(0, h);
    let y = base;
    for (let x = 0; x <= w; x += 8) {
      const t = (x / w) * Math.PI * 2;
      y = base - amp * (0.5 + 0.3 * Math.sin(t * 3 + seed) + 0.2 * Math.sin(t * 7 + seed * 2) + 0.1 * Math.sin(t * 17 + seed * 3)) + rnd(-rough, rough);
      g.lineTo(x, y);
    }
    g.lineTo(w, h); g.closePath(); g.fill();
  };
  const C = NIGHT ? ['#1b2336', '#1b2336', '#182030', '#121a22', '#0e141a'] : ['#9fb0c2', '#e9eef2', '#93a6b9', '#7d9077', '#62784f'];
  if (COURSE.theme === 'city') { // 都会：遠くの高層ビル群のシルエット
    for (let layer = 0; layer < 3; layer++) {
      const col = NIGHT ? ['#141b2b', '#10162a', '#0c1120'][layer] : ['#a9b6c6', '#93a2b5', '#7d8ea3'][layer];
      for (let x = 0; x < w;) {
        const bw = rnd(14, 40), bh = rnd(30, 150) * (1 - layer * 0.2) + layer * 10;
        g.fillStyle = col; g.fillRect(x, h - bh - (2 - layer) * 8, bw, bh + 40);
        if (NIGHT) for (let wy = h - bh; wy < h - 10; wy += 5) for (let wx = x + 2; wx < x + bw - 2; wx += 4) if (Math.random() < 0.3) { g.fillStyle = Math.random() < 0.7 ? 'rgba(255,214,140,.8)' : 'rgba(180,220,255,.8)'; g.fillRect(wx, wy, 2, 2); }
        x += bw + rnd(0, 6);
      }
    }
  } else {
    ridge(h * 0.55, h * 0.5, C[0], 1, 2);   // 遠くの山（青っぽい）
    ridge(h * 0.4, h * 0.2, C[1], 1, 0);    // 雪
    ridge(h * 0.62, h * 0.46, C[2], 1.3, 2);
    ridge(h * 0.78, h * 0.35, C[3], 4, 3);  // 手前の山
    ridge(h * 0.9, h * 0.15, C[4], 9, 4);   // 丘と林
    if (COURSE.theme === 'town') { // 港町：丘に建つ家並み
      for (let x = 0; x < w; x += rnd(8, 16)) { const hh = rnd(8, 22); g.fillStyle = NIGHT ? '#1a1f2a' : ['#e8d8bc', '#d9a47c', '#f1e6d2', '#c98f6b'][(Math.random() * 4) | 0]; g.fillRect(x, h * 0.86 - hh, rnd(6, 12), hh + 30); if (NIGHT && Math.random() < 0.6) { g.fillStyle = 'rgba(255,200,120,.9)'; g.fillRect(x + 2, h * 0.86 - hh + 4, 2, 2); } }
    } else for (let x = 0; x < w; x += 6) { g.fillStyle = NIGHT ? 'rgba(10,16,14,.95)' : 'rgba(45,70,40,.9)'; g.fillRect(x, h * 0.9 - rnd(4, 16), 5, 30); }
  }
  const fade = g.createLinearGradient(0, h * 0.7, 0, h); // 足元はフォグの色に溶かす
  fade.addColorStop(0, `rgba(${HORIZON_RGB},0)`); fade.addColorStop(1, `rgba(${HORIZON_RGB},1)`);
  g.fillStyle = fade; g.fillRect(0, h * 0.7, w, h * 0.3);
}, { repeat: false, scale: 0.5 });
mountainTex.wrapS = THREE.RepeatWrapping;
const BACKDROP_R = 3000 * U, BACKDROP_H = 420 * U;
const backdrop = new THREE.Mesh(new THREE.CylinderGeometry(BACKDROP_R, BACKDROP_R, BACKDROP_H, 48, 1, true),
  new THREE.MeshBasicMaterial({ map: mountainTex, side: THREE.BackSide, fog: false, depthWrite: false, transparent: true, alphaTest: 0.05 }));
backdrop.renderOrder = -1;
scene.add(backdrop);

// ---- 地面 ----
const center = { x: (track.bounds.minX + track.bounds.maxX) / 2, y: (track.bounds.minY + track.bounds.maxY) / 2 };
(function groundPlane() {
  const geo = new THREE.PlaneGeometry(9000 * U, 9000 * U, 150, 150); // フォグと頂点スナップのため細かく分割
  geo.rotateX(-Math.PI / 2);
  const pos = geo.attributes.position, uv = geo.attributes.uv;
  for (let i = 0; i < pos.count; i++) uv.setXY(i, pos.getX(i) + center.x, pos.getZ(i) + center.y);
  const ground = new THREE.Mesh(geo, new THREE.MeshLambertMaterial({ map: URBAN ? pavingTex : grassTex }));
  ground.position.set(center.x, -3, center.y);
  scene.add(ground);
})();

// ---- コースに沿った帯状メッシュ ----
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
  scene.add(m);
  return m;
}
const polyMat = (o) => Object.assign(o, { polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -1 });
makeStrip({ offA: -ROAD_HALF, offB: ROAD_HALF, y: 0.15, vLen: 15 * U, mat: new THREE.MeshLambertMaterial(polyMat({ map: roadTex, side: THREE.DoubleSide })) });
const kerbMat = new THREE.MeshLambertMaterial(polyMat({ map: kerbTex, side: THREE.DoubleSide }));
const gravelMat = new THREE.MeshLambertMaterial(polyMat({ map: gravelTex, side: THREE.DoubleSide }));
for (const s of [-1, 1]) {
  if (URBAN) { // 歩道（15cm 高い）と縁石の段差
    makeStrip({ offA: s * ROAD_HALF, offB: s * RAIL_OFF, y: 1.5, vLen: 3.2 * U, mat: new THREE.MeshLambertMaterial({ map: sidewalkTex, side: THREE.DoubleSide }) });
    makeStrip({ offA: s * ROAD_HALF, offB: s * ROAD_HALF, y: 0.1, yB: 1.5, vLen: 3.2 * U, mat: new THREE.MeshLambertMaterial({ color: 0xc9cdd1, side: THREE.DoubleSide }) });
    continue;
  }
  makeStrip({ offA: s * ROAD_HALF, offB: s * (ROAD_HALF + KERB_W), y: 0.25, yB: 0.6, vLen: 2 * U, mat: kerbMat, mask: (i) => track.kerb[i] });
  makeStrip({ offA: s * (ROAD_HALF + KERB_W * 0.6), offB: s * (ROAD_HALF + KERB_W + GRAVEL_W), y: 0.1, vLen: 25 * U, mat: gravelMat, mask: (i) => track.gravel[i] === s });
}

// ---- ガードレールとタイヤバリア ----
(function barriers() {
  if (URBAN) { // 市街地：広告入りのコンクリート壁
    const wallTex = canvasTexture(512, 64, (g, w, h) => {
      const ads = COURSE.theme === 'town'
        ? [['#f4f1ea', '#1e3a8a', 'PORTO'], ['#c8202a', '#fff', 'VELOCITY'], ['#f4f1ea', '#c8202a', 'APEX'], ['#1e5bd8', '#fff', 'NOVA']]
        : [['#2b2f36', '#ffd23f', 'NEO METRO'], ['#c8202a', '#fff', 'VELOCITY'], ['#d5d8dc', '#111', 'ZENITH'], ['#1f9e57', '#fff', 'GRIP+']];
      ads.forEach(([bg, fg, t], i) => {
        g.fillStyle = bg; g.fillRect(i * w / 4, 0, w / 4, h);
        g.fillStyle = fg; g.font = 'bold 34px "DotGothic16", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
        g.fillText(t, i * w / 4 + w / 8, h / 2 + 2);
      });
      g.fillStyle = 'rgba(0,0,0,.35)'; g.fillRect(0, h - 8, w, 8);
    }, { scale: 0.5 });
    const wallMat = new THREE.MeshLambertMaterial({ map: wallTex, side: THREE.DoubleSide });
    const capMat = new THREE.MeshLambertMaterial({ color: 0xb9bec4, side: THREE.DoubleSide });
    for (const s of [-1, 1]) {
      makeStrip({ offA: s * RAIL_OFF, offB: s * RAIL_OFF, y: 1.5, yB: 11, vLen: 24 * U, mat: wallMat });
      makeStrip({ offA: s * RAIL_OFF, offB: s * (RAIL_OFF + 0.4 * U), y: 11, vLen: 4 * U, mat: capMat });
    }
    return;
  }
  const railMat = new THREE.MeshLambertMaterial({ map: railTex, side: THREE.DoubleSide });
  const posts = [];
  for (const s of [-1, 1]) {
    const mask = (i) => track.rail[s][i];
    makeStrip({ offA: s * RAIL_OFF, offB: s * RAIL_OFF, y: 4, yB: 7.5, vLen: 4 * U, mat: railMat, mask });
    for (let i = 0; i < track.N; i += 4) if (mask(i)) {
      const p = track.pts[i], a = track.tangents[i];
      posts.push([p[0] - Math.sin(a) * (RAIL_OFF + 0.6) * s, p[1] + Math.cos(a) * (RAIL_OFF + 0.6) * s, a]);
    }
  }
  const postGeo = new THREE.BoxGeometry(1.2, 7, 1.2); postGeo.translate(0, 3.5, 0);
  const inst = new THREE.InstancedMesh(postGeo, new THREE.MeshLambertMaterial({ color: 0x7c8288 }), posts.length);
  const m = new THREE.Matrix4();
  posts.forEach(([x, y, a], i) => { m.makeRotationY(-a); m.setPosition(x, 0, y); inst.setMatrixAt(i, m); });
  scene.add(inst);

  // グラベルの外側のガードレール前にタイヤを積む
  const tyres = [];
  for (const s of [-1, 1]) for (let i = 0; i < track.N; i += 1) {
    if (track.gravel[i] !== s || !track.rail[s][i]) continue;
    const p = track.pts[i], a = track.tangents[i];
    const off = (RAIL_OFF - 0.45 * U) * s;
    tyres.push([p[0] - Math.sin(a) * off, p[1] + Math.cos(a) * off, a]);
  }
  const tg = new THREE.BoxGeometry(1.05 * U, 0.9 * U, 0.75 * U); tg.translate(0, 0.45 * U, 0);
  const ti = new THREE.InstancedMesh(tg, new THREE.MeshLambertMaterial({ map: tyreWallTex }), tyres.length);
  tyres.forEach(([x, y, a], i) => { m.makeRotationY(-a); m.setPosition(x, 0, y); ti.setMatrixAt(i, m); });
  scene.add(ti);
})();

// ---- スタート地点（ライン・グリッド・ゲート・観客席・ピット・タワー）----
const noTreeZones = [];
(function startArea() {
  const p = track.pts[0], a = track.tangents[0];
  const fx = Math.cos(a), fy = Math.sin(a), rx = -fy, ry = fx;
  const at = (along, lat) => [p[0] + fx * along + rx * lat, p[1] + fy * along + ry * lat];
  const flat = (w, l, mat, x, y, ang, h = 0.35) => {
    const geo = new THREE.PlaneGeometry(w, l);
    geo.rotateX(-Math.PI / 2);
    const m = new THREE.Mesh(geo, mat);
    m.rotation.y = -ang;
    m.position.set(x, h, y);
    scene.add(m);
  };
  checkerTex.repeat.set(1, 15);
  flat(1.2 * U, ROAD_HALF * 2, new THREE.MeshLambertMaterial(polyMat({ map: checkerTex })), p[0], p[1], a);
  const white = new THREE.MeshLambertMaterial(polyMat({ color: 0xeeeeee }));
  for (const { back, lat } of GRID) {
    const q = track.pts[(track.N - back + 3) % track.N];
    const cx = q[0] + rx * lat, cy = q[1] + ry * lat;
    flat(0.25 * U, 2.4 * U, white, cx, cy, a);
    flat(1.2 * U, 0.2 * U, white, cx - fx * 0.6 * U + rx * 1.1 * U, cy - fy * 0.6 * U + ry * 1.1 * U, a);
    flat(1.2 * U, 0.2 * U, white, cx - fx * 0.6 * U - rx * 1.1 * U, cy - fy * 0.6 * U - ry * 1.1 * U, a);
  }
  // 箱を置く（faces：+x, -x, +y, -y, +z, -z のマテリアル。ローカル +x がコースの進行方向）
  const placeBox = (along, lat, len, hgt, dep, mats, collide = true) => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(len, hgt, dep), mats);
    const [x, y] = at(along, lat);
    m.position.set(x, hgt / 2, y);
    m.rotation.y = -a;
    scene.add(m);
    if (collide) obstacles.push({ type: 'box', angle: a, hw: len / 2, hh: dep / 2, x, y });
    noTreeZones.push({ x, y, r: Math.hypot(len, dep) / 2 + 12 * U });
    return m;
  };

  // ゲート
  const metal = new THREE.MeshLambertMaterial({ color: 0x2e353f });
  const span = URBAN ? RAIL_OFF + 0.8 * U : ROAD_HALF + 4 * U;
  for (const s of [-1, 1]) placeBox(0, s * span, 0.8 * U, 8 * U, 0.8 * U, metal);
  const bannerTex = canvasTexture(1024, 96, (g, w, h) => {
    g.fillStyle = '#1b1f27'; g.fillRect(0, 0, w, h);
    g.fillStyle = '#c8202a'; g.fillRect(0, h - 12, w, 12);
    g.fillStyle = '#ffffff'; g.font = 'bold 64px "DotGothic16", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText(COURSE.name, w / 2, h / 2 - 4);
  }, { repeat: false, scale: 0.5 });
  const bMat = new THREE.MeshLambertMaterial({ map: bannerTex });
  const beam = placeBox(0, 0, 0.5 * U, 1.6 * U, span * 2 + 0.8 * U, [bMat, bMat, metal, metal, metal, metal], false);
  beam.position.y = 7.4 * U;
  // BoxGeometry の ±X 面は横向きに貼られるので、文字が読める向きに UV を回す
  const uvA = beam.geometry.attributes.uv;
  for (let i = 0; i < 8; i++) { const u = uvA.getX(i), v = uvA.getY(i); uvA.setXY(i, u, v); }

  if (URBAN) return; // 市街地は観客席・ピットなし
  // 観客席（左側）：斜めの面に観客のテクスチャ
  const crowdTex = canvasTexture(512, 256, (g, w, h) => {
    g.fillStyle = '#8b9096'; g.fillRect(0, 0, w, h);
    const shirts = ['#d7263d', '#1e5bd8', '#ffffff', '#f2c14e', '#2a2a2a', '#1f9e57', '#f29e1d', '#8fb8de', '#e85fa0'];
    for (let r = 0; r < 16; r++) {
      g.fillStyle = 'rgba(0,0,0,.25)'; g.fillRect(0, r * 16 + 13, w, 3);
      for (let x = 2; x < w; x += 8) {
        if (Math.random() < 0.15) continue;
        g.fillStyle = shirts[(Math.random() * shirts.length) | 0]; g.fillRect(x, r * 16 + 6, 6, 8);
        g.fillStyle = ['#f1c9a5', '#c68b59', '#8d5524', '#3b2a1e'][(Math.random() * 4) | 0]; g.fillRect(x + 1, r * 16 + 2, 4, 4);
      }
    }
  }, { scale: 0.5 });
  crowdTex.repeat.set(6, 1);
  const standLen = 90 * U, standDep = 11 * U, standH = 7 * U, standLat = -(RAIL_OFF + 3 * U);
  const slope = new THREE.PlaneGeometry(standLen, Math.hypot(standDep, standH));
  const crowd = new THREE.Mesh(slope, new THREE.MeshLambertMaterial({ map: crowdTex, side: THREE.DoubleSide }));
  // コース側が低く、外側へ上がる斜面
  const ang = Math.atan2(standH, standDep);
  const [cx, cy] = at(-10 * U, standLat - standDep / 2);
  crowd.position.set(cx, standH / 2 + 0.5 * U, cy);
  crowd.rotation.order = 'YXZ';
  crowd.rotation.set(-(Math.PI / 2 - ang), -a, 0);
  scene.add(crowd);
  const concrete = new THREE.MeshLambertMaterial({ color: 0x9da3a9 });
  const adWallTex = canvasTexture(512, 32, (g, w, h) => {
    const ads = [['#c8202a', '#fff', 'VELOCITY'], ['#1e5bd8', '#fff', 'NOVA'], ['#111', '#ffd23f', 'APEX'], ['#1f9e57', '#fff', 'ZENITH']];
    ads.forEach(([bg, fg, t], i) => {
      g.fillStyle = bg; g.fillRect(i * w / 4, 0, w / 4, h);
      g.fillStyle = fg; g.font = 'bold 24px "DotGothic16", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
      g.fillText(t, i * w / 4 + w / 8, h / 2 + 1);
    });
  }, { scale: 0.5 });
  adWallTex.repeat.set(4, 1);
  const adMat = new THREE.MeshLambertMaterial({ map: adWallTex });
  placeBox(-10 * U, standLat - 0.3 * U, standLen, 1.2 * U, 0.6 * U, [concrete, concrete, concrete, concrete, adMat, adMat], false);
  const roofMat = new THREE.MeshLambertMaterial({ color: 0xdfe3e7 });
  const roof = placeBox(-10 * U, standLat - standDep / 2, standLen + 2 * U, 0.4 * U, standDep + 3 * U, roofMat, false);
  roof.position.y = standH + 5 * U;
  for (let k = -4; k <= 4; k++) placeBox(-10 * U + k * standLen / 8.5, standLat - standDep - 0.5 * U, 0.4 * U, standH + 5 * U, 0.4 * U, metal, false);
  // 観客席全体の当たり判定
  const [sx, sy] = at(-10 * U, standLat - standDep / 2);
  obstacles.push({ type: 'box', angle: a, hw: standLen / 2, hh: standDep / 2 + 0.6 * U, x: sx, y: sy });
  noTreeZones.push({ x: sx, y: sy, r: standLen / 2 + 15 * U });

  // ピット棟（右側）：ガレージのシャッターと窓
  const pitTex = canvasTexture(1024, 128, (g, w, h) => {
    g.fillStyle = '#d9dcdf'; g.fillRect(0, 0, w, h);
    g.fillStyle = '#2d4f7c'; g.fillRect(0, 8, w, 28);               // 2 階の窓
    for (let x = 0; x < w; x += 32) { g.fillStyle = '#9fb7d3'; g.fillRect(x + 2, 10, 26, 10); }
    g.fillStyle = '#c8202a'; g.fillRect(0, 40, w, 6);                // 赤いライン
    for (let i = 0; i < 8; i++) {                                    // ガレージ
      const x = i * 128 + 10;
      g.fillStyle = '#3a3d42'; g.fillRect(x, 54, 108, 74);
      for (let y = 58; y < 128; y += 6) { g.fillStyle = '#4b4f55'; g.fillRect(x + 2, y, 104, 3); }
      g.fillStyle = '#ffd23f'; g.font = 'bold 18px "DotGothic16", monospace'; g.textAlign = 'center';
      g.fillText(String(i + 1), x + 54, 72);
    }
  }, { scale: 0.5 });
  pitTex.repeat.set(2, 1);
  const pitFace = new THREE.MeshLambertMaterial({ map: pitTex });
  const wall = new THREE.MeshLambertMaterial({ color: 0xc9cdd1 });
  const roofDark = new THREE.MeshLambertMaterial({ color: 0x6d737a });
  const pitLat = RAIL_OFF + 6 * U + 7 * U;
  // -z 面がコース側（右側に置くので）
  placeBox(20 * U, pitLat, 140 * U, 7 * U, 14 * U, [wall, wall, roofDark, wall, wall, pitFace]);
  // コントロールタワー
  const towerTex = canvasTexture(128, 256, (g, w, h) => {
    g.fillStyle = '#e3e6e9'; g.fillRect(0, 0, w, h);
    for (let y = 16; y < h; y += 28) { g.fillStyle = '#26476e'; g.fillRect(6, y, w - 12, 14); g.fillStyle = 'rgba(255,255,255,.3)'; g.fillRect(6, y, w - 12, 3); }
    g.fillStyle = '#c8202a'; g.fillRect(0, 0, w, 10);
  }, { scale: 0.5 });
  const towerMat = new THREE.MeshLambertMaterial({ map: towerTex });
  placeBox(-6 * U, RAIL_OFF + 6 * U + 22 * U, 9 * U, 26 * U, 9 * U, [towerMat, towerMat, roofDark, wall, towerMat, towerMat]);
  const top = placeBox(-6 * U, RAIL_OFF + 6 * U + 22 * U, 13 * U, 0.8 * U, 13 * U, roofDark, false);
  top.position.y = 26.4 * U;
})();

// ---- 看板 ----
(function billboards() {
  if (URBAN) return;
  const brands = [['APEX TYRES', '#ffd23f', '#111'], ['VELOCITY OIL', '#fff', '#c8202a'], ['NOVA MOTORS', '#fff', '#1e5bd8'], ['GRIP+', '#111', '#f29e1d'], ['ZENITH FUEL', '#fff', '#1f9e57']];
  const mats = brands.map(([t, fg, bg]) => new THREE.MeshLambertMaterial({
    map: canvasTexture(512, 128, (g, w, h) => {
      g.fillStyle = bg; g.fillRect(0, 0, w, h);
      g.strokeStyle = fg; g.lineWidth = 6; g.strokeRect(8, 8, w - 16, h - 16);
      g.fillStyle = fg; g.font = 'bold 72px "DotGothic16", monospace';
      g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(t, w / 2, h / 2 + 4);
    }, { repeat: false, scale: 0.5 }),
  }));
  const back = new THREE.MeshLambertMaterial({ color: 0x555b62 });
  let n = 0;
  for (let i = 150; i < track.N; i += 260) {
    for (const s of [-1, 1]) {
      if (!track.rail[s][i] || Math.abs(track.curv[i]) > 1 / (200 * U)) continue;
      const p = track.pts[i], a = track.tangents[i];
      const off = (RAIL_OFF + 2.5 * U) * s;
      const x = p[0] - Math.sin(a) * off, y = p[1] + Math.cos(a) * off;
      if (noTreeZones.some((z) => Math.hypot(x - z.x, y - z.y) < z.r)) continue;
      const board = new THREE.Mesh(new THREE.BoxGeometry(12 * U, 3 * U, 0.3 * U), [back, back, back, back, mats[n++ % mats.length], back]);
      board.position.set(x, 2.5 * U, y);
      board.rotation.y = -a + (s > 0 ? Math.PI : 0);
      scene.add(board);
      for (const k of [-1, 1]) {
        const leg = new THREE.Mesh(new THREE.BoxGeometry(0.2 * U, 1 * U, 0.2 * U), back);
        leg.position.set(k * 5 * U, -2 * U, 0);
        board.add(leg);
      }
      noTreeZones.push({ x, y, r: 8 * U });
    }
  }
})();

// ---- 木（十字に組んだ板＝ビルボード）----
const contactTex = canvasTexture(128, 64, (g, w, h) => {
  const grad = g.createRadialGradient(w / 2, h / 2, 4, w / 2, h / 2, w / 2);
  grad.addColorStop(0, 'rgba(0,0,0,.9)'); grad.addColorStop(0.6, 'rgba(0,0,0,.5)'); grad.addColorStop(1, 'rgba(0,0,0,0)');
  g.save(); g.scale(1, h / w); g.fillStyle = grad; g.fillRect(0, 0, w, w); g.restore();
}, { repeat: false, scale: 0.5 });
(function trees() {
  if (URBAN) return;
  const conTex = canvasTexture(128, 256, (g, w, h) => {
    g.fillStyle = '#4a3220'; g.fillRect(w / 2 - 5, h - 50, 10, 50);
    for (let i = 0; i < 9; i++) { // 段になった針葉樹
      const y = h - 40 - i * 22, hw = (9 - i) * 6.5 + 6;
      g.fillStyle = i % 2 ? '#1f4d2a' : '#2a5e33';
      g.beginPath(); g.moveTo(w / 2, y - 40); g.lineTo(w / 2 + hw, y); g.lineTo(w / 2 - hw, y); g.closePath(); g.fill();
      g.fillStyle = 'rgba(120,170,90,.35)';
      g.beginPath(); g.moveTo(w / 2, y - 40); g.lineTo(w / 2 - hw, y); g.lineTo(w / 2 - hw * 0.4, y); g.closePath(); g.fill();
    }
  }, { repeat: false, scale: 0.5 });
  const broadTex = canvasTexture(256, 256, (g, w, h) => {
    g.fillStyle = '#4a3220'; g.fillRect(w / 2 - 8, h * 0.55, 16, h * 0.45);
    const greens = ['#2f5d2a', '#3c7334', '#4d8a3e', '#284f24', '#5f9a48'];
    for (let i = 0; i < 70; i++) {
      const ang = Math.random() * Math.PI * 2, r = Math.sqrt(Math.random()) * 85;
      const x = w / 2 + Math.cos(ang) * r, y = h * 0.4 + Math.sin(ang) * r * 0.8;
      g.fillStyle = greens[(Math.random() * greens.length) | 0];
      g.beginPath(); g.arc(x, y, rnd(14, 26), 0, 7); g.fill();
    }
  }, { repeat: false, scale: 0.5 });
  // 2 枚の板を十字に
  const cross = (wid, hgt) => {
    const a = new THREE.PlaneGeometry(wid, hgt); a.translate(0, hgt / 2, 0);
    const b = a.clone(); b.rotateY(Math.PI / 2);
    const g = new THREE.BufferGeometry();
    const pa = [...a.attributes.position.array, ...b.attributes.position.array];
    const ua = [...a.attributes.uv.array, ...b.attributes.uv.array];
    const ia = [...a.index.array, ...b.index.array.map((v) => v + a.attributes.position.count)];
    g.setAttribute('position', new THREE.Float32BufferAttribute(pa, 3));
    g.setAttribute('uv', new THREE.Float32BufferAttribute(ua, 2));
    g.setIndex(ia);
    return g;
  };
  const spots = [];
  const { minX, minY, maxX, maxY } = track.bounds;
  let tries = 0;
  while (spots.length < 1600 && tries++ < 40000) {
    const x = minX - 300 * U + Math.random() * (maxX - minX + 600 * U);
    const y = minY - 300 * U + Math.random() * (maxY - minY + 600 * U);
    if (track.clearance(x, y, null, 0).other < RAIL_OFF + 8 * U) continue;
    if (noTreeZones.some((z) => Math.hypot(x - z.x, y - z.y) < z.r)) continue;
    spots.push([x, y, rnd(0.75, 1.35), Math.random() < 0.5]);
  }
  const mk = (geo, tex, list) => {
    const mat = new THREE.MeshBasicMaterial({ map: tex, alphaTest: 0.5, side: THREE.DoubleSide }); // 当時の木は光の計算なし
    const inst = new THREE.InstancedMesh(geo, mat, list.length);
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), s = new THREE.Vector3(), v = new THREE.Vector3(), up = new THREE.Vector3(0, 1, 0);
    const col = new THREE.Color();
    list.forEach(([x, y, k], i) => {
      q.setFromAxisAngle(up, Math.random() * 3); s.set(k, k * rnd(0.9, 1.15), k); v.set(x, 0, y);
      m.compose(v, q, s); inst.setMatrixAt(i, m);
      inst.setColorAt(i, col.setScalar(rnd(0.72, 0.95)));
    });
    scene.add(inst);
  };
  mk(cross(5 * U, 11 * U), conTex, spots.filter((s) => s[3]));
  mk(cross(8 * U, 9 * U), broadTex, spots.filter((s) => !s[3]));
  // 木の根元の丸い影
  const blob = new THREE.PlaneGeometry(6 * U, 6 * U); blob.rotateX(-Math.PI / 2);
  const bi = new THREE.InstancedMesh(blob, new THREE.MeshBasicMaterial({ map: contactTex, transparent: true, opacity: 0.45, depthWrite: false }), spots.length);
  const m = new THREE.Matrix4();
  spots.forEach(([x, y, k], i) => { m.makeScale(k, 1, k); m.setPosition(x, -2, y); bi.setMatrixAt(i, m); });
  scene.add(bi);
  for (const [x, y, k] of spots) obstacles.push({ type: 'circle', x, y, r: 0.35 * U * k });
})();

// ---- 映り込み用の環境テクスチャ（PS2 のレースゲーム風のテカリ）----
const reflTex = canvasTexture(256, 128, (g, w, h) => {
  if (NIGHT) { // 夜：暗い空に街灯の光の筋が映る
    g.fillStyle = '#0a0f1c'; g.fillRect(0, 0, w, h);
    for (let i = 0; i < 16; i++) { g.fillStyle = Math.random() < 0.5 ? 'rgba(255,190,110,.6)' : 'rgba(190,215,255,.5)'; g.fillRect(rnd(0, w), rnd(h * 0.2, h * 0.5), rnd(3, 14), rnd(2, 4)); }
    return;
  }
  const gr = g.createLinearGradient(0, 0, 0, h);
  gr.addColorStop(0, '#2c5a9c'); gr.addColorStop(0.42, '#7f9fc4'); gr.addColorStop(0.5, '#d8e2ec');
  gr.addColorStop(0.52, '#6f7f6a'); gr.addColorStop(1, '#2b2f2a');
  g.fillStyle = gr; g.fillRect(0, 0, w, h);
  for (let i = 0; i < 12; i++) { g.fillStyle = 'rgba(255,255,255,.5)'; g.fillRect(rnd(0, w), rnd(h * 0.15, h * 0.4), rnd(10, 40), rnd(2, 5)); }
}, { repeat: false, scale: 0.5 });
reflTex.mapping = THREE.EquirectangularReflectionMapping;

// ---- 車のモデル（実寸：全長 4.5m・全幅 1.85m・全高 1.3m）----
function makeCarShape(P = {}) {
  const q = Object.assign({ w: 1.85, pf: 3.2, pr: 5, cowlX: 0.62, beltF: 0.88, noseH: 0.58, noseExp: 1.7, beltR: 0.95, tailX: -1.8, tailDrop: 0.1, clear: 0.2,
    frontExp: 1.25, rearExp: 1.5, topW: 0.66 }, P);
  const c0 = Object.assign({ front: 0.66, roofFront: 0.08, roofRear: -1.15, rear: -1.9, roofH: 1.3 }, P.cabin || {});
  const cabin = Object.assign({ sideFront: c0.front - 0.24, sideRear: c0.rear + 0.28, bPillar: (c0.roofFront + c0.roofRear) / 2 + 0.05, topW: q.topW }, c0);
  const L = q.len ?? 2.25;
  return {
    halfLen: L,
    width(x) {
      const t = Math.abs(x) / L, p = x > 0 ? q.pf : q.pr;
      return q.w * Math.pow(Math.max(0, 1 - Math.pow(t, p)), 1 / p);
    },
    belt(x) {
      if (x >= q.cowlX) { const t = (x - q.cowlX) / (L - q.cowlX); return q.beltF - (q.beltF - q.noseH) * Math.pow(t, q.noseExp); }
      if (x >= q.tailX) return q.beltF + (q.beltR - q.beltF) * (q.cowlX - x) / (q.cowlX - q.tailX);
      const t = (q.tailX - x) / (L + q.tailX); return q.beltR - q.tailDrop * t * t;
    },
    bottom(x) {
      let b = q.clear;
      if (x > L - 0.4) b += (x - L + 0.4) * 0.45;
      if (x < -L + 0.3) b += (-L + 0.3 - x) * 0.4;
      for (const wx of [1.3, -1.3]) {
        const d = Math.abs(x - wx), r = 0.4;
        if (d < r) b = Math.max(b, 0.33 + Math.sqrt(r * r - d * d));
      }
      return b;
    },
    cabin,
    roof(x) {
      const c = this.cabin, belt = this.belt(x);
      if (x > c.roofFront) { const t = (x - c.roofFront) / (c.front - c.roofFront); return belt + (c.roofH - belt) * (1 - Math.pow(t, q.frontExp)); }
      if (x < c.roofRear) { const t = (c.roofRear - x) / (c.roofRear - c.rear); return belt + (c.roofH - belt) * (1 - Math.pow(t, q.rearExp)); }
      const m = (x - (c.roofFront + c.roofRear) / 2) / ((c.roofFront - c.roofRear) / 2);
      return c.roofH - 0.02 * m * m;
    },
  };
}
const CAR_SHAPE = makeCarShape();

// 断面（ring）を前後に並べてつなぐ。uvFn(x, k) で UV、pickGroup でマテリアルを塗り分け
function loft(stations, ringFn, ringN, closed, uvFn, pickGroup) {
  const pos = [], uv = [], idx = [[], []];
  for (const x of stations) ringFn(x).forEach(([y, z], k) => { pos.push(x * U, y * U, z * U); uv.push(...uvFn(x, k)); });
  for (let i = 0; i < stations.length - 1; i++) {
    for (let j = 0; j < (closed ? ringN : ringN - 1); j++) {
      const j2 = (j + 1) % ringN;
      const a = i * ringN + j, b = i * ringN + j2, c = (i + 1) * ringN + j, d = (i + 1) * ringN + j2;
      const g = pickGroup ? pickGroup((stations[i] + stations[i + 1]) / 2, j, ringN) : 0;
      idx[g].push(a, c, b, b, c, d);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  geo.setIndex([...idx[0], ...idx[1]]);
  geo.addGroup(0, idx[0].length, 0);
  geo.addGroup(idx[0].length, idx[1].length, 1);
  geo.computeVertexNormals();
  return geo;
}
const carU = (x) => (x + CAR_SHAPE.halfLen) / (CAR_SHAPE.halfLen * 2);

// 車体：断面は下（v=0）→右側面（v=0.25）→屋根側（v=0.5）→左側面（v=0.75）の順
function buildBodyGeo(S) {
  const stations = [];
  for (let x = -S.halfLen; x <= S.halfLen + 1e-6; x += 0.15) stations.push(Math.max(-S.halfLen, Math.min(S.halfLen, x)));
  stations.push(S.halfLen);
  const N = 20, n = 5;
  return loft(stations, (x) => {
    const hw = S.width(x) / 2, b = S.bottom(x), h = S.belt(x);
    const yc = (b + h) / 2, hh = (h - b) / 2;
    const pts = [];
    for (let k = 0; k < N; k++) {
      const th = -Math.PI / 2 + (k / N) * Math.PI * 2;
      const c = Math.cos(th), s = Math.sin(th);
      const zz = Math.sign(c) * Math.pow(Math.abs(c), 2 / n), yy = Math.sign(s) * Math.pow(Math.abs(s), 2 / n);
      pts.push([yc + hh * yy, hw * zz * (1 - 0.06 * Math.max(0, yy))]);
    }
    return pts;
  }, N, true, (x, k) => [carU(x), k / N], null);
}
const carBodyGeo = buildBodyGeo(CAR_SHAPE);
// キャビン：ガラス（グループ 0）と塗装（グループ 1：ルーフ・ピラー）
function buildCabinGeo(S) {
  const c = S.cabin, stations = [];
  for (let x = c.rear; x <= c.front + 1e-6; x += 0.1) stations.push(Math.min(c.front, x));
  stations.push(c.front);
  const N = 12;
  const sideFront = c.sideFront ?? 0.42, sideRear = c.sideRear ?? -1.62, bPillar = c.bPillar ?? -0.48;
  return loft(stations, (x) => {
    const belt = S.belt(x) - 0.01, top = S.roof(x);
    const wb = S.width(x) / 2 * 0.9, wt = S.width(x) / 2 * (c.topW ?? 0.66);
    const pts = [];
    for (let k = 0; k < N; k++) {
      const ph = (k / (N - 1)) * Math.PI;
      const s = Math.sin(ph), cc = Math.cos(ph);
      pts.push([belt + (top - belt) * Math.pow(s, 0.35), cc * (wt + (wb - wt) * (1 - Math.pow(s, 0.6)))]);
    }
    return pts;
  }, N, false, (x, k) => [carU(x), 0.4 + 0.2 * k / (N - 1)], (x, j, per) => {
    const t = Math.abs((j + 0.5) / (per - 1) * 2 - 1);
    if (t < 0.62) return x <= c.roofFront && x >= c.roofRear ? 1 : 0;
    if (x > sideFront || x < sideRear) return 1;
    if (Math.abs(x - bPillar) < 0.05) return 1;
    return 0;
  });
}
const carCabinGeo = buildCabinGeo(CAR_SHAPE);
// 車種ごとの形とジオメトリ（キャッシュ）
const modelGeo = new Map();
function modelAssets(id) {
  let a = modelGeo.get(id);
  if (!a) { const S = makeCarShape(modelById(id).shape); a = { S, body: buildBodyGeo(S), cabin: buildCabinGeo(S) }; modelGeo.set(id, a); }
  return a;
}


// ===== 画像からボディのデザイン（塗装）を作る。車の形と性能は変わらない =====
// 真横から撮った車の画像の背景を取り除いて車の部分を切り出し、車体の側面に貼る
const BODY_SAMPLES = 64;
function analyzeCarImage(img) {
  const maxW = 512;
  const sc = Math.min(1, maxW / img.width);
  const w = Math.max(8, Math.round(img.width * sc)), h = Math.max(8, Math.round(img.height * sc));
  const cv = document.createElement('canvas'); cv.width = w; cv.height = h;
  const g = cv.getContext('2d', { willReadFrequently: true });
  g.drawImage(img, 0, 0, w, h);
  const d = g.getImageData(0, 0, w, h).data;
  // 背景色：画像の縁の平均。縁が透明なら透明度で判定
  let br = 0, bg = 0, bb = 0, bn = 0, clear = 0;
  const edge = (x, y) => { const i = (y * w + x) * 4; if (d[i + 3] < 128) { clear++; return; } br += d[i]; bg += d[i + 1]; bb += d[i + 2]; bn++; };
  for (let x = 0; x < w; x++) { edge(x, 0); edge(x, h - 1); }
  for (let y = 0; y < h; y++) { edge(0, y); edge(w - 1, y); }
  const useAlpha = clear > (2 * (w + h)) * 0.3;
  br /= bn || 1; bg /= bn || 1; bb /= bn || 1;
  const fg = new Uint8Array(w * h);
  for (let i = 0; i < w * h; i++) {
    const a = d[i * 4 + 3];
    if (a < 128) continue;
    if (useAlpha) { fg[i] = 1; continue; }
    const dr = d[i * 4] - br, dg = d[i * 4 + 1] - bg, db = d[i * 4 + 2] - bb;
    if (dr * dr + dg * dg + db * db > 48 * 48) fg[i] = 1;
  }
  // 列ごとの上端・下端
  const top = new Int32Array(w).fill(-1), bot = new Int32Array(w).fill(-1);
  for (let x = 0; x < w; x++) {
    let cnt = 0;
    for (let y = 0; y < h; y++) if (fg[y * w + x]) { cnt++; if (top[x] < 0) top[x] = y; bot[x] = y; }
    if (cnt < h * 0.03) { top[x] = -1; bot[x] = -1; }
  }
  let x0 = 0, x1 = w - 1;
  while (x0 < w && top[x0] < 0) x0++;
  while (x1 > x0 && top[x1] < 0) x1--;
  if (x1 - x0 < w * 0.2) return null; // 車が見つからない
  const bots = [];
  for (let x = x0; x <= x1; x++) if (bot[x] >= 0) bots.push(bot[x]);
  bots.sort((a, b) => a - b);
  const ground = bots[Math.floor(bots.length * 0.95)];
  // 上端のノイズを中央値で取り除いてから、64 点に間引く
  const tops = [];
  for (let x = x0; x <= x1; x++) tops.push(top[x] < 0 ? ground : top[x]);
  const med = tops.map((_, i) => { const win = tops.slice(Math.max(0, i - 3), i + 4).sort((a, b) => a - b); return win[win.length >> 1]; });
  const mPerPx = (CAR_SHAPE.halfLen * 2) / (x1 - x0 + 1);
  let prof = [];
  for (let k = 0; k < BODY_SAMPLES; k++) {
    const i = Math.round(k / (BODY_SAMPLES - 1) * (med.length - 1));
    prof.push(Math.max(0, (ground - med[i]) * mPerPx));
  }
  let maxTop = Math.max(...prof);
  const fix = maxTop > 1.7 ? 1.7 / maxTop : maxTop < 1.0 ? 1.0 / maxTop : 1; // 車らしい高さに収める
  prof = prof.map((v) => v * fix); maxTop *= fix;
  let topRow = h;
  for (let x = x0; x <= x1; x++) if (top[x] >= 0) topRow = Math.min(topRow, top[x]);
  // 塗装用の画像：車の範囲を切り出し、背景部分は車の色で埋める（屋根や縁に背景色が出ないように）
  const tw = 512, th = Math.max(32, Math.round(tw * (ground - topRow + 1) / (x1 - x0 + 1)));
  const out = document.createElement('canvas'); out.width = tw; out.height = th;
  const og = out.getContext('2d');
  og.drawImage(cv, x0, topRow, x1 - x0 + 1, ground - topRow + 1, 0, 0, tw, th);
  const od = og.getImageData(0, 0, tw, th);
  const sx = (x1 - x0 + 1) / tw, sy = (ground - topRow + 1) / th;
  for (let x = 0; x < tw; x++) {
    const ix = Math.min(w - 1, x0 + Math.floor(x * sx));
    if (top[ix] < 0) continue;
    const t0 = Math.min(th - 1, Math.max(0, Math.floor((top[ix] - topRow) / sy) + 2));
    const b0 = Math.max(0, Math.min(th - 1, Math.floor((bot[ix] - topRow) / sy) - 2));
    for (let y = 0; y < th; y++) {
      const src = y < t0 ? t0 : y > b0 ? b0 : -1;
      const fgHere = fg[Math.min(h - 1, topRow + Math.floor(y * sy)) * w + ix];
      if (src < 0 && fgHere) continue;
      const from = src < 0 ? (y < (t0 + b0) / 2 ? t0 : b0) : src;
      const a = (y * tw + x) * 4, b = (from * tw + x) * 4;
      od.data[a] = od.data[b]; od.data[a + 1] = od.data[b + 1]; od.data[a + 2] = od.data[b + 2]; od.data[a + 3] = 255;
    }
  }
  og.putImageData(od, 0, 0);
  // 向きの推定：キャビン（屋根の高い部分）は車の後ろ寄りにあることが多い
  let cx = 0, cw = 0;
  prof.forEach((v, k) => { const e = Math.max(0, v - maxTop * 0.7); cx += e * k; cw += e; });
  const facesLeft = cw > 0 && cx / cw > (BODY_SAMPLES - 1) / 2;
  return { image: out.toDataURL('image/jpeg', 0.85), flip: facesLeft };
}

// 画像を貼るための UV：真横から投影（u = 前後、v = 高さ）
function planarUV(geo, maxTop, flip, L = CAR_SHAPE.halfLen) {
  const pos = geo.attributes.position, uv = new Float32Array(pos.count * 2);
  for (let i = 0; i < pos.count; i++) {
    const u = (pos.getX(i) / U + L) / (2 * L);
    uv[i * 2] = flip ? 1 - u : u;
    uv[i * 2 + 1] = Math.min(1, pos.getY(i) / U / maxTop);
  }
  geo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  return geo;
}
let playerBody = (() => { try { return JSON.parse(localStorage.getItem('turbo-body')); } catch (e) { return null; } })();
function savePlayerBody() {
  try { if (playerBody) localStorage.setItem('turbo-body', JSON.stringify(playerBody)); else localStorage.removeItem('turbo-body'); }
  catch (e) { alert('画像が大きすぎて保存できませんでした（このプレイ中だけ使えます）'); }
}
const bodyImageCache = new Map(); // dataURL → { tex, ready }
function bodyImageTexture(body, onReady) {
  let c = bodyImageCache.get(body.image);
  if (!c) {
    const tex = new THREE.Texture();
    tex.encoding = THREE.sRGBEncoding;
    allTextures.push(tex);
    c = { tex, ready: false, waiting: [] };
    const im = new Image();
    im.onload = () => {
      // 当時風に少し縮小
      const cv = document.createElement('canvas'); cv.width = 256; cv.height = Math.max(16, Math.round(256 * im.height / im.width));
      cv.getContext('2d').drawImage(im, 0, 0, cv.width, cv.height);
      tex.image = cv; tex.needsUpdate = true; c.ready = true;
      applyGfx();
      c.waiting.forEach((f) => f());
    };
    im.src = body.image;
    bodyImageCache.set(body.image, c);
  }
  if (!c.ready && onReady) c.waiting.push(onReady);
  return c.tex;
}

// カラーリング（ストライプ・ゼッケン）のテクスチャ。横 = 前後、縦 = 断面の周
function liveryTexture(color, number, carbon = false) {
  return canvasTexture(512, 256, (g, w, h) => {
    const light = new THREE.Color(color).getHSL({}).l > 0.6;
    const stripe = light ? '#1e3a8a' : '#f4f4f4';
    g.fillStyle = color; g.fillRect(0, 0, w, h);
    // v → canvas の y は (1 - v) * h
    const band = (v0, v1, col) => { g.fillStyle = col; g.fillRect(0, (1 - v1) * h, w, (v1 - v0) * h); };
    band(0, 0.1, '#1b1d21'); band(0.9, 1, '#1b1d21');               // 下まわり
    band(0.455, 0.48, stripe); band(0.52, 0.545, stripe);              // 屋根・ボンネットのストライプ
    band(0.13, 0.145, stripe); band(0.855, 0.87, stripe);              // サイドのライン
    // ゼッケン（右側 v=0.25、左側 v=0.75 は上下左右が逆になる）
    for (const [v, flip] of [[0.27, false], [0.73, true]]) {
      g.save();
      g.translate(w * 0.47, (1 - v) * h);
      if (flip) g.rotate(Math.PI);
      g.scale(1, 0.28); // 側面は周方向に引き伸ばされるので縦をつぶしておく
      g.fillStyle = '#ffffff'; g.beginPath(); g.arc(0, 0, 36, 0, 7); g.fill();
      g.lineWidth = 5; g.strokeStyle = '#111'; g.stroke();
      g.fillStyle = '#111'; g.font = 'bold 48px "DotGothic16", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
      g.fillText(String(number), 0, 3);
      g.restore();
    }
    if (carbon) { // カーボンのボンネット・ルーフ（織り目）
      const y0 = (1 - 0.6) * h, y1 = (1 - 0.4) * h;
      for (let x = 0; x < w; x += 4) for (let y = y0; y < y1; y += 4) { g.fillStyle = ((x + y) / 4) % 2 ? '#1d1f23' : '#2c2f35'; g.fillRect(x, y, 4, 4); }
    }
    // ボンネットの小さなロゴ風
    g.fillStyle = 'rgba(0,0,0,.35)'; g.fillRect(w * 0.82, (1 - 0.53) * h, 18, 0.06 * h);
  }, { repeat: false, scale: 0.5 });
}

// タイヤとホイール
const tyreGeo = (() => {
  const R = CAR.wheelR / U, w = 0.235 / 2, rim = 0.235;
  const prof = [[rim, -w * 0.98], [R - 0.035, -w], [R - 0.008, -w * 0.85], [R, -w * 0.55], [R, w * 0.55], [R - 0.008, w * 0.85], [R - 0.035, w], [rim, w * 0.98]]
    .map(([r, y]) => new THREE.Vector2(r * U, y * U));
  const g = new THREE.LatheGeometry(prof, 14);
  g.rotateX(Math.PI / 2);
  return g;
})();
// ホイールの柄（タイヤのパーツごと）
const WHEEL_STYLES = {
  spoke10: { rim: '#c9ced3', spoke: '#d5dade', n: 10, sw: 8 },
  gold6: { rim: '#d4a72c', spoke: '#e0b53a', n: 6, sw: 12 },
  white5: { rim: '#f2f2f2', spoke: '#ffffff', n: 5, sw: 20 },
  mesh: { rim: '#d9dde1', spoke: '#cfd4d9', n: 24, sw: 3, cross: true },
  deep: { rim: '#eef0f2', spoke: '#1b1d20', n: 5, sw: 14, lip: 12 },
  bronze: { rim: '#8a5d30', spoke: '#a4743f', n: 7, sw: 13 },
  black10: { rim: '#2b2e33', spoke: '#25282c', n: 10, sw: 8 },
  aero: { rim: '#4a4f55', spoke: null, n: 0, sw: 0 },
};
const wheelFaceMats = {};
for (const [id, st] of Object.entries(WHEEL_STYLES)) {
  const tex = canvasTexture(128, 128, (g, w, h) => {
    g.fillStyle = '#151618'; g.fillRect(0, 0, w, h);
    g.translate(w / 2, h / 2);
    g.fillStyle = st.rim; g.beginPath(); g.arc(0, 0, 62, 0, 7); g.fill();
    g.fillStyle = '#2a2d31'; g.beginPath(); g.arc(0, 0, 54 - (st.lip || 0), 0, 7); g.fill();
    g.fillStyle = '#7d8187'; g.beginPath(); g.arc(0, 0, 44, 0, 7); g.fill(); // 奥のディスク
    g.fillStyle = '#c81e1e'; g.fillRect(-46, -20, 14, 40);                   // キャリパー
    if (st.spoke) {
      g.fillStyle = st.spoke;
      const len = 46 - (st.lip || 0);
      for (let k = 0; k < st.n; k++) {
        g.save(); g.rotate(k * Math.PI * 2 / st.n);
        if (st.cross) { g.rotate(0.35); g.fillRect(-st.sw / 2, 10, st.sw, len); g.rotate(-0.7); } // メッシュ：交差するスポーク
        g.fillRect(-st.sw / 2, 10, st.sw, len); g.restore();
      }
      g.beginPath(); g.arc(0, 0, 14, 0, 7); g.fill();
    } else { // エコ：空力カバー
      g.fillStyle = '#5c636b'; g.beginPath(); g.arc(0, 0, 54, 0, 7); g.fill();
      g.strokeStyle = '#7b838c'; g.lineWidth = 4;
      for (let k = 0; k < 4; k++) { g.beginPath(); g.arc(0, 0, 18 + k * 9, k, k + 2); g.stroke(); }
    }
    g.fillStyle = '#333'; g.beginPath(); g.arc(0, 0, 5, 0, 7); g.fill();
  }, { repeat: false, scale: 0.5 });
  wheelFaceMats[id] = new THREE.MeshPhongMaterial({ map: tex, shininess: 60, specular: 0x555555 });
}
const wheelFaceGeo = new THREE.CircleGeometry(0.235 * U, 14);
const tyreMat = new THREE.MeshLambertMaterial({ color: 0x1c1c1e, side: THREE.DoubleSide });

function makeWheel(outward, tyreId = 'sport', wheelId = 'spoke10') {
  const spin = new THREE.Group();
  const vis = new THREE.Group();
  vis.scale.z = outward; // 左右で外側の向きを反転
  spin.add(vis);
  const tyre = new THREE.Mesh(tyreGeo, tyreMat);
  if (tyreId === 'rally') tyre.scale.set(1.04, 1.04, 1.2);       // ゴツい太めのタイヤ
  if (tyreId === 'hgrip') tyre.scale.set(1, 1, 1.12);            // 幅広
  vis.add(tyre);
  const face = new THREE.Mesh(wheelFaceGeo, wheelFaceMats[wheelId] || wheelFaceMats.spoke10);
  face.position.z = 0.1 * U * tyre.scale.z;
  vis.add(face);
  return spin;
}

const glassMat = new THREE.MeshPhongMaterial({ color: 0x141c26, specular: 0x666666, shininess: 90, envMap: reflTex, combine: THREE.MixOperation, reflectivity: 0.5 });
shinyMats.push([glassMat, 1.6]);
const trimMat = new THREE.MeshLambertMaterial({ color: 0x15171a });
const chromeMat = new THREE.MeshPhongMaterial({ color: 0xcccccc, envMap: reflTex, combine: THREE.MixOperation, reflectivity: 0.8 });
const lightMat = new THREE.MeshPhongMaterial({ color: 0xd9e0e8, emissive: 0x9aa6b8, specular: 0xffffff, shininess: 100, envMap: reflTex, combine: THREE.MixOperation, reflectivity: 0.4 });
const tailMat = new THREE.MeshPhongMaterial({ color: 0x7a0000, emissive: NIGHT ? 0xb00000 : 0x500000, specular: 0xffffff, shininess: 100 });
const brakeLitMat = new THREE.MeshBasicMaterial({ color: 0xff2a2a });
// ヘッドライトの色（パーツ）。夜は光って見えるように強く発光させる
const headMats = new Map();
function lightColor(id) { return (PARTS.light.items.find((i) => i.id === id) || PARTS.light.items[0]).color; }
function headMat(id) {
  if (!headMats.has(id)) {
    const c = new THREE.Color(lightColor(id));
    const m = lightMat.clone();
    m.emissive = NIGHT ? c.clone() : c.clone().lerp(new THREE.Color(0x9aa6b8), 0.55).multiplyScalar(0.9);
    m.color = c.clone().lerp(new THREE.Color(0xffffff), 0.5);
    headMats.set(id, m);
  }
  return headMats.get(id);
}
// 光のにじみ（スプライト）と路面を照らす光だまり（加算合成）
const glowTex = canvasTexture(64, 64, (g, w, h) => {
  const gr = g.createRadialGradient(w / 2, h / 2, 0, w / 2, h / 2, w / 2);
  gr.addColorStop(0, 'rgba(255,255,255,1)'); gr.addColorStop(0.25, 'rgba(255,255,255,.55)'); gr.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = gr; g.fillRect(0, 0, w, h);
}, { repeat: false, scale: 1 });
const beamTex = canvasTexture(128, 128, (g, w, h) => { // 車の前に扇形に広がる光
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const t = 1 - y / h, side = Math.abs(x / w - 0.5) * 2;
    const spread = 0.25 + 0.75 * t;
    const a = Math.max(0, 1 - side / spread) * Math.sin(Math.PI * Math.min(1, t * 1.15)) ** 0.8 * (1 - t * 0.35);
    g.fillStyle = `rgba(255,255,255,${a.toFixed(3)})`; g.fillRect(x, y, 1, 1);
  }
}, { repeat: false, scale: 1 });
// 加算合成の光だまり（フォグを掛けると消えてしまうので掛けない）
const addMat = (map, color, opacity) => { const m = new THREE.MeshBasicMaterial({ map, color, transparent: true, opacity, blending: THREE.AdditiveBlending, depthWrite: false, fog: false }); m.userData.retro = true; return m; };
const glowSprite = (color, opacity, sx, sy) => {
  const m = new THREE.SpriteMaterial({ map: glowTex, color, blending: THREE.AdditiveBlending, depthWrite: false, transparent: true, opacity });
  m.userData.retro = true;
  const sp = new THREE.Sprite(m); sp.scale.set(sx, sy, 1); return sp;
};
const sphereGeo = new THREE.SphereGeometry(1, 10, 6);
const plateTex = canvasTexture(256, 56, (g, w, h) => {
  g.fillStyle = '#f4f4f0'; g.fillRect(0, 0, w, h);
  g.strokeStyle = '#333'; g.lineWidth = 3; g.strokeRect(2, 2, w - 4, h - 4);
  g.fillStyle = '#222'; g.font = 'bold 36px "DotGothic16", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('TC · 01', w / 2, h / 2 + 2);
}, { repeat: false, scale: 0.5 });
const plateMat = new THREE.MeshLambertMaterial({ map: plateTex });

// ---- 市街地・都会の街並み（建物）と街灯 ----
// 建物は種類ごとに 1 つのジオメトリへまとめて描画を軽くする。夜は窓が光る
(function cityscape() {
  if (!URBAN) return;
  const town = COURSE.theme === 'town';
  // 壁のテクスチャ 1 枚 = 横 tw m × 縦 th m
  const tw = town ? 12 : 16, th = town ? 9.6 : 28.8;
  const cols = town ? 3 : 4, rows = town ? 3 : 8;
  const lit = []; // 夜に光る窓（テクスチャと発光マップで同じ配置にする）
  for (let i = 0; i < cols * rows; i++) lit.push(Math.random());
  const facade = (base, style) => {
    const W = 256, H = town ? 256 : 512;
    const win = (g, fn) => {
      for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) {
        const cw = W / cols, ch = H / rows;
        fn(g, c * cw, r * ch, cw, ch, lit[(r * cols + c + style * 5) % lit.length]);
      }
    };
    const map = canvasTexture(W, H, (g, w, h) => {
      speckle(g, w, h, base, town ? 0.12 : 0.05, 6000, 2);
      win(g, (g, x, y, cw, ch, r) => {
        if (town) { // 鎧戸つきの縦長窓とバルコニー
          g.fillStyle = ['#2f5d3a', '#6b3a22', '#2a4c78', '#7b6a3a'][style % 4];
          g.fillRect(x + cw * 0.2, y + ch * 0.18, cw * 0.14, ch * 0.62); g.fillRect(x + cw * 0.66, y + ch * 0.18, cw * 0.14, ch * 0.62);
          g.fillStyle = '#20262c'; g.fillRect(x + cw * 0.34, y + ch * 0.18, cw * 0.32, ch * 0.62);
          g.fillStyle = 'rgba(255,255,255,.18)'; g.fillRect(x + cw * 0.36, y + ch * 0.2, cw * 0.08, ch * 0.4);
          g.fillStyle = 'rgba(0,0,0,.35)'; g.fillRect(x + cw * 0.15, y + ch * 0.8, cw * 0.7, ch * 0.06);
        } else if (style === 0) { // ガラスのカーテンウォール
          const gr = g.createLinearGradient(x, y, x + cw, y + ch);
          gr.addColorStop(0, '#2f4f73'); gr.addColorStop(0.5 + r * 0.3, '#86a9cc'); gr.addColorStop(1, '#2a4566');
          g.fillStyle = gr; g.fillRect(x + 2, y + 3, cw - 4, ch - 8);
        } else if (style === 1) { // コンクリートの横連窓
          g.fillStyle = '#1d2733'; g.fillRect(x, y + ch * 0.3, cw, ch * 0.45);
          g.fillStyle = 'rgba(160,190,220,.25)'; g.fillRect(x, y + ch * 0.32, cw * 0.4, ch * 0.12);
        } else { // 黒いガラスの細い窓
          g.fillStyle = '#101418'; g.fillRect(x + cw * 0.1, y + ch * 0.1, cw * 0.8, ch * 0.78);
          g.fillStyle = 'rgba(120,140,160,.3)'; g.fillRect(x + cw * 0.12, y + ch * 0.12, cw * 0.2, ch * 0.7);
        }
      });
    }, { scale: 0.5 });
    if (!NIGHT) return { map };
    const emissiveMap = canvasTexture(W, H, (g, w, h) => {
      g.fillStyle = '#000'; g.fillRect(0, 0, w, h);
      win(g, (g, x, y, cw, ch, r) => {
        if (r > (town ? 0.55 : 0.45)) return;
        g.fillStyle = r < 0.12 ? '#b8d4ff' : r < 0.3 ? '#ffd9a0' : '#ffbe73';
        if (town) g.fillRect(x + cw * 0.34, y + ch * 0.18, cw * 0.32, ch * 0.62);
        else if (style === 1) g.fillRect(x, y + ch * 0.3, cw, ch * 0.45);
        else g.fillRect(x + cw * 0.1, y + ch * 0.1, cw * 0.8, ch * 0.78);
      });
    }, { scale: 0.5 });
    return { map, emissiveMap };
  };
  const variants = (town
    ? [['#e9dcc0', 0], ['#d79b6f', 1], ['#f2e8d6', 2], ['#c9a46a', 3], ['#e3b7a0', 1]]
    : [['#5d6c7c', 0], ['#a3a7ab', 1], ['#3a4148', 2], ['#8b97a3', 0], ['#c2b8a8', 1]]
  ).map(([base, style]) => {
    const t = facade(base, style);
    const mat = new THREE.MeshLambertMaterial({ map: t.map });
    if (NIGHT) { mat.emissive = new THREE.Color(0xffffff); mat.emissiveMap = t.emissiveMap; mat.color = new THREE.Color(0x8a93a6); }
    return { mat, pos: [], nrm: [], uv: [], idx: [] };
  });
  const roof = { mat: new THREE.MeshLambertMaterial({ color: town ? 0xb4664a : 0x4b5057 }), pos: [], nrm: [], uv: [], idx: [] };
  const quad = (b, ps, n, uvs) => {
    const v0 = b.pos.length / 3;
    for (const p of ps) b.pos.push(...p);
    for (let i = 0; i < 4; i++) b.nrm.push(...n);
    b.uv.push(...uvs);
    b.idx.push(v0, v0 + 1, v0 + 2, v0, v0 + 2, v0 + 3);
  };
  const placed = []; // 置いた建物（重なり判定用の回転した長方形）
  const sep = (o, q) => {
    for (const ax of [o.a, o.a + Math.PI / 2, q.a, q.a + Math.PI / 2]) {
      const c = Math.cos(ax), s = Math.sin(ax);
      const proj = (b) => Math.abs(Math.cos(b.a) * c + Math.sin(b.a) * s) * b.hw + Math.abs(-Math.sin(b.a) * c + Math.cos(b.a) * s) * b.hd;
      if (Math.abs((o.x - q.x) * c + (o.y - q.y) * s) >= proj(o) + proj(q)) return true;
    }
    return false;
  };
  const hits = (o) => placed.some((q) => Math.hypot(o.x - q.x, o.y - q.y) < o.r + q.r && !sep(o, q));
  const clearOfRoad = (o) => {
    const c = Math.cos(o.a), s = Math.sin(o.a);
    for (let i = -2; i <= 2; i++) for (let j = -2; j <= 2; j++) {
      const lx = o.hw * i / 2, ly = o.hd * j / 2;
      if (track.clearance(o.x + lx * c - ly * s, o.y + lx * s + ly * c, null, 0).other < RAIL_OFF + 0.5 * U) return false;
    }
    return true;
  };
  const addBuilding = (o, h) => {
    const b = variants[(Math.random() * variants.length) | 0];
    const c = Math.cos(o.a), s = Math.sin(o.a);
    const corner = (lx, ly) => [o.x + lx * c - ly * s, o.y + lx * s + ly * c];
    const cs = [corner(-o.hw, -o.hd), corner(o.hw, -o.hd), corner(o.hw, o.hd), corner(-o.hw, o.hd)];
    const y0 = -3, y1 = h * U;
    for (let k = 0; k < 4; k++) {
      const p = cs[k], q = cs[(k + 1) % 4];
      const len = Math.hypot(q[0] - p[0], q[1] - p[1]) / U;
      const nx = (q[1] - p[1]) / (len * U), nz = -(q[0] - p[0]) / (len * U);
      const u1 = Math.round(len / (tw / cols)) * (1 / cols) || 1 / cols, v1 = h / th;
      quad(b, [[p[0], y0, p[1]], [p[0], y1, p[1]], [q[0], y1, q[1]], [q[0], y0, q[1]]], [nx, 0, nz], [0, 0, 0, v1, u1, v1, u1, 0]);
    }
    quad(roof, cs.map((p) => [p[0], y1, p[1]]).reverse(), [0, 1, 0], [0, 0, 1, 0, 1, 1, 0, 1]);
    placed.push(o);
  };
  // 道に沿って両側に建物を並べる（奥にもう 1〜2 列）
  const rowsDef = town
    ? [{ gap: 0.6, w: [7, 13], d: [8, 12], h: [7, 16], floor: 3.2 }, { gap: 13, w: [8, 14], d: [8, 12], h: [10, 19], floor: 3.2 }]
    : [{ gap: 1.5, w: [16, 32], d: [16, 26], h: [22, 70], floor: 3.6 }, { gap: 30, w: [20, 36], d: [20, 32], h: [45, 150], floor: 3.6 }, { gap: 64, w: [24, 40], d: [24, 36], h: [60, 190], floor: 3.6 }];
  for (const row of rowsDef) for (const side of [-1, 1]) {
    let i = (Math.random() * 10) | 0;
    while (i < track.N) {
      const w = rnd(...row.w), d = rnd(...row.d);
      const h = Math.max(2, Math.round(rnd(...row.h) / row.floor)) * row.floor;
      const p = track.pts[i], a = track.tangents[i];
      const off = (RAIL_OFF + row.gap * U + d * U / 2) * side;
      const o = { x: p[0] - Math.sin(a) * off, y: p[1] + Math.cos(a) * off, a, hw: w * U / 2, hd: d * U / 2 };
      o.r = Math.hypot(o.hw, o.hd);
      if (clearOfRoad(o) && !hits(o)) addBuilding(o, h);
      i += Math.round((w + (town ? 0.3 : rnd(2, 8))) * U / SAMPLE_SPACING);
    }
  }
  for (const b of [...variants, roof]) {
    if (!b.idx.length) continue;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(b.pos, 3));
    g.setAttribute('normal', new THREE.Float32BufferAttribute(b.nrm, 3));
    g.setAttribute('uv', new THREE.Float32BufferAttribute(b.uv, 2));
    g.setIndex(b.idx);
    scene.add(new THREE.Mesh(g, b.mat));
  }
})();

// 街灯（市街地はいつも、サーキットは夜だけ）。夜は路面に光だまりができる
(function streetLights() {
  if (!URBAN && !NIGHT) return;
  const spots = [];
  const step = (URBAN ? 34 : 60) * U;
  for (const side of [-1, 1]) {
    for (let d = side > 0 ? 0 : step / 2; d < track.length; d += step) {
      const i = Math.round(d / SAMPLE_SPACING) % track.N;
      if (!URBAN && !track.rail[side][i]) continue;
      const p = track.pts[i], a = track.tangents[i];
      const off = (URBAN ? ROAD_HALF + 0.8 * U : RAIL_OFF + 1.2 * U) * side;
      const x = p[0] - Math.sin(a) * off, y = p[1] + Math.cos(a) * off;
      if (track.clearance(x, y, i, 25).other < Math.abs(off) - 0.3 * U) continue;
      spots.push({ x, y, a, side });
    }
  }
  if (!spots.length) return;
  const poleH = 8 * U, arm = 2.2 * U;
  const poleMat = new THREE.MeshLambertMaterial({ color: URBAN && COURSE.theme === 'town' ? 0x2b3a33 : 0x7c838a });
  const headMat = new THREE.MeshBasicMaterial({ color: NIGHT ? (COURSE.theme === 'town' ? 0xffd08a : 0xf2f6ff) : 0xb9c2cc });
  const parts = [
    [new THREE.CylinderGeometry(0.1 * U, 0.14 * U, poleH, 6), poleMat, (m, s) => m.makeTranslation(0, poleH / 2, 0)],
    [new THREE.BoxGeometry(0.12 * U, 0.12 * U, arm), poleMat, (m, s) => m.makeTranslation(0, poleH, -s * arm / 2)],
    [new THREE.BoxGeometry(0.5 * U, 0.15 * U, 0.9 * U), headMat, (m, s) => m.makeTranslation(0, poleH - 0.1 * U, -s * arm)],
  ];
  const M = new THREE.Matrix4(), L = new THREE.Matrix4();
  for (const [geo, mat, local] of parts) {
    const im = new THREE.InstancedMesh(geo, mat, spots.length);
    spots.forEach((sp, k) => {
      M.makeRotationY(-sp.a); M.setPosition(sp.x, 0, sp.y);
      local(L, sp.side); im.setMatrixAt(k, M.clone().multiply(L));
    });
    scene.add(im);
  }
  for (const sp of spots) obstacles.push({ type: 'circle', x: sp.x, y: sp.y, r: 0.2 * U });
  if (!NIGHT) return;
  const col = COURSE.theme === 'town' ? 0xffb35c : URBAN ? 0xcfdcff : 0xe8eeff;
  const pool = new THREE.PlaneGeometry(16 * U, 16 * U); pool.rotateX(-Math.PI / 2);
  const pm = new THREE.InstancedMesh(pool, addMat(glowTex, col, 0.7), spots.length);
  pm.renderOrder = 1;
  spots.forEach((sp, k) => {
    // 光の中心はアームの先（道の上）
    const x = sp.x + Math.sin(sp.a) * arm * sp.side, y = sp.y - Math.cos(sp.a) * arm * sp.side;
    M.makeTranslation(x, 2, y); pm.setMatrixAt(k, M);
    const g = glowSprite(col, 0.85, 3.2 * U, 2.2 * U); g.position.set(x, poleH - 0.4 * U, y); scene.add(g);
  });
  scene.add(pm);
})();

// car.parts（パーツ）と car.body（画像のボディ）に合わせて車を組み立てる
function makeCarMesh(car, target = scene, onTexReady = null) {
  const parts = car.parts || DEFAULT_PARTS;
  const bodyImg = car.body || null;
  const { S, body: modelBodyGeo, cabin: modelCabinGeo } = modelAssets(car.model || 'hayate');
  const root = new THREE.Group();
  const body = new THREE.Group();
  root.add(body);
  const carbon = parts.body === 'carbon';
  const head = headMat(parts.light);
  const paint = new THREE.MeshPhongMaterial({
    map: liveryTexture(car.color, car.id + 1, carbon), specular: 0x555555, shininess: 70,
    envMap: reflTex, combine: THREE.MixOperation, reflectivity: GFX_MODES[gfxName].shine,
  });
  shinyMats.push([paint, 1]);
  const mats = [paint];
  const mesh = (geo, mat) => { const m = new THREE.Mesh(geo, mat); body.add(m); return m; };
  const blob = (mat, x, y, z, sx, sy, sz, ry = 0) => {
    const m = mesh(sphereGeo, mat);
    m.position.set(x * U, y * U, z * U); m.scale.set(sx * U, sy * U, sz * U); m.rotation.y = ry;
    return m;
  };
  const box = (mat, x, y, z, sx, sy, sz) => {
    const m = mesh(new THREE.BoxGeometry(sx * U, sy * U, sz * U), mat);
    m.position.set(x * U, y * U, z * U);
    return m;
  };
  // 車体とキャビン
  let bodyGeo = modelBodyGeo, cabinGeo = modelCabinGeo;
  if (bodyImg) {
    // 画像を真横から車体に貼る（窓はガラスのまま）
    const imgMat = new THREE.MeshPhongMaterial({
      map: bodyImageTexture(bodyImg, onTexReady), specular: 0x666666, shininess: 50,
      envMap: reflTex, combine: THREE.MixOperation, reflectivity: GFX_MODES[gfxName].shine * 0.6,
    });
    shinyMats.push([imgMat, 0.6]);
    mats.push(imgMat);
    const maxTop = Math.max(S.cabin.roofH, 1);
    bodyGeo = planarUV(bodyGeo.clone(), maxTop, bodyImg.flip, S.halfLen);
    cabinGeo = planarUV(cabinGeo.clone(), maxTop, bodyImg.flip, S.halfLen);
    mesh(bodyGeo, imgMat);
    mesh(cabinGeo, [glassMat, imgMat]);
  } else {
    mesh(bodyGeo, paint);
    mesh(cabinGeo, [glassMat, paint]);
  }
  const trimPaint = bodyImg ? trimMat : paint;
  const L = S.halfLen;
  for (const s of [-1, 1]) {
    const hx = L - 0.28, hz = s * (S.width(hx) / 2 - 0.2);
    blob(trimMat, hx - 0.01, S.belt(hx) - 0.065, hz, 0.21, 0.05, 0.19, s * 0.35);
    blob(head, hx + 0.01, S.belt(hx) - 0.06, hz, 0.19, 0.035, 0.16, s * 0.35);
    const tx = -L + 0.12, tz = s * (S.width(tx) / 2 - 0.2);
    blob(tailMat, tx, S.belt(tx) - 0.07, tz, 0.08, 0.05, 0.22, -s * 0.25);
    const mx = Math.min(0.5, S.cabin.front - 0.1), mz = s * (S.width(mx) / 2 + 0.05);
    blob(trimPaint, mx, S.belt(mx) + 0.08, mz, 0.09, 0.05, 0.075);
  }
  const brakeLights = [-1, 1].map((s) => {
    const tx = -L + 0.11, tz = s * (S.width(tx) / 2 - 0.2);
    const m = blob(brakeLitMat, tx, S.belt(tx) - 0.07, tz, 0.081, 0.051, 0.221, -s * 0.25);
    m.visible = false;
    return m;
  });
  blob(trimMat, L - 0.13, 0.42, 0, 0.12, 0.09, 0.42);
  blob(trimMat, L - 0.25, 0.3, 0, 0.18, 0.05, 0.6);
  box(trimMat, -L + 0.2, 0.24, 0, 0.35, 0.06, 1.1);
  const plate = mesh(new THREE.PlaneGeometry(0.5 * U, 0.11 * U), plateMat);
  plate.position.set((-L - 0.012) * U, 0.52 * U, 0); plate.rotation.y = -Math.PI / 2;

  // ---- エアロ ----
  const wingMat = carbon ? trimMat : trimPaint;
  if (parts.body === 'wing') {
    const wx = -L + 0.33, base = S.belt(wx);
    for (const s of [-1, 1]) box(trimMat, wx, base + 0.14, s * 0.5, 0.12, 0.28, 0.04);
    box(wingMat, wx - 0.05, base + 0.3, 0, 0.34, 0.035, 1.66);
    for (const s of [-1, 1]) box(trimMat, wx - 0.05, base + 0.27, s * 0.84, 0.4, 0.14, 0.02);
  }
  let lift = 0;
  if (parts.body === 'aero') {
    lift = -0.05; // 車高を下げる
    box(trimMat, L - 0.13, 0.16, 0, 0.3, 0.03, 1.7);                                 // フロントのリップ
    for (const s of [-1, 1]) box(trimMat, 0, 0.2, s * (S.width(0) / 2 - 0.02), 2.6, 0.08, 0.05); // サイドスカート
    box(trimMat, -L + 0.1, 0.2, 0, 0.2, 0.04, 1.4);
  }
  if (carbon) box(trimMat, L - 0.3, 0.22, 0, 0.3, 0.025, 1.5);                     // カーボンのリップ
  // ---- 車種ごとの装備 ----
  const modelId = car.model || 'hayate';
  if (modelId === 'mossgrove') { // ラリー用の補助ライトと泥よけ
    for (const z of [-0.55, -0.2, 0.2, 0.55]) { blob(trimMat, L - 0.02, 0.56, z, 0.05, 0.1, 0.1); blob(head, L + 0.02, 0.56, z, 0.02, 0.085, 0.085); }
    for (const x of [1.3, -1.3]) for (const sd of [-1, 1]) box(trimMat, x - 0.45, 0.2, sd * (S.width(x - 0.45) / 2 - 0.08), 0.02, 0.22, 0.22);
  }
  if (modelId === 'brenner') { // ルーフレール
    const c = S.cabin, len = c.roofFront - c.roofRear + 0.3, z = S.width((c.roofFront + c.roofRear) / 2) / 2 * c.topW * 0.85;
    for (const sd of [-1, 1]) box(chromeMat, (c.roofFront + c.roofRear) / 2, c.roofH + 0.04, sd * z, len, 0.03, 0.04);
  }
  if (modelId === 'kodiak') { // ボンネットのスクープとクロームのバンパー
    box(trimMat, 0.7, S.belt(0.7) + 0.05, 0, 0.5, 0.1, 0.42);
    box(chromeMat, L - 0.04, 0.4, 0, 0.06, 0.08, S.width(L - 0.2) * 0.9);
    box(chromeMat, -L + 0.06, 0.4, 0, 0.06, 0.08, S.width(-L + 0.2) * 0.9);
  }
  if (modelId === 'arcadia') { // ドア後ろのエアインテークとエンジンのルーバー
    for (const sd of [-1, 1]) blob(trimMat, -0.75, 0.62, sd * (S.width(-0.75) / 2 - 0.02), 0.35, 0.1, 0.05);
    for (let k = 0; k < 5; k++) box(trimMat, -1.2 - k * 0.12, S.belt(-1.2 - k * 0.12) + 0.005, 0, 0.05, 0.02, 0.9);
  }
  // ---- エンジン（ボンネットの見た目）----
  const hoodX = 1.25, hoodY = S.belt(hoodX);
  if (parts.engine === 'v8') blob(trimPaint, hoodX, hoodY, 0, 0.5, 0.07, 0.32);          // パワーバルジ
  if (parts.engine === 'turbo') {
    box(trimMat, hoodX + 0.1, hoodY + 0.005, 0, 0.32, 0.025, 0.42);                     // インタークーラーのダクト
    for (const s of [-1, 1]) box(trimMat, hoodX - 0.2, hoodY - 0.01, s * 0.45, 0.2, 0.025, 0.14);
  }
  if (parts.engine === 'na') blob(trimMat, S.cabin.roofFront - 0.25, S.cabin.roofH + 0.01, 0, 0.28, 0.06, 0.18); // ルーフのエアスクープ
  // ---- マフラー ----
  const pipe = (z, r, len = 0.12) => {
    const ex = mesh(new THREE.CylinderGeometry(r * U, r * U, len * U, 10, 1, true), chromeMat);
    ex.rotation.z = Math.PI / 2; ex.position.set((-L + 0.05 - (len - 0.12) / 2) * U, 0.27 * U, z * U);
    const hole = mesh(new THREE.CircleGeometry(r * 0.8 * U, 10), trimMat);
    hole.rotation.y = -Math.PI / 2; hole.position.set((-L + 0.05 - len / 2 - 0.005) * U, 0.27 * U, z * U);
  };
  if (parts.muffler === 'std') for (const s of [-1, 1]) pipe(s * 0.45, 0.04);
  if (parts.muffler === 'sport') for (const s of [-1, 1]) pipe(s * 0.45, 0.06, 0.16);
  if (parts.muffler === 'straight') pipe(0, 0.085, 0.2);
  if (parts.muffler === 'dual') for (const s of [-1, 1]) { pipe(s * 0.36, 0.045, 0.15); pipe(s * 0.5, 0.045, 0.15); }

  const wheels = [], steerPivots = [];
  const wx = CAR.wheelbase / 2, wz = CAR.track / 2;
  for (const [x, z, front] of [[wx, -wz, true], [wx, wz, true], [-wx, -wz, false], [-wx, wz, false]]) {
    const pivot = new THREE.Group();
    pivot.position.set(x, CAR.wheelR, z);
    root.add(pivot);
    const w = makeWheel(z > 0 ? 1 : -1, parts.tyre, parts.wheel);
    pivot.add(w);
    wheels.push(w);
    if (front) steerPivots.push(pivot);
  }
  // 丸い影（PS 時代の車の影）
  const contact = new THREE.Mesh(new THREE.PlaneGeometry(CAR.length * 1.2, CAR.width * 1.5),
    new THREE.MeshBasicMaterial({ map: contactTex, transparent: true, opacity: 0.75, depthWrite: false }));
  contact.rotation.x = -Math.PI / 2; contact.position.y = 0.4;
  root.add(contact);
  // 夜：ヘッドライトとテールランプが光り、前の路面を照らす
  if (NIGHT) {
    const lc = lightColor(parts.light);
    if (target === scene) {
      const beam = new THREE.Mesh(new THREE.PlaneGeometry(14 * U, 26 * U), addMat(beamTex, lc, 0.85));
      beam.rotation.x = -Math.PI / 2; beam.rotation.z = -Math.PI / 2; beam.position.set((L + 12.5) * U, 2, 0);
      beam.renderOrder = 2;
      root.add(beam);
    }
    for (const s of [-1, 1]) {
      const hx = L - 0.2, hz = s * (S.width(hx) / 2 - 0.2);
      const hg = glowSprite(lc, 0.9, 1.3 * U, 0.9 * U); hg.position.set((hx + 0.15) * U, (S.belt(hx) - 0.06) * U, hz * U);
      body.add(hg);
      const tx = -L + 0.05, tz = s * (S.width(tx) / 2 - 0.2);
      const tg = glowSprite(0xff2020, 0.7, 0.7 * U, 0.5 * U); tg.position.set(tx * U, (S.belt(tx) - 0.07) * U, tz * U);
      body.add(tg);
    }
  }
  body.position.y = lift * U;
  target.add(root);
  return { root, body, wheels, steerPivots, brakeLights, mats, bodyY: lift * U, spin: 0, roll: 0, pitch: 0, lastVf: 0, acc: 0 };
}
// 作り直すときに古いメッシュを片付ける
function disposeCarMesh(m) {
  m.root.parent?.remove(m.root);
  for (let i = shinyMats.length - 1; i >= 0; i--) if (m.mats.includes(shinyMats[i][0])) shinyMats.splice(i, 1);
}

const carMeshes = new Map();
function syncCarMeshes() {
  for (const car of game.cars) if (!carMeshes.has(car.id)) { const m = makeCarMesh(car); retroize(m.root); carMeshes.set(car.id, m); }
}

function updateCarMesh(car, dt) {
  const m = carMeshes.get(car.id);
  const fx = Math.cos(car.angle), fy = Math.sin(car.angle);
  const vf = car.vx * fx + car.vy * fy;
  const k = 1 - Math.exp(-6 * dt);
  const accel = dt > 0 ? (vf - m.lastVf) / dt : 0;
  m.lastVf = vf;
  m.acc += (accel - m.acc) * k;
  const latG = car.yaw * vf / G;
  m.roll += (Math.max(-0.06, Math.min(0.06, latG * 0.035)) - m.roll) * k;
  m.pitch += (Math.max(-0.035, Math.min(0.035, m.acc / G * 0.025)) - m.pitch) * k;
  const rough = SURFACES[car.surface].rough * Math.min(1, Math.abs(vf) / (15 * U));
  m.root.position.set(car.x, 0, car.y);
  m.root.rotation.y = -car.angle;
  m.body.rotation.set(m.roll, 0, m.pitch);
  m.body.position.y = m.bodyY + (rough ? (Math.random() - 0.5) * 0.25 * rough : 0);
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



// ---- スピード感：集中線（HUD に描く）----
function speedFx() {
  const p = game.player;
  if (!p || game.state !== 'race' || CAM_MODES[game.camMode] === 'top') return 0;
  return Math.max(0, Math.min(1, (p.speed * 0.36 - 90) / 90)); // 90km/h から出始め、180km/h で最大
}
function drawSpeedLines(k) {
  if (k <= 0) return;
  const cx = W / 2, cy = H * 0.45, R = Math.hypot(W, H) * 0.6;
  ctx.save();
  const n = Math.round(14 + 40 * k);
  for (let i = 0; i < n; i++) {
    const a = Math.random() * Math.PI * 2;
    const r0 = R * rnd(0.42, 0.62), wid = rnd(0.004, 0.012);
    ctx.fillStyle = `rgba(255,255,255,${(0.12 + 0.28 * k) * rnd(0.4, 1)})`;
    ctx.beginPath();
    ctx.moveTo(cx + Math.cos(a) * r0, cy + Math.sin(a) * r0);
    ctx.lineTo(cx + Math.cos(a - wid) * R, cy + Math.sin(a - wid) * R);
    ctx.lineTo(cx + Math.cos(a + wid) * R, cy + Math.sin(a + wid) * R);
    ctx.closePath(); ctx.fill();
  }
  ctx.restore();
}

// ---- 太陽とレンズフレア（HUD に描く）----
const _sunV = new THREE.Vector3(), _camDir = new THREE.Vector3();
function drawSunAndFlare() {
  if (NIGHT) return;
  _sunV.copy(SUN_DIR).multiplyScalar(3500 * U).add(camera.position).project(camera);
  camera.getWorldDirection(_camDir);
  if (_camDir.dot(SUN_DIR) <= 0 || _sunV.z > 1) return;
  const sx = (_sunV.x * 0.5 + 0.5) * W, sy = (-_sunV.y * 0.5 + 0.5) * H;
  if (sx < -200 || sx > W + 200 || sy < -200 || sy > H + 200) return;
  ctx.save();
  ctx.globalCompositeOperation = 'lighter';
  const glow = ctx.createRadialGradient(sx, sy, 0, sx, sy, 90);
  glow.addColorStop(0, 'rgba(255,255,235,1)'); glow.addColorStop(0.15, 'rgba(255,250,210,.9)'); glow.addColorStop(1, 'rgba(255,230,160,0)');
  ctx.fillStyle = glow; ctx.beginPath(); ctx.arc(sx, sy, 90, 0, 7); ctx.fill();
  if (GFX_MODES[gfxName].flare) {
    const cx = W / 2, cy = H / 2;
    const fade = Math.max(0, 1 - Math.hypot(sx - cx, sy - cy) / (Math.hypot(W, H) * 0.6));
    const flares = [[0.35, 26, '255,200,120', 0.35], [0.6, 12, '160,220,255', 0.45], [0.85, 40, '255,160,200', 0.2], [1.2, 18, '200,255,180', 0.35], [1.55, 60, '160,190,255', 0.15]];
    for (const [t, r, c, al] of flares) {
      const x = sx + (cx - sx) * t * 2, y = sy + (cy - sy) * t * 2;
      ctx.fillStyle = `rgba(${c},${al * fade})`;
      ctx.beginPath();
      for (let k = 0; k < 6; k++) { const an = k * Math.PI / 3 + 0.3; ctx.lineTo(x + Math.cos(an) * r, y + Math.sin(an) * r); }
      ctx.closePath(); ctx.fill();
    }
  }
  ctx.restore();
}

// =====================================================================
//  ガレージ（カスタマイズ画面）：部屋に車を置き、パーツを替えると見た目と性能値が変わる
// =====================================================================
const garage = {
  open: false, ang: 0.7, dragX: null, mesh: null, prevStats: null, tab: 'model',
  scene: new THREE.Scene(),
  cam: new THREE.PerspectiveCamera(42, 1, 0.3 * U, 200 * U),
};
(function buildGarage() {
  const gs = garage.scene;
  gs.background = new THREE.Color('#15181d');
  gs.add(new THREE.HemisphereLight(0xdfe8ff, 0x3a3630, 0.75));
  const key = new THREE.DirectionalLight(0xffffff, 0.85); key.position.set(0.4, 1, 0.6); gs.add(key);
  const rim = new THREE.DirectionalLight(0x9fc4ff, 0.35); rim.position.set(-0.6, 0.5, -0.8); gs.add(rim);
  const RW = 16 * U, RD = 12 * U, RH = 5 * U;
  // 床：コンクリート、白線、オイルのシミ
  const floorTex = canvasTexture(512, 512, (g, w, h) => {
    speckle(g, w, h, '#6e7174', 0.1, 30000, 2);
    blotches(g, w, h, ['rgba(0,0,0,.08)', 'rgba(255,255,255,.04)'], 40, 10, 40);
    g.strokeStyle = 'rgba(0,0,0,.35)'; g.lineWidth = 3;
    for (let i = 0; i <= 4; i++) { g.beginPath(); g.moveTo(i * w / 4, 0); g.lineTo(i * w / 4, h); g.stroke(); g.beginPath(); g.moveTo(0, i * h / 4); g.lineTo(w, i * h / 4); g.stroke(); }
  });
  floorTex.repeat.set(4, 3);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(RW, RD, 16, 12), new THREE.MeshLambertMaterial({ map: floorTex }));
  floor.rotation.x = -Math.PI / 2; gs.add(floor);
  // ターンテーブル
  const tt = new THREE.Mesh(new THREE.CylinderGeometry(3.2 * U, 3.3 * U, 0.12 * U, 40), new THREE.MeshPhongMaterial({ color: 0x2a2e35, specular: 0x444444, shininess: 40 }));
  tt.position.y = 0.06 * U; gs.add(tt);
  const ring = new THREE.Mesh(new THREE.TorusGeometry(3.25 * U, 0.05 * U, 6, 48), new THREE.MeshBasicMaterial({ color: 0xffd23f }));
  ring.rotation.x = Math.PI / 2; ring.position.y = 0.12 * U; gs.add(ring);
  garage.turntable = tt;
  // 壁：波板と腰壁のライン
  const wallTex = canvasTexture(256, 256, (g, w, h) => {
    g.fillStyle = '#8f969e'; g.fillRect(0, 0, w, h);
    for (let x = 0; x < w; x += 16) { g.fillStyle = 'rgba(255,255,255,.12)'; g.fillRect(x, 0, 6, h); g.fillStyle = 'rgba(0,0,0,.12)'; g.fillRect(x + 8, 0, 6, h); }
    g.fillStyle = '#c8202a'; g.fillRect(0, h * 0.72, w, 10);
    g.fillStyle = '#3d4249'; g.fillRect(0, h * 0.76, w, h * 0.24);
  });
  wallTex.repeat.set(5, 1);
  const wallMat = new THREE.MeshLambertMaterial({ map: wallTex });
  const wall = (w, x, z, ry) => { const m = new THREE.Mesh(new THREE.PlaneGeometry(w, RH), wallMat); m.position.set(x, RH / 2, z); m.rotation.y = ry; gs.add(m); };
  wall(RW, 0, -RD / 2, 0); wall(RD, -RW / 2, 0, Math.PI / 2); wall(RD, RW / 2, 0, -Math.PI / 2); wall(RW, 0, RD / 2, Math.PI);
  // 天井の蛍光灯
  const lamp = new THREE.MeshBasicMaterial({ color: 0xf4f8ff });
  for (const x of [-4, 0, 4]) for (const z of [-2.5, 2.5]) { const l = new THREE.Mesh(new THREE.BoxGeometry(2.4 * U, 0.08 * U, 0.25 * U), lamp); l.position.set(x * U, RH - 0.2 * U, z * U); gs.add(l); }
  const ceil = new THREE.Mesh(new THREE.PlaneGeometry(RW, RD), new THREE.MeshLambertMaterial({ color: 0x2b2f35 }));
  ceil.rotation.x = Math.PI / 2; ceil.position.y = RH; gs.add(ceil);
  // 奥の壁：看板
  const signTex = canvasTexture(1024, 192, (g, w, h) => {
    g.fillStyle = '#111317'; g.fillRect(0, 0, w, h);
    g.strokeStyle = '#ffd23f'; g.lineWidth = 8; g.strokeRect(8, 8, w - 16, h - 16);
    g.fillStyle = '#ffd23f'; g.font = 'bold 110px "DotGothic16", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText('TURBO GARAGE', w / 2, h / 2 + 6);
  }, { repeat: false, scale: 0.5 });
  const sign = new THREE.Mesh(new THREE.PlaneGeometry(7 * U, 1.3 * U), new THREE.MeshBasicMaterial({ map: signTex }));
  sign.position.set(0, 3.7 * U, -RD / 2 + 0.02 * U); gs.add(sign);
  // タイヤの棚
  const shelfMat = new THREE.MeshLambertMaterial({ color: 0x4a5058 });
  const tyreM = new THREE.MeshLambertMaterial({ color: 0x1b1b1d });
  for (const sx of [-1, 1]) {
    const bx = sx * 5.6 * U, bz = -RD / 2 + 0.6 * U;
    for (const y of [0.05, 1.05, 2.05]) { const sh = new THREE.Mesh(new THREE.BoxGeometry(3 * U, 0.06 * U, 1 * U), shelfMat); sh.position.set(bx, y * U, bz); gs.add(sh); }
    for (const y of [0.05, 1.05]) for (let k = -1; k <= 1; k++) {
      const t = new THREE.Mesh(new THREE.CylinderGeometry(0.33 * U, 0.33 * U, 0.24 * U, 14), tyreM);
      t.rotation.x = Math.PI / 2; t.position.set(bx + k * 0.9 * U, (y + 0.36) * U, bz); gs.add(t);
    }
  }
  // 工具箱とジャッキ
  const tool = new THREE.Mesh(new THREE.BoxGeometry(1.4 * U, 1.0 * U, 0.6 * U), new THREE.MeshPhongMaterial({ color: 0xc8202a, specular: 0x555555 }));
  tool.position.set(-6.8 * U, 0.5 * U, 2.5 * U); gs.add(tool);
  for (let k = 0; k < 4; k++) { const dr = new THREE.Mesh(new THREE.BoxGeometry(1.3 * U, 0.02 * U, 0.02 * U), new THREE.MeshBasicMaterial({ color: 0xdddddd })); dr.position.set(-6.8 * U, (0.25 + k * 0.2) * U, 2.81 * U); gs.add(dr); }
  const jack = new THREE.Mesh(new THREE.BoxGeometry(0.4 * U, 0.15 * U, 1.1 * U), new THREE.MeshPhongMaterial({ color: 0x1e5bd8 }));
  jack.position.set(6.5 * U, 0.08 * U, 2.8 * U); gs.add(jack);
  retroize(gs);
})();

function garageRebuild() {
  if (garage.mesh) disposeCarMesh(garage.mesh);
  garage.mesh = makeCarMesh({ id: 0, color: paintColor(playerParts), model: playerModel, parts: playerParts, body: playerBody }, garage.scene);
  const m = modelById(playerModel);
  document.getElementById('gname').innerHTML = `<b>${m.maker}</b> ${m.name}`;
  garage.mesh.root.position.y = 0.12 * U;
  retroize(garage.mesh.root);
}

// ---- 性能値：実際の物理計算で測る ----
function measureTune(tune) {
  const c = new Car(0, true, 0, 0);
  c.tune = tune;
  // コーナーの立ち上がりを想定：アクセルを離した状態（ターボの過給なし）から踏む
  const run = (surface, secs, fromKmh = 0, toKmh = 160) => {
    c.angle = track.tangents[0]; c.boost = 0; c.rpm = 900; c.steer = 0;
    c.vx = Math.cos(c.angle) * fromKmh / 0.36; c.vy = Math.sin(c.angle) * fromKmh / 0.36;
    c.input = { up: true, down: false, left: false, right: false, drift: false, steer: 0 };
    let tt = null;
    for (let i = 0; i < secs * 120; i++) {
      c.surface = surface;
      const x = c.x, y = c.y;
      updateCar(c, 1 / 120, 0, false);
      c.x = x; c.y = y;
      if (tt == null && c.speed * 0.36 >= toKmh) { tt = (i + 1) / 120; if (secs > 30 && false) break; }
      if (tt != null && toKmh < 300 && secs < 30) break;
    }
    return { top: c.speed * 0.36, t: tt ?? 99 };
  };
  const tar = run('asphalt', 50), grass = run('grass', 25), mid = run('asphalt', 20, 60, 140);
  const v150 = 150 / 3.6 * U;
  const corner = PHYS.mu * tune.grip * (1 + tune.down * Math.min(1.5, (v150 / (50 * U)) ** 2)) * Math.pow(tune.mass, -0.25);
  const brake = PHYS.brake * Math.min(1.12, tune.grip) / Math.sqrt(tune.mass) / G;
  return { top: tar.top, t100: tar.t, mid: mid.t, corner, brake, off: grass.top, hit: tune.mass / tune.bump, mass: 1250 * tune.mass };
}
const STAT_ROWS = [
  { key: 'top', label: '最高速', unit: 'km/h', fmt: (v) => v.toFixed(0), min: 200, max: 300, better: 1 },
  { key: 't100', label: '0-160km/h', unit: '秒', fmt: (v) => v.toFixed(2), min: 10, max: 6.5, better: -1 },
  { key: 'mid', label: '立ち上がり', unit: '秒', fmt: (v) => v.toFixed(2), min: 8, max: 4, better: -1, note: '60→140km/h' },
  { key: 'corner', label: 'コーナリング', unit: 'G', fmt: (v) => v.toFixed(2), min: 1.1, max: 1.7, better: 1 },
  { key: 'brake', label: 'ブレーキ', unit: 'G', fmt: (v) => v.toFixed(2), min: 0.9, max: 1.3, better: 1 },
  { key: 'off', label: 'オフロード', unit: 'km/h', fmt: (v) => v.toFixed(0), min: 40, max: 130, better: 1 },
  { key: 'hit', label: '当たり強さ', unit: '', fmt: (v) => (v * 100).toFixed(0), min: 0.4, max: 1.2, better: 1 },
  { key: 'mass', label: '車重', unit: 'kg', fmt: (v) => v.toFixed(0), min: 1450, max: 1000, better: -1 },
];

// ---- UI ----
const gEl = document.getElementById('garage');
function renderGarageStats() {
  const st = measureTune(makeTune(playerParts, playerModel));
  const prev = garage.prevStats;
  document.getElementById('gstats').innerHTML = STAT_ROWS.map((r) => {
    const v = st[r.key], pct = Math.max(3, Math.min(100, (v - r.min) / (r.max - r.min) * 100));
    let diff = '';
    if (prev && Math.abs(v - prev[r.key]) > 1e-3) {
      const good = (v - prev[r.key]) * r.better * Math.sign(r.max - r.min) * (r.better < 0 ? -1 : 1) > 0;
      const d = v - prev[r.key];
      diff = `<span class="gdiff ${good ? 'up' : 'down'}">${d > 0 ? '+' : ''}${r.fmt(d)}</span>`;
    }
    return `<div class="grow"><span class="glabel">${r.label}</span><span class="gbar"><i style="width:${pct}%"></i></span><span class="gval">${r.fmt(v)}<small>${r.unit}</small>${diff}</span></div>`;
  }).join('');
  garage.prevStats = st;
}
function renderGarageList() {
  const tabs = [['model', '車種'], ...PART_CATS.map((c) => [c, PARTS[c].label]), ['image', 'ボディ画像']];
  document.getElementById('gtabs').innerHTML = tabs.map(([id, label]) => `<button data-tab="${id}" class="${garage.tab === id ? 'on' : ''}">${label}</button>`).join('');
  const list = document.getElementById('glist');
  if (garage.tab === 'image') {
    const b = playerBody;
    list.innerHTML = `
      <p class="gnote">真横から撮った車の画像を選ぶと、車の部分を切り出して車体のデザイン（塗装）として貼ります。車の形と性能は変わりません。背景が単色か透明だときれいに切り出せます。</p>
      <div class="gbtns">
        <button id="gpick">画像を選ぶ</button>
        <button id="gflip" ${b ? '' : 'disabled'}>前後を反転</button>
        <button id="greset" ${b ? '' : 'disabled'}>標準に戻す</button>
      </div>
      ${b ? `<img class="gprev" src="${b.image}" alt="読み取った画像">` : ''}
      <p class="gmsg" id="gmsg"></p>`;
    return;
  }
  if (garage.tab === 'model') {
    list.innerHTML = CAR_MODELS.map((m) => `<button class="gpart ${playerModel === m.id ? 'on' : ''}" data-model="${m.id}"><b>${m.maker} ${m.name}</b><em>${m.makerJa}（${m.country}）</em><span>${m.desc}</span></button>`).join('');
    return;
  }
  const cat = PARTS[garage.tab];
  const sw = (it) => it.color != null ? `<i class="gsw" style="background:${typeof it.color === 'number' ? '#' + it.color.toString(16).padStart(6, '0') : it.color}"></i>` : '';
  list.innerHTML = cat.items.map((it) => `<button class="gpart ${playerParts[garage.tab] === it.id ? 'on' : ''}" data-part="${it.id}"><b>${sw(it)}${it.name}</b>${it.desc ? `<span>${it.desc}</span>` : ''}</button>`).join('');
}
// ガレージの音：ドアの開け閉め、アイドリング（車種で変わる）、パーツ交換の音
function garageIdle() {
  if (garage.idle) garage.idle.stop(0.4);
  garage.idle = garage.open ? samples.play(playerModel === 'kodiak' ? 'truck_idle' : 'idle', { vol: 0.12, loop: true }) : null;
}
function garagePartSound(cat) {
  if (garage.fx) garage.fx.stop(0.2);
  const pick = { tyre: ['gear', 0.5], body: ['hatch', 0.5], engine: ['rev', 0.55, 4], muffler: ['rev', 0.55, 4], light: ['blinker', 0.6, 1.5], wheel: ['gear', 0.5], paint: ['door_close', 0.4] }[cat];
  if (!pick) return;
  garage.fx = samples.play(pick[0], { vol: pick[1], dur: pick[2] });
}
function openGarage() {
  if (!sound.ctx) sound.init();
  if (sound.ctx && sound.ctx.state === 'suspended') sound.ctx.resume();
  samples.play('door_open', { vol: 0.6 });
  setTimeout(garageIdle, 500);
  sound.startBgm('garage');
  garage.open = true;
  garage.prevStats = null;
  garageRebuild();
  renderGarageList();
  renderGarageStats();
  gEl.classList.remove('hidden');
  document.getElementById('overlay').classList.add('hidden');
}
function closeGarage() {
  garage.open = false;
  samples.play('door_close', { vol: 0.6 });
  garageIdle();
  sound.stopBgm();
  if (garage.fx) { garage.fx.stop(0.3); garage.fx = null; }
  gEl.classList.add('hidden');
  document.getElementById('overlay').classList.remove('hidden');
  camera.clearViewOffset();
  // コース上の自分の車も作り直す
  const p = game.player;
  if (p) {
    p.parts = { ...playerParts }; p.color = paintColor(playerParts); p.model = playerModel; p.tune = makeTune(playerParts, playerModel); p.body = playerBody;
    const m = carMeshes.get(p.id);
    if (m) { disposeCarMesh(m); carMeshes.delete(p.id); }
  }
}
document.getElementById('garageBtn').addEventListener('click', openGarage);
// コースと昼夜の選択（選ぶと保存してページを読み直す）
(function courseSelect() {
  const save = (k, v) => { try { localStorage.setItem(k, v); } catch (e) { /* 無視 */ } location.reload(); };
  const seg = (id, items, cur, key) => {
    const el = document.getElementById(id);
    for (const [v, label] of items) {
      const b = document.createElement('button');
      b.textContent = label;
      if (v === cur) b.className = 'on';
      b.addEventListener('click', () => { if (v !== cur) save(key, v); });
      el.appendChild(b);
    }
  };
  seg('selCourse', Object.entries(COURSES).map(([id, c]) => [id, c.ja]), COURSE_ID, 'turbo-course');
  seg('selTime', [['day', '昼'], ['night', '夜']], TIME_OF_DAY, 'turbo-time');
  document.getElementById('courseDesc').textContent = COURSE.desc;
  document.querySelector('#overlay h1').textContent = COURSE.name;
})();
document.getElementById('gclose').addEventListener('click', closeGarage);
document.getElementById('gtabs').addEventListener('click', (e) => {
  const t = e.target.closest('button'); if (!t) return;
  garage.tab = t.dataset.tab; renderGarageList();
});
const gFile = document.getElementById('gfile');
document.getElementById('glist').addEventListener('click', (e) => {
  const t = e.target.closest('button'); if (!t) return;
  if (t.dataset.model) {
    playerModel = t.dataset.model; savePlayerModel();
    garageRebuild(); renderGarageList(); renderGarageStats();
    samples.play('unlock', { vol: 0.9 }); garageIdle();
  } else if (t.dataset.part) {
    playerParts[garage.tab] = t.dataset.part; saveParts();
    garageRebuild(); renderGarageList(); renderGarageStats();
    garagePartSound(garage.tab);
  } else if (t.id === 'gpick') gFile.click();
  else if (t.id === 'gflip' && playerBody) { playerBody.flip = !playerBody.flip; savePlayerBody(); garageRebuild(); }
  else if (t.id === 'greset') { playerBody = null; savePlayerBody(); garageRebuild(); renderGarageList(); }
});
gFile.addEventListener('change', () => {
  const f = gFile.files[0]; if (!f) return;
  const url = URL.createObjectURL(f);
  const im = new Image();
  im.onload = () => {
    const res = analyzeCarImage(im);
    URL.revokeObjectURL(url);
    gFile.value = '';
    if (!res) { const m = document.getElementById('gmsg'); if (m) m.textContent = '車のシルエットを見つけられませんでした。背景が単色の画像を試してください。'; return; }
    playerBody = res; savePlayerBody();
    garageRebuild(); renderGarageList();
  };
  im.onerror = () => { URL.revokeObjectURL(url); };
  im.src = url;
});
// ドラッグで車を回して見る
canvas.addEventListener('pointerdown', (e) => { if (garage.open) { garage.dragX = e.clientX; canvas.setPointerCapture(e.pointerId); } });
canvas.addEventListener('pointermove', (e) => { if (garage.open && garage.dragX != null) { garage.ang -= (e.clientX - garage.dragX) * 0.01; garage.dragX = e.clientX; } });
canvas.addEventListener('pointerup', () => { garage.dragX = null; });

function renderGarage(dt) {
  if (garage.dragX == null) garage.ang += dt * 0.25;
  const cam = garage.cam;
  // 縦長の画面でも車全体が入るよう、横の画角から距離を決める
  const hHalf = Math.atan(Math.tan(cam.fov * Math.PI / 360) * (W / H));
  const r = Math.max(7.2 * U, 3.3 * U / Math.tan(hHalf));
  cam.position.set(Math.cos(garage.ang) * r, 2.1 * U, Math.sin(garage.ang) * r);
  cam.lookAt(0, 0.65 * U, 0);
  // パネルに隠れないよう、車を画面の空いている側に寄せる
  const panel = gEl.querySelector('.gpanel').getBoundingClientRect();
  cam.aspect = W / H;
  if (panel.width < W * 0.9) cam.setViewOffset(W, H, panel.width / 2, 0, W, H);
  else cam.setViewOffset(W, H, 0, (H - panel.top) / 2, W, H);
  cam.updateProjectionMatrix();
  renderer.render(garage.scene, cam);
}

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
  if (game.camSnap) game.camAngle = p.angle;
  game.camAngle += angleDiff(aimA, game.camAngle) * (1 - Math.exp(-5 * dt));
  const ca = game.camAngle, fx = Math.cos(ca), fy = Math.sin(ca);
  const mode = CAM_MODES[game.camMode];
  let dist, height, ahead, lookH, snap = 1 - Math.exp(-12 * dt);
  if (game.camSnap) { game.camSnap = false; game.camAngle = p.angle; snap = 1; } // 復帰直後はカメラも一瞬で戻す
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
  // 速くなると画面が小刻みに揺れる
  const sk = speedFx();
  if (sk > 0 && mode !== 'top') {
    camera.position.x += (Math.random() - 0.5) * 0.07 * U * sk;
    camera.position.y += (Math.random() - 0.5) * 0.07 * U * sk;
    camera.position.z += (Math.random() - 0.5) * 0.07 * U * sk;
    camera.rotation.z += (Math.random() - 0.5) * 0.006 * sk;
  }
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
  // タッチ操作のボタンと重ならないよう、ボタンの上に置く
  const touchEl = document.getElementById('touch');
  const bottom = isTouch && touchEl ? touchEl.getBoundingClientRect().top / UI_SCALE - 8 : H - 20;
  drawTacho(W - r - 26, bottom - r - 10, r, p);
  ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
  ctx.font = '13px "DotGothic16", system-ui, sans-serif';
  ctx.fillStyle = 'rgba(255,255,255,.75)';
  if (!isTouch) ctx.fillText(`C：カメラ　P：画質（${gfxName}）　M：BGM`, 16, H - 16);

  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  if (p.offroad && game.state === 'race') {
    ctx.font = 'bold 20px "DotGothic16", system-ui, sans-serif';
    ctx.fillStyle = '#ffd23f';
    ctx.fillText(p.surface === 'gravel' ? 'グラベル！' : 'コースアウト！', W / 2, H * 0.22);
    ctx.font = '16px "DotGothic16", system-ui, sans-serif';
    ctx.fillStyle = '#fff';
    ctx.fillText(`コース復帰まで ${Math.max(0, RESPAWN_DELAY - (p.offTime || 0)).toFixed(1)}`, W / 2, H * 0.22 + 26);
  }
  if (p.respawnFlash > 0) {
    ctx.fillStyle = `rgba(255,255,255,${p.respawnFlash * 0.6})`;
    ctx.fillRect(0, 0, W, H);
  }
  if (p.lap === TOTAL_LAPS && p.lapStart != null && game.time - p.lapStart < 2.5 && !p.finished) {
    ctx.font = 'bold 56px "DotGothic16", system-ui, sans-serif';
    ctx.fillStyle = '#ffd23f';
    ctx.strokeStyle = 'rgba(0,0,0,.6)'; ctx.lineWidth = 6;
    ctx.strokeText('FINAL LAP', W / 2, H * 0.3);
    ctx.fillText('FINAL LAP', W / 2, H * 0.3);
  }
  // 1 周ごとのラップタイム（画面中央）
  const lp = game.lapPopup;
  if (lp && game.state !== 'title') {
    const al = Math.min(1, lp.life / 0.5, (3 - lp.life) / 0.15);
    ctx.save();
    ctx.globalAlpha = al;
    ctx.fillStyle = 'rgba(0,0,0,.5)';
    ctx.fillRect(W / 2 - 170, H * 0.42 - 44, 340, lp.best && lp.num > 1 ? 112 : 88);
    ctx.font = 'bold 18px "DotGothic16", system-ui, sans-serif';
    ctx.fillStyle = '#fff';
    ctx.fillText(`LAP ${lp.num}`, W / 2, H * 0.42 - 24);
    ctx.font = 'bold 44px "DotGothic16", system-ui, sans-serif';
    ctx.fillStyle = lp.best ? '#ffd23f' : '#fff';
    ctx.strokeStyle = 'rgba(0,0,0,.6)'; ctx.lineWidth = 5;
    ctx.strokeText(fmt(lp.time), W / 2, H * 0.42 + 14);
    ctx.fillText(fmt(lp.time), W / 2, H * 0.42 + 14);
    if (lp.best && lp.num > 1) {
      ctx.font = 'bold 18px "DotGothic16", system-ui, sans-serif';
      ctx.fillStyle = '#ffd23f';
      ctx.fillText('ベストラップ！', W / 2, H * 0.42 + 52);
    }
    ctx.restore();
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
  if (garage.open) {
    renderGarage(dt);
    ctx.setTransform(HUD_SCALE, 0, 0, HUD_SCALE, 0, 0);
    ctx.clearRect(0, 0, W, H);
    return;
  }
  syncCarMeshes();
  for (const c of game.cars) updateCarMesh(c, dt);
  updateCamera(dt);
  sky.position.copy(camera.position);
  backdrop.position.set(camera.position.x, camera.position.y + BACKDROP_H / 2 - 40 * U, camera.position.z);
  renderer.render(scene, camera);

  ctx.setTransform(HUD_SCALE, 0, 0, HUD_SCALE, 0, 0);
  ctx.clearRect(0, 0, W, H);
  drawSunAndFlare();
  drawSpeedLines(speedFx());
  // 小さい画面（スマホ）では HUD 全体を縮小して描く。W, H を一時的に縮小後の座標系に置き換える
  const ui = Math.max(0.55, Math.min(1, Math.min(W, H) / 520));
  const realW = W, realH = H;
  ctx.setTransform(HUD_SCALE * ui, 0, 0, HUD_SCALE * ui, 0, 0);
  W = realW / ui; H = realH / ui; UI_SCALE = ui;
  try {
    if (game.state !== 'title') drawMinimap();
    drawHUD();
  } finally { W = realW; H = realH; }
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
