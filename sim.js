// Dustling walking model: geometry, gait, sitting, inverse kinematics, balance (ZMP) and joint loads.
// Pure JS with no DOM, so the same file runs in the page and in Node tests.
// Units: mm, g, s; angles in radians inside, degrees at the edges.
const DustSim = (() => {
  const D2R = Math.PI / 180, R2D = 180 / Math.PI, G = 9810; // mm/s²

  const GEO = {
    W: 18,              // half spacing of the hip roll axes
    dRP: 18,            // hip roll axis -> hip pitch axis
    L1: 28.5, L2: 18,     // thigh (knee servo lies along it), shin (a bracket: the ankle servo sits in the boot).
                        // The knees bend backwards, like a bird's and Microduck's, so the legs fold under the body to sit
    hF: 12,             // ankle axis above the sole
    ankX: 4,            // where the ankles stand when standing, relative to the hips (+ ahead), mm
    foot: { len: 42, wid: 28, cx: 6, th: 4 },
    kneePad: 13,        // the fur-covered knee cap: a ball this size around the knee axis, which rests on the floor when it sits
    // body around the torso origin (the hip roll axes): a chest, and a small seat tucked under the back of it,
    // clear of the folded legs. Superellipsoids: centre c, radii r, exponent n
    chest: { c: [-3, 0, 10], r: [30, 40, 24], n: 2.4 },
    seat: { c: [-20, 0, -20], r: [14, 18, 12], n: 2.2 },
    neckZ: 36.6, neckL: 11.6, // head turn servo sunk as low as the hip roll servos allow (1.5 mm plate between), nod axis just above its horn
    head: { w: 104, d: 68, h: 72, c: [3, 0, 34] }, // a big round head with a flat face, sitting on a fur ruff
    shoulder: [-3, 35, 16], armL: 47,               // chubby mitten flippers
  };
  const KNEE0 = 60 * D2R;
  const D0 = Math.sqrt(GEO.L1 ** 2 + GEO.L2 ** 2 + 2 * GEO.L1 * GEO.L2 * Math.cos(KNEE0));
  const PZ0 = GEO.hF + Math.sqrt(D0 * D0 - GEO.ankX ** 2) + GEO.dRP;

  const SERVO = {
    STS3032: { stall: 0.441, rated: 0.147, speed: 667, mass: 20, size: [23.2, 12.1, 28.5] },
    SCS0009: { stall: 0.226, rated: 0.0736, speed: 600, mass: 13, size: [23.2, 12.1, 25.25] },
    MG90S: { stall: 0.1765, rated: 0.0588, speed: 500, mass: 13.4, size: [22.8, 12.2, 28.5] },
  };

  // seg: the moving part the joint drives
  const JOINTS = [
    { k: 'headYaw', name: 'Head turn', grp: 'Head', servo: 'MG90S', min: -90, max: 90, seg: 'neck', plus: 'looks left' },
    { k: 'headPitch', name: 'Head nod', grp: 'Head', servo: 'MG90S', min: -25, max: 30, seg: 'head', plus: 'looks up' },
    { k: 'armL', name: 'Left arm', grp: 'Arms', servo: 'MG90S', min: 0, max: 120, seg: 'armL', plus: 'raised' },
    { k: 'armR', name: 'Right arm', grp: 'Arms', servo: 'MG90S', min: 0, max: 120, seg: 'armR', plus: 'raised' },
    { k: 'rollL', name: 'Left hip roll', grp: 'Left leg', servo: 'MG90S', min: -20, max: 30, seg: 'hipL', plus: 'leg out' },
    { k: 'pitchL', name: 'Left hip pitch', grp: 'Left leg', servo: 'MG90S', min: -34, max: 70, seg: 'thighL', plus: 'leg forward' },
    { k: 'kneeL', name: 'Left knee', grp: 'Left leg', servo: 'MG90S', min: 0, max: 150, seg: 'shinL', plus: 'bent' },
    { k: 'ankleL', name: 'Left ankle', grp: 'Left leg', servo: 'MG90S', min: -100, max: 30, seg: 'footL', plus: 'toes up' },
    { k: 'rollR', name: 'Right hip roll', grp: 'Right leg', servo: 'MG90S', min: -20, max: 30, seg: 'hipR', plus: 'leg out' },
    { k: 'pitchR', name: 'Right hip pitch', grp: 'Right leg', servo: 'MG90S', min: -34, max: 70, seg: 'thighR', plus: 'leg forward' },
    { k: 'kneeR', name: 'Right knee', grp: 'Right leg', servo: 'MG90S', min: 0, max: 150, seg: 'shinR', plus: 'bent' },
    { k: 'ankleR', name: 'Right ankle', grp: 'Right leg', servo: 'MG90S', min: -100, max: 30, seg: 'footR', plus: 'toes up' },
  ];

  // point masses (g) at a centre given in the segment's own frame
  const MASSES = [
    { seg: 'torso', m: 188, c: [-6, 0, 6] },    // battery (high in the chest), board, 5 servos, frame, shell, fur, the ruff and the belly fur
    { seg: 'neck', m: 18, c: [0, 0, 5] },       // nod servo and bracket
    { seg: 'head', m: 80, c: [3, 0, 34] },      // 2 round screens, domes, shell, fur
    { seg: 'armL', m: 13, c: [1, 10, -23] }, { seg: 'armR', m: 13, c: [1, -10, -23] },
    { seg: 'hipL', m: 16, c: [-6, 0, -18] }, { seg: 'thighL', m: 17, c: [0, 0, -18] },
    { seg: 'shinL', m: 5, c: [0, 0, -10] }, { seg: 'footL', m: 22, c: [6, 0, -5] },
    { seg: 'hipR', m: 16, c: [-6, 0, -18] }, { seg: 'thighR', m: 17, c: [0, 0, -18] },
    { seg: 'shinR', m: 5, c: [0, 0, -10] }, { seg: 'footR', m: 22, c: [6, 0, -5] },
  ];
  const MTOT = MASSES.reduce((a, b) => a + b.m, 0);
  const DISTAL = {
    headYaw: ['neck', 'head'], headPitch: ['head'], armL: ['armL'], armR: ['armR'],
    rollL: ['hipL', 'thighL', 'shinL', 'footL'], pitchL: ['thighL', 'shinL', 'footL'], kneeL: ['shinL', 'footL'], ankleL: ['footL'],
    rollR: ['hipR', 'thighR', 'shinR', 'footR'], pitchR: ['thighR', 'shinR', 'footR'], kneeR: ['shinR', 'footR'], ankleR: ['footR'],
  };

  // ---- small 3x3 maths, row-major
  const rx = a => { const c = Math.cos(a), s = Math.sin(a); return [1, 0, 0, 0, c, -s, 0, s, c]; };
  const ry = a => { const c = Math.cos(a), s = Math.sin(a); return [c, 0, s, 0, 1, 0, -s, 0, c]; };
  const rz = a => { const c = Math.cos(a), s = Math.sin(a); return [c, -s, 0, s, c, 0, 0, 0, 1]; };
  const mm = (A, B) => { const C = new Array(9); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j]; return C; };
  const mv = (A, v) => [A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2], A[6] * v[0] + A[7] * v[1] + A[8] * v[2]];
  const mtv = (A, v) => [A[0] * v[0] + A[3] * v[1] + A[6] * v[2], A[1] * v[0] + A[4] * v[1] + A[7] * v[2], A[2] * v[0] + A[5] * v[1] + A[8] * v[2]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
  const mean = P => P.reduce((a, b) => add(a, b), [0, 0, 0]).map(v => v / P.length);
  const torsoR = r => mm(rz(r.yaw), mm(ry(r.pitch), rx(-r.lean)));

  // ---- body shell (torso frame): chest and seat superellipsoids
  const sgnPow = (v, e) => Math.sign(v) * Math.pow(Math.abs(v), e);
  function ellPt(E, t, ph) { // t from 0 (top) to π (bottom), ph around (0 = front)
    const e = 2 / E.n, r = Math.pow(Math.abs(Math.sin(t)), e);
    return [E.c[0] + E.r[0] * r * sgnPow(Math.cos(ph), e), E.c[1] + E.r[1] * r * sgnPow(Math.sin(ph), e), E.c[2] + E.r[2] * sgnPow(Math.cos(t), e)];
  }
  const ellIn = (E, p, grow) => [0, 1, 2].reduce((a, k) => a + Math.pow(Math.abs(p[k] - E.c[k]) / (E.r[k] + (grow || 0)), E.n), 0) < 1;
  function insideBody(p, grow) { return ellIn(GEO.chest, p, grow) || ellIn(GEO.seat, p, grow); }
  // points on the lower half of the seat: whatever touches the floor when it sits
  const SEAT = [];
  for (let i = 0; i <= 24; i++) {
    const t = Math.PI / 2 + (Math.PI / 2) * (0.15 + 0.85 * i / 24), n = i === 24 ? 1 : 48;
    for (let j = 0; j < n; j++) SEAT.push(ellPt(GEO.seat, t, 2 * Math.PI * j / n));
  }
  // lowest seat point (z, relative to the torso origin) for a torso rotation R
  function seatLow(R) { let m = Infinity; for (const p of SEAT) { const z = R[6] * p[0] + R[7] * p[1] + R[8] * p[2]; if (z < m) m = z; } return m; }
  const H_STAND = PZ0 + seatLow(ry(0)); // seat clearance when standing

  // forward kinematics: frame {R, p} of every segment; p is the joint that drives it
  function fk(root, q) {
    const S = {};
    const Rt = torsoR(root), Pt = [root.x, root.y, root.z];
    S.torso = { R: Rt, p: Pt };
    const Rn = mm(Rt, rz(q[0]));
    S.neck = { R: Rn, p: add(Pt, mv(Rt, [0, 0, GEO.neckZ])) };
    S.head = { R: mm(Rn, ry(-q[1])), p: add(S.neck.p, mv(Rn, [0, 0, GEO.neckL])) };
    [['armL', 1, 2], ['armR', -1, 3]].forEach(([k, s, i]) => {
      S[k] = { R: mm(Rt, rx(s * q[i])), p: add(Pt, mv(Rt, [GEO.shoulder[0], s * GEO.shoulder[1], GEO.shoulder[2]])) };
    });
    [['L', 1, 4], ['R', -1, 8]].forEach(([L, s, o]) => {
      const Rr = mm(Rt, rx(s * q[o]));
      S['hip' + L] = { R: Rr, p: add(Pt, mv(Rt, [0, s * GEO.W, 0])) };
      const Rth = mm(Rr, ry(-q[o + 1]));
      S['thigh' + L] = { R: Rth, p: add(S['hip' + L].p, mv(Rr, [0, 0, -GEO.dRP])) };
      const Rsh = mm(Rth, ry(-q[o + 2])); // the knee bends backwards: the shin swings forward
      S['shin' + L] = { R: Rsh, p: add(S['thigh' + L].p, mv(Rth, [0, 0, -GEO.L1])) };
      S['foot' + L] = { R: mm(Rsh, ry(-q[o + 3])), p: add(S['shin' + L].p, mv(Rsh, [0, 0, -GEO.L2])) };
    });
    return S;
  }
  // world axis of each joint (the parent's local axis)
  function jointAxis(S, k) {
    const par = { headYaw: ['torso', 2], headPitch: ['neck', 1], armL: ['torso', 0], armR: ['torso', 0],
      rollL: ['torso', 0], pitchL: ['hipL', 1], kneeL: ['thighL', 1], ankleL: ['shinL', 1],
      rollR: ['torso', 0], pitchR: ['hipR', 1], kneeR: ['thighR', 1], ankleR: ['shinR', 1] }[k];
    const R = S[par[0]].R, c = par[1];
    return [R[c], R[3 + c], R[6 + c]];
  }
  function soleCorners(F) {
    const { len, wid, cx } = GEO.foot, out = [];
    for (const [a, b] of [[1, 1], [1, -1], [-1, -1], [-1, 1]]) out.push(add(F.p, mv(F.R, [cx + a * len / 2, b * wid / 2, -GEO.hF])));
    return out;
  }

  // leg inverse kinematics: ankle target (world) -> [roll, hipPitch, knee, ankle]; keeps the foot level in pitch.
  // The knee takes the solution behind the hip-ankle line (it bends backwards)
  function legIK(root, s, A) {
    const d0 = mtv(torsoR(root), sub(A, [root.x, root.y, root.z]));
    const d = [d0[0], d0[1] - s * GEO.W, d0[2]];
    const rho = Math.atan2(d[1], -d[2]);
    const X = d[0], Zp = -Math.hypot(d[1], d[2]) + GEO.dRP;
    let D = Math.hypot(X, Zp), reach = false;
    const Dmax = GEO.L1 + GEO.L2 - 0.6;
    if (D > Dmax) { D = Dmax; reach = true; }
    const { L1, L2 } = GEO;
    const knee = Math.PI - Math.acos(clamp((L1 * L1 + L2 * L2 - D * D) / (2 * L1 * L2), -1, 1));
    const hp = Math.atan2(X, -Zp) - Math.acos(clamp((L1 * L1 + D * D - L2 * L2) / (2 * L1 * D), -1, 1));
    return { q: [s * rho, hp, knee, -hp - knee], reach, footRoll: rho - root.lean, footPitch: root.pitch };
  }

  // convex hull (CCW) and signed distance (+ inside)
  function hull(pts) {
    const P = pts.map(p => [p[0], p[1]]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    if (P.length < 3) return P;
    const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], up = [];
    for (const p of P) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
    for (let i = P.length - 1; i >= 0; i--) { const p = P[i]; while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
    up.pop(); lo.pop();
    return lo.concat(up);
  }
  function signedDist(poly, p) {
    let inside = true, best = Infinity;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      const ex = b[0] - a[0], ey = b[1] - a[1], L2 = ex * ex + ey * ey || 1;
      if (ex * (p[1] - a[1]) - ey * (p[0] - a[0]) < 0) inside = false;
      const t = clamp(((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / L2, 0, 1);
      best = Math.min(best, Math.hypot(p[0] - a[0] - t * ex, p[1] - a[1] - t * ey));
    }
    return inside ? best : -best;
  }
  function clampToRect(F, p) { // nearest point of a sole to p (2D)
    const c = soleCorners(F), o = c[2], ux = sub(c[1], c[2]), uy = sub(c[3], c[2]);
    const lx = Math.hypot(ux[0], ux[1]), ly = Math.hypot(uy[0], uy[1]);
    const ax = [ux[0] / lx, ux[1] / lx], ay = [uy[0] / ly, uy[1] / ly];
    const dx = p[0] - o[0], dy = p[1] - o[1];
    const a = clamp(dx * ax[0] + dy * ax[1], 0, lx), b = clamp(dx * ay[0] + dy * ay[1], 0, ly);
    return [o[0] + a * ax[0] + b * ay[0], o[1] + a * ax[1] + b * ay[1], 0];
  }

  const DEFAULTS = { stepT: 0.30, stepLen: 22, waddle: 10, lift: 3, duty: 0.62 };
  const MODES = {
    walk: { v: 1, w: 0, g: 1 }, turnL: { v: 0.35, w: 22, g: 1 }, turnR: { v: 0.35, w: -22, g: 1 },
    step: { v: 0, w: 0, g: 1 }, stand: { v: 0, w: 0, g: 0 }, hug: { v: 0, w: 0, g: 0 },
    wave: { v: 0, w: 0, g: 0 }, look: { v: 0, w: 0, g: 0 }, pose: { v: 0, w: 0, g: 0 }, sit: { v: 0, w: 0, g: 0 },
  };
  // sitting, like Microduck: the feet stay flat where they stood and the knees fold back until their pads
  // rest on the floor behind the heels, with the body leaning a little forward. H_SIT: hip height when sitting
  // (SIT_DX: the hips end 2 mm behind their standing spot, which keeps the folded knee clear of the boot)
  const SIT_TH = 0, SIT_DX = -GEO.ankX - 2;
  function kneeLowAt(h, th, dx) {
    const r = { x: dx + GEO.ankX, y: 0, z: h, yaw: 0, lean: 0, pitch: th * D2R }, q = new Array(12).fill(0);
    [1, -1].forEach((sg, k) => legIK(r, sg, [GEO.ankX, sg * GEO.W, GEO.hF]).q.forEach((v, j) => { q[4 + 4 * k + j] = v; }));
    return fk(r, q).shinL.p[2] - GEO.kneePad;
  }
  let H_SIT = PZ0;
  { let lo = 40, hi = PZ0; for (let i = 0; i < 40; i++) { const m = (lo + hi) / 2; if (kneeLowAt(m, SIT_TH, SIT_DX) > 0) hi = m; else lo = m; } H_SIT = hi; }
  const KNEE_DH = kneeLowAt(H_SIT + 0.5, SIT_TH, SIT_DX) - kneeLowAt(H_SIT - 0.5, SIT_TH, SIT_DX); // knee pad rise per mm of hip
  // sitting down and getting up, as keyframes [time s, values]: dx = pelvis ahead of the feet (mm),
  // th = torso pitch (deg, + leans forward), h = hip height above the floor (mm), hp = head nod, arm = both arms.
  // The hips stay over the same spot: they only go down and up
  // The hips only go down and up, ending 2 mm back; they never press the knee pads into the floor
  const SIT_DOWN = [
    [0.7, { dx: -5, th: 0, h: PZ0 - 0.45 * (PZ0 - H_SIT), hp: -10, arm: 30 }],
    [1.4, { dx: SIT_DX, th: 0, h: H_SIT + 1, hp: -2, arm: 26 }],
    [1.9, { dx: SIT_DX, th: SIT_TH, h: H_SIT, hp: 8, arm: 14 }],
  ];
  const SIT_UP = [
    [0.6, { dx: -6, th: 0, h: H_SIT, hp: -16, arm: 44 }], // move the hips forward over the feet first (no ankle to lean with)
    [1.3, { dx: -5, th: 0, h: H_SIT + 0.55 * (PZ0 - H_SIT), hp: -10, arm: 38 }],
    [1.9, { dx: -GEO.ankX, th: 0, h: PZ0, hp: -4, arm: 13 }], // ends standing
  ];
  const mj = u => u * u * u * (10 - 15 * u + 6 * u * u); // minimum-jerk 0..1

  function create() {
    const P = { ...DEFAULTS };
    const H = 1 / 240;
    const s = {
      t: 0, phi: 0, mt: 0, mode: 'stand', next: 'stand',
      root: { x: 0, y: 0, z: PZ0, yaw: 0, lean: 0, pitch: 0 },
      v: 0, w: 0, g: 0, gl: 0, gp: 0, glp: 0, bob: 0, Pd: { ...P }, q: new Array(12).fill(0), qv: new Array(12).fill(0), qPrev: null,
      feet: [], prints: [], hist: [], blend: 0, qFrom: null, rootFrom: null,
      out: null, pose: null, sit: null,
    };
    function resetFeet() {
      s.feet = [1, -1].map(sg => {
        const c = Math.cos(s.root.yaw), sn = Math.sin(s.root.yaw);
        const p = [s.root.x + c * GEO.ankX - sn * sg * GEO.W, s.root.y + sn * GEO.ankX + c * sg * GEO.W];
        return { s: sg, stance: true, p, lift: p.slice(), tgt: p.slice(), z: 0, u: 0, last: p.slice() };
      });
    }
    resetFeet();
    // joints that chase a target (head, arms; every joint in pose mode) do it like a critically damped
    // spring: the speed never jumps, and stays under half the servo's top speed
    const VMAX = 0.5 * SERVO.MG90S.speed * D2R;
    function follow(k, tgt, tau) {
      const w = 1 / tau, a = w * w * (tgt - s.q[k]) - 2 * w * s.qv[k];
      s.qv[k] = clamp(s.qv[k] + a * H, -VMAX, VMAX);
      s.q[k] += s.qv[k] * H;
    }
    const upper = (k, tgtDeg, tau) => follow(k, tgtDeg * D2R, tau);
    const HEAD_T = 0.08, ARM_T = 0.05;

    function headArms(T) {
      const m = s.mode, ph = s.phi * 2 * Math.PI;
      let hy = 0, hp = -4, aL = 12, aR = 12, bob = 0; // the arms rest a little out, over the round belly
      if (m === 'walk' || m === 'turnL' || m === 'turnR' || m === 'step') {
        hy = s.w * R2D * 0.7; hp = -6 + 2 * Math.sin(2 * ph);
        aL = 17 + 6 * Math.sin(ph); aR = 17 - 6 * Math.sin(ph);
      } else if (m === 'stand') {
        hy = 22 * Math.sin(2 * Math.PI * T / 7); hp = 3 * Math.sin(2 * Math.PI * T / 5);
        aL = aR = 13 + 2 * Math.sin(2 * Math.PI * T / 4); bob = 0.8 * Math.sin(2 * Math.PI * T / 4);
      } else if (m === 'hug') {
        hp = 22; aL = aR = 104 + 9 * Math.sin(2 * Math.PI * 1.3 * T); bob = -2.5 * (1 - Math.cos(2 * Math.PI * 1.3 * T)) / 2;
      } else if (m === 'wave') {
        hy = 14; hp = 10; aL = 92 + 24 * Math.sin(2 * Math.PI * 1.7 * T); aR = 13;
      } else if (m === 'look') {
        hy = 62 * Math.sin(2 * Math.PI * T / 4.2); hp = 16 * Math.sin(2 * Math.PI * T / 2.7);
      }
      upper(0, hy, HEAD_T); upper(1, hp, HEAD_T); upper(2, aL, ARM_T); upper(3, aR, ARM_T);
      return bob;
    }

    // dynamic quantities from three consecutive frames of point-mass positions
    function masses(S) { return MASSES.map(M => add(S[M.seg].p, mv(S[M.seg].R, M.c))); }

    function analyse(S, contact, seat, knees) {
      const cur = masses(S);
      s.hist.push(cur); if (s.hist.length > 3) s.hist.shift();
      const stat = s.mode === 'pose' || s.hist.length < 3;
      const acc = cur.map((p, i) => stat ? [0, 0, 0] : [0, 1, 2].map(j => (s.hist[2][i][j] - 2 * s.hist[1][i][j] + s.hist[0][i][j]) / (H * H)));
      const pos = stat ? cur : s.hist[1];
      // ZMP from point masses (no link spin)
      let nx = 0, ny = 0, den = 0, com = [0, 0, 0];
      MASSES.forEach((M, i) => {
        const p = pos[i], a = acc[i];
        nx += M.m * ((a[2] + G) * p[0] - a[0] * p[2]); ny += M.m * ((a[2] + G) * p[1] - a[1] * p[2]); den += M.m * (a[2] + G);
        com = add(com, p.map(v => v * M.m / MTOT));
      });
      const zmp = [nx / den, ny / den, 0];
      // support polygon: soles on the floor, plus the knee pads (and the seat) when they touch
      const feet = ['footL', 'footR'], pts = [], fc = [];
      feet.forEach((f, i) => { if (contact[i]) { const c = soleCorners(S[f]); pts.push(...c); fc[i] = mean(c); } });
      const kp = knees.filter(Boolean);
      pts.push(...seat, ...kp);
      const poly = hull(pts);
      const margin = poly.length >= 3 ? signedDist(poly, zmp) : -99;
      // how the ground force splits between the body (each knee pad, and the seat, counting once) and the feet,
      // then between the feet
      const rest = kp.concat(seat.length ? [mean(seat)] : []);
      let fs = 1, zf = zmp;
      if (rest.length) {
        const bc = mean(rest);
        if (!contact[0] && !contact[1]) fs = 0;
        else {
          const F = contact[0] && contact[1] ? mean([fc[0], fc[1]]) : fc[contact[0] ? 0 : 1];
          const e = sub(F, bc), L = e[0] * e[0] + e[1] * e[1];
          fs = L > 1e-6 ? clamp(((zmp[0] - bc[0]) * e[0] + (zmp[1] - bc[1]) * e[1]) / L, 0, 1) : 0.5;
        }
        if (fs > 1e-3) zf = [0, 1, 2].map(k => (zmp[k] - (1 - fs) * bc[k]) / fs);
      }
      let share = [contact[0] ? fs : 0, contact[1] ? fs : 0], cop = [zf, zf];
      if (contact[0] && contact[1]) {
        const cL = fc[0], cR = fc[1];
        const e = sub(cL, cR), f = clamp(((zf[0] - cR[0]) * e[0] + (zf[1] - cR[1]) * e[1]) / (e[0] * e[0] + e[1] * e[1]), 0, 1);
        share = [f * fs, (1 - f) * fs];
        // both feet press near their centres, shifted together so their combined centre sits on zf
        const off = sub(zf, add(cL.map(v => v * f), cR.map(v => v * (1 - f))));
        cop = [add(cL, off), add(cR, off)];
      }
      const kshare = knees.map(k => (k ? (1 - fs) / rest.length : 0));
      // effective forces: m (g - a), in N with positions in mm
      const F = MASSES.map((M, i) => [-acc[i][0] * M.m * 1e-6, -acc[i][1] * M.m * 1e-6, -(G + acc[i][2]) * M.m * 1e-6]);
      const Rtot = F.reduce((a, b) => add(a, b)).map(v => -v); // ground reaction
      const segIdx = {}; MASSES.forEach((M, i) => { segIdx[M.seg] = i; });
      const tau = JOINTS.map(J => {
        const jp = S[J.seg].p, ax = jointAxis(S, J.k);
        let t = [0, 0, 0];
        for (const sg of DISTAL[J.k]) { const i = segIdx[sg]; t = add(t, cross(sub(pos[i], jp), F[i])); }
        const leg = J.k.endsWith('L') && J.k !== 'armL' ? 0 : J.k.endsWith('R') && J.k !== 'armR' ? 1 : -1;
        if (leg >= 0 && share[leg] > 0) {
          const c = clampToRect(S[feet[leg]], cop[leg]);
          t = add(t, cross(sub(c, jp), Rtot.map(v => v * share[leg])));
        }
        // a knee pad pushes on the thigh: it loads the hip joints, not the knee
        if (leg >= 0 && kshare[leg] > 0 && DISTAL[J.k].includes('thigh' + (leg ? 'R' : 'L'))) t = add(t, cross(sub(knees[leg], jp), Rtot.map(v => v * kshare[leg])));
        return Math.abs(dot(t, ax)) * 1e-3; // N·m
      });
      return { zmp, com, poly, margin, tau, share, seatShare: seat.length ? (1 - fs) / rest.length : 0, kneeShare: kshare[0] + kshare[1] };
    }

    const toward = (x, tgt, rate) => x + clamp(tgt - x, -rate * H, rate * H);
    function feetHome() { // both feet in their standing spots under the hips
      const r = s.root, cy = Math.cos(r.yaw), sy = Math.sin(r.yaw);
      return s.feet.every(f => Math.hypot(f.p[0] - (r.x + cy * GEO.ankX - sy * f.s * GEO.W), f.p[1] - (r.y + sy * GEO.ankX + cy * f.s * GEO.W)) < 1);
    }
    function stepGait() {
      const Q = s.Pd;
      for (const k in P) Q[k] += (P[k] - Q[k]) * (1 - Math.exp(-H / 0.3));
      const C = 2 * Q.stepT, beta = Q.duty, md = MODES[s.mode];
      // starting: sway side to side (g), then lift the feet (gl), then move (v, w).
      // stopping goes back the same way, so a foot only leaves the floor at full sway
      let vT = md.v * Q.stepLen / C, wT = md.w * D2R;
      // (gp, glp ramp evenly; g, gl follow them along a minimum-jerk curve so nothing jolts)
      if (md.g > 0) {
        s.gp = toward(s.gp, 1, 1 / 0.5);
        if (s.gp >= 1) s.glp = toward(s.glp, 1, 1 / 0.3);
        if (s.glp < 1) { vT = 0; wT = 0; }
      } else {
        vT = 0; wT = 0;
        if (s.v === 0 && s.w === 0 && feetHome()) s.glp = toward(s.glp, 0, 1 / 0.3);
        if (s.glp <= 0) s.gp = toward(s.gp, 0, 1 / 0.5);
      }
      s.g = mj(s.gp); s.gl = mj(s.glp);
      s.v = toward(s.v, vT, Math.max(Q.stepLen / C, 1) / 0.6);
      s.w = toward(s.w, wT, 22 * D2R / 0.6);
      s.phi = (s.phi + H / C) % 1;
      const r = s.root;
      r.yaw += s.w * H;
      r.x += s.v * H * Math.cos(r.yaw); r.y += s.v * H * Math.sin(r.yaw);
      r.lean = s.g * Q.waddle * D2R * Math.cos(2 * Math.PI * (s.phi - beta / 2));
      const len = s.v * C;
      s.feet.forEach((f, i) => {
        const p = (s.phi + 0.5 * i) % 1, st = p < beta;
        if (f.stance && !st) { f.lift = f.p.slice(); f.stance = false; f.u = 0; }
        if (!f.stance && st) {
          f.p = f.tgt.slice(); f.z = 0; f.stance = true;
          if (Math.hypot(f.p[0] - f.last[0], f.p[1] - f.last[1]) > 3) { s.prints.push({ x: f.p[0], y: f.p[1], yaw: r.yaw, s: f.s }); if (s.prints.length > 14) s.prints.shift(); f.last = f.p.slice(); }
        }
        if (!f.stance) {
          const u = (p - beta) / (1 - beta), rem = (1 - u) * (1 - beta) * C;
          const yawTd = r.yaw + s.w * rem, ym = r.yaw + s.w * rem / 2;
          const bx = r.x + s.v * rem * Math.cos(ym), by = r.y + s.v * rem * Math.sin(ym);
          const fx = beta * len / 2 + GEO.ankX, fy = f.s * GEO.W;
          f.tgt = [bx + fx * Math.cos(yawTd) - fy * Math.sin(yawTd), by + fx * Math.sin(yawTd) + fy * Math.cos(yawTd)];
          // move the share of the remaining way that the minimum-jerk curve asks for this frame:
          // the same curve for a fixed target, and no jump if the target moves or the gait restarts mid-step
          const k = (mj(u) - mj(f.u)) / Math.max(1e-6, 1 - mj(f.u)); f.u = u;
          f.p = [f.p[0] + (f.tgt[0] - f.p[0]) * k, f.p[1] + (f.tgt[1] - f.p[1]) * k];
          f.z = s.gl * Q.lift * Math.pow(Math.sin(Math.PI * u), 2);
        }
      });
    }

    // ---- sitting: the feet stay planted; the pelvis follows keyframes and the knee pads land on the floor
    function settled() { // stopped, no sway, both feet down in their standing places
      return s.blend === 0 && s.gp <= 0 && s.glp <= 0 && s.v === 0 && s.w === 0 && feetHome();
    }
    function sitNow() { // current keyframe values
      const r = s.root, mid = [(s.feet[0].p[0] + s.feet[1].p[0]) / 2, (s.feet[0].p[1] + s.feet[1].p[1]) / 2];
      const dx = (r.x - mid[0]) * Math.cos(r.yaw) + (r.y - mid[1]) * Math.sin(r.yaw);
      return { mid, v: { dx, th: r.pitch * R2D, h: r.z, hp: s.q[1] * R2D, arm: (s.q[2] + s.q[3]) / 2 * R2D } };
    }
    function startSit(ph) {
      const n = sitNow();
      s.sit = { ph, t: 0, mid: s.sit ? s.sit.mid : n.mid, cur: n.v, keys: [[0, n.v], ...(ph === 'up' ? SIT_UP : SIT_DOWN)] };
    }
    function sitStep() {
      const S = s.sit; S.t += H;
      const K = S.keys; let i = 1; while (i < K.length - 1 && S.t > K[i][0]) i++;
      const a = K[i - 1][1], b = K[i][1], u = mj(clamp((S.t - K[i - 1][0]) / (K[i][0] - K[i - 1][0]), 0, 1));
      const v = {}; for (const k in a) v[k] = a[k] + (b[k] - a[k]) * u;
      S.cur = v;
      let th = v.th, hy = 0, hp = v.hp, aL = v.arm, aR = v.arm;
      if (S.ph === 'hold') { // sitting: breathe, look around, swing the arms a little
        const T = S.t;
        /* no breathing lean: the torso stays level */
        hy = 30 * Math.sin(2 * Math.PI * T / 6.5); hp += 5 * Math.sin(2 * Math.PI * T / 4.3);
        aL += 4 * Math.sin(2 * Math.PI * T / 2.6); aR += 4 * Math.sin(2 * Math.PI * T / 2.6 + 2);
      }
      const r = s.root;
      r.pitch = th * D2R; r.lean *= Math.exp(-H / 0.1);
      r.x = S.mid[0] + v.dx * Math.cos(r.yaw); r.y = S.mid[1] + v.dx * Math.sin(r.yaw);
      r.z = v.h;
      let reach = false;
      const legs = () => {
        reach = false;
        s.feet.forEach((f, k) => {
          const sol = legIK(r, f.s, [f.p[0], f.p[1], GEO.hF]);
          for (let j = 0; j < 4; j++) s.q[4 + 4 * k + j] = sol.q[j];
          reach = reach || sol.reach;
        });
      };
      legs();
      // a knee pad below the floor: raise the hips until the lower one just touches
      for (let it = 0; it < 4; it++) {
        const S = fk(r, s.q), low = Math.min(S.shinL.p[2], S.shinR.p[2]) - GEO.kneePad;
        if (low > -0.02) break;
        r.z -= low / KNEE_DH; legs();
      }
      upper(0, hy, 0.15); upper(1, hp, HEAD_T); upper(2, aL, ARM_T); upper(3, aR, ARM_T);
      if (S.ph === 'hold' && s.next !== 'sit' && S.t > 0.4) startSit('up');
      else if (S.t >= K[K.length - 1][0]) {
        if (S.ph === 'down') s.sit = { ph: 'hold', t: 0, mid: S.mid, cur: v, keys: [[0, v], [1e9, v]] };
        else if (S.ph === 'up') { s.sit = null; r.pitch = 0; r.z = PZ0; s.bob = 0; s.mode = s.next; s.mt = 0; }
      }
      return reach;
    }

    function step() {
      s.t += H; s.mt += H;
      let reach = false, footRoll = 0;
      if (s.mode === 'pose') { // every joint eases to its slider; the robot rests on its lowest point
        for (let i = 0; i < 12; i++) follow(i, s.pose[i] * D2R, i < 4 ? HEAD_T : 0.06);
        s.root.lean *= Math.exp(-H / 0.08);
        s.root.z = PZ0;
        const S0 = fk(s.root, s.q);
        const zmin = Math.min(...soleCorners(S0.footL).concat(soleCorners(S0.footR)).map(c => c[2]), PZ0 + seatLow(S0.torso.R), S0.shinL.p[2] - GEO.kneePad, S0.shinR.p[2] - GEO.kneePad);
        s.root.z = PZ0 - zmin;
      } else if (s.sit) {
        reach = sitStep();
      } else {
        stepGait();
        s.bob += (headArms(s.mt) - s.bob) * (1 - Math.exp(-H / 0.15));
        s.root.z = PZ0 + s.bob;
        let w = 0;
        if (s.blend > 0) { // easing out of a pose: root and joints together
          s.blend = Math.max(0, s.blend - H / 0.5); w = mj(s.blend);
          s.root.z = s.root.z * (1 - w) + s.rootFrom.z * w; s.root.pitch = s.rootFrom.pitch * w;
        }
        s.feet.forEach((f, i) => {
          const sol = legIK(s.root, f.s, [f.p[0], f.p[1], GEO.hF + f.z]);
          for (let j = 0; j < 4; j++) s.q[4 + 4 * i + j] = sol.q[j];
          reach = reach || sol.reach;
          if (f.stance) footRoll = Math.max(footRoll, Math.abs(sol.footRoll));
        });
        if (w > 0) for (let i = 0; i < 12; i++) s.q[i] = s.q[i] * (1 - w) + s.qFrom[i] * w;
        if (s.mode === 'sit' && settled()) startSit('down');
      }
      const S = fk(s.root, s.q);
      const zL = Math.min(...soleCorners(S.footL).map(c => c[2])), zR = Math.min(...soleCorners(S.footR).map(c => c[2]));
      // seat contact: shell points within 1.2 mm of the lowest one (the fur squashes a little)
      const Rt = S.torso.R, zs = S.torso.p[2] + seatLow(Rt), seat = [];
      if (zs < 0.6) for (const p of SEAT) { if (S.torso.p[2] + Rt[6] * p[0] + Rt[7] * p[1] + Rt[8] * p[2] < zs + 1.2) seat.push(add(S.torso.p, mv(Rt, p))); }
      // knee pads: the point under each knee axis, when the pad touches the floor
      const knees = ['shinL', 'shinR'].map(k => S[k].p[2] - GEO.kneePad < 0.6 ? [S[k].p[0], S[k].p[1], 0] : null);
      const contact = [zL < 0.6, zR < 0.6, seat.length > 0, !!knees[0], !!knees[1]];
      const A = analyse(S, contact, seat, knees);
      const qd = s.qPrev && s.mode !== 'pose' && s.blend === 0 ? s.q.map((v, i) => (v - s.qPrev[i]) / H) : new Array(12).fill(0);
      s.qPrev = s.q.slice();
      s.out = { S, contact, reach, footRoll, qd, seat, knees, ...A };
      return s.out;
    }

    function setMode(m) {
      if (m === 'pose') {
        if (s.mode === 'pose') return;
        // start from what it is doing; mid-step, the legs first settle into the standing pose
        if (s.qPrev) s.qv = s.q.map((v, i) => (v - s.qPrev[i]) / H);
        s.pose = s.q.map(v => +(v * R2D).toFixed(1));
        if (!s.sit) {
          const r0 = { ...s.root, lean: 0, pitch: 0, z: PZ0 };
          [1, -1].forEach((sg, k) => {
            const A = [r0.x + Math.cos(r0.yaw) * GEO.ankX - Math.sin(r0.yaw) * sg * GEO.W, r0.y + Math.sin(r0.yaw) * GEO.ankX + Math.cos(r0.yaw) * sg * GEO.W, GEO.hF];
            legIK(r0, sg, A).q.forEach((v, j) => { s.pose[4 + 4 * k + j] = +(v * R2D).toFixed(1); });
          });
        }
        s.sit = null; s.mode = 'pose'; s.mt = 0; s.hist = []; s.v = 0; s.w = 0; return;
      }
      if (s.mode === 'pose') { // leave pose: plant the feet again and ease back
        s.qFrom = s.q.slice(); s.rootFrom = { z: s.root.z, pitch: s.root.pitch }; s.blend = 1;
        s.root.lean = 0; s.g = s.gl = s.gp = s.glp = 0; s.v = 0; s.w = 0;
        resetFeet();
      }
      s.next = m;
      if (s.sit) { // sitting, or on the way down or up: that move finishes first; the new mode starts once standing
        s.mode = 'sit'; return;
      }
      if (m === s.mode) return;
      s.mode = m; s.mt = 0;
    }
    // what it is doing, for labels: a mode name, or sitting / sitDown / getUp / stopping
    function doing() {
      if (s.sit) return s.sit.ph === 'hold' ? 'sitting' : s.sit.ph === 'down' ? 'sitDown' : 'getUp';
      if (s.mode === 'sit') return 'stopping';
      return s.mode;
    }
    return { P, s, step, setMode, doing, H, resetFeet, settled };
  }

  return { GEO, SERVO, JOINTS, MASSES, MTOT, DEFAULTS, PZ0, H_STAND, H_SIT, D2R, R2D, fk, legIK, soleCorners, hull, ellPt, insideBody, seatLow, torsoR, create, rx, ry, rz, mm, mv };
})();
if (typeof module !== 'undefined') module.exports = DustSim;
