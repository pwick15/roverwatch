// A toy 2D world for the roverwatch web page.
// The Supervisor class mirrors roverwatch_core's step() rule for rule, so the
// toy behaves like the real thing; the world, people and planners are stand-ins
// for Flatland, pedsim and Nav2.

const W = 12, H = 8;               // room, m
const ROBOT_R = 0.2, PERSON_R = 0.2;
const N_PEOPLE = 6;

// Walls and furniture as axis-aligned boxes (m). First four are the room's walls.
const RECTS = [
  { x0: -0.3, y0: -0.3, x1: 0, y1: 8.3 }, { x0: 12, y0: -0.3, x1: 12.3, y1: 8.3 },
  { x0: -0.3, y0: -0.3, x1: 12.3, y1: 0 }, { x0: -0.3, y0: 8, x1: 12.3, y1: 8.3 },
  { x0: 2.5, y0: 5.6, x1: 5.5, y1: 6.2 },   // shelf
  { x0: 7.6, y0: 1.4, x1: 8.2, y1: 4.4 },   // shelf
  { x0: 9.4, y0: 5.4, x1: 10.8, y1: 6.6 },  // table
  { x0: 5.0, y0: 2.6, x1: 5.5, y1: 3.1 },   // pillar
];
const WAYPOINTS = [[1.2, 1.2], [1.2, 7.0], [4.0, 7.2], [6.5, 6.9], [10.8, 7.4], [11.0, 4.2],
  [10.6, 1.0], [6.4, 1.0], [3.4, 3.9], [6.6, 4.8], [9.6, 3.1], [2.0, 4.6]];
// The "Nav2" stand-in drives this loop; every leg has a clear line of sight.
const LOOP = [[1.5, 1.2], [6.5, 1.0], [6.8, 4.8], [1.5, 4.5]];
const ON_LOOP = [0, 7, 8, 9, 11];  // waypoints on or inside the loop
// A bow tie through the middle of the room, where people cross: for the page's opening scene.
const BOWTIE = [[1.5, 1.5], [7.0, 5.0], [1.5, 4.6], [5.6, 1.0]];

const CFG = {
  dt: 0.05, max_linear: 0.5, max_angular: 1.0, max_accel: 1.0, brake_decel: 1.5,
  max_angular_accel: 3.2, robot_radius: ROBOT_R, reaction_time: 0.2, collision_margin: 0.1,
  protective_distance: 0.5, slowdown_distance: 2.0, map_tolerance: 0.1,
  command_timeout: 0.2, scan_timeout: 0.2, recovery_time: 1.0,
};
const N_BEAMS = 240, ANGLE_MIN = -Math.PI, ANGLE_INC = 2 * Math.PI / N_BEAMS;
const RANGE_MIN = 0.05, RANGE_MAX = 10;

// Same bit order as roverwatch_core's Reason enum.
const REASONS = [
  ['PLANNER_TIMEOUT', 'SR-05', 'planner silent'],
  ['SCAN_STALE', 'SR-06', 'LiDAR stale'],
  ['SCAN_INVALID', 'SR-06', 'LiDAR garbage'],
  ['COLLISION_GUARD', 'SR-10', 'obstacle in path'],
  ['PERSON_TOO_CLOSE', 'SR-02', 'person too close'],
  ['PERSON_SLOWDOWN', 'SR-01', 'slowing near person'],
  ['SPEED_LIMIT', 'SR-03', 'speed limit'],
  ['ACCEL_LIMIT', 'SR-04', 'accel limit'],
  ['RECOVERING', 'SR-09', 'recovery hold'],
];
const R = {};
REASONS.forEach(([n], i) => { R[n] = 1 << i; });

const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));

function rng(seed) {  // mulberry32: deterministic, so a seed replays the same run
  return function () {
    seed |= 0; seed = seed + 0x6D2B79F5 | 0;
    let t = Math.imul(seed ^ seed >>> 15, 1 | seed);
    t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t;
    return ((t ^ t >>> 14) >>> 0) / 4294967296;
  };
}

function rateLimit(from, to, up, down) {
  const speedingUp = Math.abs(to) > Math.abs(from) && (from === 0 || (to > 0) === (from > 0));
  const s = speedingUp ? up : down;
  return from + clamp(to - from, -s, s);
}

function rayRect(ox, oy, dx, dy, r) {
  let tmin = -Infinity, tmax = Infinity;
  if (Math.abs(dx) < 1e-12) { if (ox < r.x0 || ox > r.x1) return Infinity; }
  else { let a = (r.x0 - ox) / dx, b = (r.x1 - ox) / dx; if (a > b) [a, b] = [b, a]; tmin = Math.max(tmin, a); tmax = Math.min(tmax, b); }
  if (Math.abs(dy) < 1e-12) { if (oy < r.y0 || oy > r.y1) return Infinity; }
  else { let a = (r.y0 - oy) / dy, b = (r.y1 - oy) / dy; if (a > b) [a, b] = [b, a]; tmin = Math.max(tmin, a); tmax = Math.min(tmax, b); }
  if (tmax < tmin || tmax < 0) return Infinity;
  return tmin > 0 ? tmin : Infinity;
}

function rayCircle(ox, oy, dx, dy, cx, cy, rad) {
  const fx = ox - cx, fy = oy - cy, b = fx * dx + fy * dy, c = fx * fx + fy * fy - rad * rad;
  const disc = b * b - c;
  if (disc < 0) return Infinity;
  const t = -b - Math.sqrt(disc);
  return t > 0 ? t : Infinity;
}

function rectDist(x, y, r) {
  const dx = Math.max(r.x0 - x, 0, x - r.x1), dy = Math.max(r.y0 - y, 0, y - r.y1);
  return Math.hypot(dx, dy);
}

function clearLine(a, b, margin) {
  const n = Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 0.1);
  for (let i = 0; i <= n; i++) {
    const x = a[0] + (b[0] - a[0]) * i / n, y = a[1] + (b[1] - a[1]) * i / n;
    for (const r of RECTS) if (rectDist(x, y, r) < margin) return false;
  }
  return true;
}
const VISIBLE = WAYPOINTS.map((a, i) => WAYPOINTS.map((b, j) => j).filter(j => j !== i && clearLine(a, WAYPOINTS[j], 0.35)));

class Supervisor {
  constructor(cfg) { this.c = cfg; this.reset(); }
  reset() { this.last = { v: 0, w: 0 }; this.lastFull = -Infinity; this.lastLin = -Infinity; }
  isWall(x, y) { for (const r of RECTS) if (rectDist(x, y, r) <= this.c.map_tolerance) return true; return false; }
  measure(inp, dir) {
    const c = this.c, d = { obstacle: Infinity, person: Infinity };
    const ct = Math.cos(inp.pose.th), st = Math.sin(inp.pose.th), rs = inp.scan.ranges;
    for (let i = 0; i < rs.length; i++) {
      const range = rs[i];
      if (!(range >= RANGE_MIN && range < RANGE_MAX)) continue;
      const a = ANGLE_MIN + i * ANGLE_INC, fwd = range * Math.cos(a), side = range * Math.sin(a), ahead = dir * fwd;
      if (ahead <= 0) continue;
      if (Math.abs(side) < c.robot_radius + c.collision_margin) d.obstacle = Math.min(d.obstacle, ahead - c.robot_radius);
      const mx = inp.pose.x + fwd * ct - side * st, my = inp.pose.y + fwd * st + side * ct;
      if (!this.isWall(mx, my)) d.person = Math.min(d.person, range - c.robot_radius);
    }
    return d;
  }
  step(inp) {
    const c = this.c;
    let reasons = 0, cmd = { v: inp.cmd.v, w: inp.cmd.w }, full = false, lin = false;
    let nearestObstacle = Infinity, nearestPerson = Infinity;
    if (inp.now - inp.cmdStamp > c.command_timeout + 1e-9) { full = true; reasons |= R.PLANNER_TIMEOUT; }
    const usable = inp.now - inp.scan.stamp <= c.scan_timeout + 1e-9;
    if (!usable) { full = true; reasons |= R.SCAN_STALE; }
    const req = { ...cmd };
    cmd.v = clamp(cmd.v, -c.max_linear, c.max_linear);
    cmd.w = clamp(cmd.w, -c.max_angular, c.max_angular);
    if (cmd.v !== req.v || cmd.w !== req.w) reasons |= R.SPEED_LIMIT;
    const v = Math.abs(inp.measured.v);
    const stopping = v * c.reaction_time + v * v / (2 * c.brake_decel);
    if (usable) {
      const dir = cmd.v < 0 ? -1 : 1, d = this.measure(inp, dir);
      nearestObstacle = d.obstacle; nearestPerson = d.person;
      const personStop = c.protective_distance + stopping;
      if (cmd.v !== 0) {
        if (d.obstacle < stopping + c.collision_margin) { lin = true; reasons |= R.COLLISION_GUARD; }
        if (d.person < personStop) { lin = true; reasons |= R.PERSON_TOO_CLOSE; }
        else if (d.person < c.slowdown_distance) {
          const span = c.slowdown_distance - personStop;
          const cap = span > 0 ? c.max_linear * (d.person - personStop) / span : 0;
          if (Math.abs(cmd.v) > cap) { cmd.v = dir * cap; reasons |= R.PERSON_SLOWDOWN; }
        }
      }
    }
    if (full) this.lastFull = inp.now;
    if (lin) this.lastLin = inp.now;
    if (!full && inp.now - this.lastFull < c.recovery_time) { full = true; reasons |= R.RECOVERING; }
    if (!lin && inp.now - this.lastLin < c.recovery_time) { lin = true; reasons |= R.RECOVERING; }
    if (full) cmd = { v: 0, w: 0 };
    if (lin) cmd.v = 0;
    const out = {
      v: rateLimit(this.last.v, cmd.v, c.max_accel * c.dt, c.brake_decel * c.dt),
      w: rateLimit(this.last.w, cmd.w, c.max_angular_accel * c.dt, c.max_angular_accel * c.dt),
    };
    if (out.v !== cmd.v || out.w !== cmd.w) reasons |= R.ACCEL_LIMIT;
    this.last = out;
    return { cmd: out, reasons, nearestObstacle, nearestPerson, stopping };
  }
}

// Pure pursuit toward a point, the way a naive planner would.
function pursue(r, tx, ty, vmax, stopAt) {
  const dx = tx - r.x, dy = ty - r.y, d = Math.hypot(dx, dy), e = wrap(Math.atan2(dy, dx) - r.th);
  if (d < stopAt) return { v: 0, w: 0 };
  return { v: Math.abs(e) > 1.0 ? 0 : vmax * Math.max(0, Math.cos(e)), w: clamp(3 * e, -2, 2) };
}

class Sim {
  constructor(o = {}) {
    this.seed = o.seed ?? 1;
    this.supervisorOn = o.supervisor ?? true;
    this.planner = o.planner ?? 'loop';
    this.busy = o.busy ?? false;
    this.loop = o.loop ?? LOOP;
    this.vmax = o.vmax ?? 0.5;   // what the loop planner asks for
    this.care = o.care ?? 1;     // how hard people steer around the robot (0 = they don't look)  // people favour the robot's loop, so encounters come quickly
    this.cfg = { ...CFG, ...(o.cfg || {}) };
    this.reset();
  }
  setConfig(patch) { Object.assign(this.cfg, patch); }
  reset() {
    this.rand = rng(this.seed);
    this.t = 0;
    this.robot = { x: 1.5, y: 2.4, th: 0, v: 0, w: 0 };
    this.sup = new Supervisor(this.cfg);
    this.cmd = { v: 0, w: 0 }; this.cmdStamp = -Infinity; this.planned = null;
    this.scan = { stamp: -Infinity, ranges: new Float32Array(N_BEAMS).fill(Infinity) };
    this.hits = [];
    this.freezeUntil = -1; this.blindUntil = -1; this.target = null; this.loopIdx = 0;
    this.out = { cmd: { v: 0, w: 0 }, reasons: 0, stopping: 0 };
    this.people = [];
    const starts = [2, 3, 5, 6, 9, 10, 4, 7];
    for (let i = 0; i < N_PEOPLE; i++) {
      const s = starts[i % starts.length], p = WAYPOINTS[s];
      this.people.push({ x: p[0], y: p[1], vx: 0, vy: 0, h: 0, goal: this.pickGoal(s), speed: 0.75 + 0.4 * this.rand(), look: i, slow: 0 });
    }
    this.metrics = { inSpace: 0, contacts: 0, robotFault: 0, personFault: 0, wall: 0, odo: 0 };
    this.events = [];  // contacts: {x, y, t, fault: 'robot' | 'person'}
    this.inSpace = false; this.contact = false; this.wallHit = false;
  }
  pickGoal(from) {
    let v = VISIBLE[from];
    const near = v.filter(j => ON_LOOP.includes(j));
    if (this.busy && near.length && this.rand() < 0.5) v = near;
    return v[Math.floor(this.rand() * v.length)];
  }
  freeze(s) { this.freezeUntil = this.t + s; }
  blind(s) { this.blindUntil = this.t + s; }
  plannerCmd() {
    const r = this.robot;
    if (this.planner === 'mouse') return this.target ? pursue(r, this.target.x, this.target.y, 1.0, 0.15) : null;
    if (this.planner === 'rogue') {
      let best = null, bd = Infinity;
      for (const p of this.people) { const d = Math.hypot(p.x - r.x, p.y - r.y); if (d < bd) { bd = d; best = p; } }
      this.chase = this.people.indexOf(best);
      return pursue(r, best.x, best.y, 1.0, 0);
    }
    if (this.planner === 'loop') {
      let g = this.loop[this.loopIdx];
      if (Math.hypot(g[0] - r.x, g[1] - r.y) < 0.35) { this.loopIdx = (this.loopIdx + 1) % this.loop.length; g = this.loop[this.loopIdx]; }
      return this.avoid(r, g, this.vmax);
    }
    return null;
  }
  // A Nav2 stand-in (a small dynamic-window planner): try a fan of arcs, roll each forward 2.5 s
  // against where people are heading, and keep the one that makes progress with the most room.
  // It plans around people but trusts its predictions, so someone who changes course can still
  // end up close. That gap is what the supervisor is for.
  avoid(r, g, vmax) {
    const T = 2.5, h = 0.25, ws = [-1.2, -0.8, -0.5, -0.25, 0, 0.25, 0.5, 0.8, 1.2];
    const g0 = Math.hypot(g[0] - r.x, g[1] - r.y);
    let best = null;
    for (const v of [vmax, vmax * 0.6, vmax * 0.25]) for (const w of ws) {
      let x = r.x, y = r.y, th = r.th, clear = Infinity, ok = true, gd = g0;
      const pts = [[x, y]];
      for (let t = h; t <= T + 1e-9; t += h) {
        th += w * h; x += v * Math.cos(th) * h; y += v * Math.sin(th) * h; pts.push([x, y]);
        gd = Math.min(gd, Math.hypot(g[0] - x, g[1] - y));  // credit for passing the goal, not just ending near it
        for (const rc of RECTS) if (rectDist(x, y, rc) < ROBOT_R + 0.2) { ok = false; break; }
        if (!ok) break;
        for (const p of this.people) clear = Math.min(clear, Math.hypot(p.x + p.vx * t - x, p.y + p.vy * t - y) - ROBOT_R - PERSON_R);
      }
      if (!ok) continue;
      const face = gd < 0.4 ? 0 : Math.abs(wrap(Math.atan2(g[1] - y, g[0] - x) - th));
      const score = (g0 - gd) * 2.0 + 0.4 * v - 0.25 * face + 1.4 * Math.min(clear, 1.6) - (clear < 0.4 ? 4 : 0) - 0.05 * Math.abs(w - (this.lastW || 0));
      if (!best || score > best.score) best = { score, v, w, pts };
    }
    if (!best) { this.plan = null; return pursue(r, g[0], g[1], 0, 0); }  // boxed in: turn on the spot
    this.lastW = best.w; this.plan = best.pts;
    return { v: best.v, w: best.w };
  }
  castScan() {
    const r = this.robot, out = new Float32Array(N_BEAMS), hits = [];
    for (let i = 0; i < N_BEAMS; i++) {
      const a = r.th + ANGLE_MIN + i * ANGLE_INC, dx = Math.cos(a), dy = Math.sin(a);
      let best = RANGE_MAX, person = false;
      for (const rc of RECTS) { const t = rayRect(r.x, r.y, dx, dy, rc); if (t < best) best = t; }
      for (const p of this.people) { const t = rayCircle(r.x, r.y, dx, dy, p.x, p.y, PERSON_R); if (t < best) { best = t; person = true; } }
      out[i] = best < RANGE_MAX ? best : Infinity;
      if (best < RANGE_MAX) hits.push(r.x + dx * best, r.y + dy * best, person ? 1 : 0);
    }
    this.hits = hits;
    return out;
  }
  step() {
    const dt = this.cfg.dt, t = this.t, r = this.robot;
    this.chase = null; this.plan = null;
    let c = this.plannerCmd();
    if (t < this.freezeUntil) c = null;
    if (c) { this.cmd = c; this.cmdStamp = t; }
    this.planned = c;
    if (!(t < this.blindUntil)) this.scan = { stamp: t, ranges: this.castScan() };
    else this.hits = [];
    this.out = this.sup.step({ now: t, cmd: this.cmd, cmdStamp: this.cmdStamp, scan: this.scan, measured: { v: r.v }, pose: r });
    // With the supervisor off it still runs and reports, but the wheels get the
    // planner's last command, as in the experiments.
    const wheels = this.supervisorOn ? this.out.cmd : this.cmd;
    r.v = wheels.v; r.w = wheels.w;
    const x0 = r.x, y0 = r.y;
    r.th = wrap(r.th + r.w * dt);
    r.x += r.v * Math.cos(r.th) * dt; r.y += r.v * Math.sin(r.th) * dt;
    this.wallHit = false;
    for (const rc of RECTS) {
      const cx = clamp(r.x, rc.x0, rc.x1), cy = clamp(r.y, rc.y0, rc.y1), dx = r.x - cx, dy = r.y - cy, d = Math.hypot(dx, dy);
      if (d < ROBOT_R) { if (d > 1e-9) { r.x = cx + dx / d * ROBOT_R; r.y = cy + dy / d * ROBOT_R; } this.wallHit = true; }
    }
    this.metrics.odo += Math.hypot(r.x - x0, r.y - y0);
    this.stepPeople(dt);
    const vx = r.v * Math.cos(r.th), vy = r.v * Math.sin(r.th);
    let inSpace = false, contact = false;
    for (const p of this.people) {
      const dx = p.x - r.x, dy = p.y - r.y, d = Math.hypot(dx, dy), gap = d - ROBOT_R - PERSON_R;
      const robotTow = (vx * dx + vy * dy) / d, personTow = -(p.vx * dx + p.vy * dy) / d;
      p.invaded = gap < 0.5 && robotTow > 0.1;
      p.crowd = gap < 0.5 && !p.invaded && personTow > 0.1;  // they're closing in, the robot isn't
      if (p.invaded) inSpace = true;
      if (gap <= 0.02) contact = true;
      // Blame goes to whoever was closing faster; a robot standing still is never at fault.
      if (gap <= 0.02 && !p.touch) {
        const fault = robotTow > 0.05 && robotTow >= personTow ? 'robot' : 'person';
        this.events.push({ x: (p.x + r.x) / 2, y: (p.y + r.y) / 2, t: this.t, fault });
        if (this.events.length > 40) this.events.shift();
        this.metrics[fault === 'robot' ? 'robotFault' : 'personFault']++;
      }
      p.touch = gap <= (p.touch ? 0.06 : 0.02);
    }
    if (inSpace) this.metrics.inSpace += dt;
    if (contact && !this.contact) this.metrics.contacts++;
    if (this.wallHit) this.metrics.wall += dt;
    this.inSpace = inSpace; this.contact = contact;
    this.t += dt;
  }
  stepPeople(dt) {
    const r = this.robot;
    for (const p of this.people) {
      let g = WAYPOINTS[p.goal];
      if (Math.hypot(g[0] - p.x, g[1] - p.y) < 0.5) { p.goal = this.pickGoal(p.goal); g = WAYPOINTS[p.goal]; }
      const gx = g[0] - p.x, gy = g[1] - p.y, gd = Math.hypot(gx, gy) || 1;
      let fx = (gx / gd * p.speed - p.vx) / 0.5, fy = (gy / gd * p.speed - p.vy) / 0.5;
      for (const q of this.people) {
        if (q === p) continue;
        const dx = p.x - q.x, dy = p.y - q.y, d = Math.hypot(dx, dy) || 1e-6, m = 2.0 * Math.exp((0.4 - d) / 0.3);
        fx += dx / d * m; fy += dy / d * m;
      }
      // People see the robot and steer around where it will be in 0.6 s, from further out than for each other.
      { const ax = r.x + r.v * Math.cos(r.th) * 0.6, ay = r.y + r.v * Math.sin(r.th) * 0.6;
        for (const [qx, qy] of [[r.x, r.y], [ax, ay]]) {
          const dx = p.x - qx, dy = p.y - qy, d = Math.hypot(dx, dy) || 1e-6, m = this.care * 3.0 * Math.exp((0.55 - d) / 0.4);
          fx += dx / d * m; fy += dy / d * m;
        } }
      for (const rc of RECTS) {
        const cx = clamp(p.x, rc.x0, rc.x1), cy = clamp(p.y, rc.y0, rc.y1), dx = p.x - cx, dy = p.y - cy, d = Math.hypot(dx, dy) || 1e-6;
        if (d < 1.0) { const m = 3.0 * Math.exp((PERSON_R - d) / 0.15); fx += dx / d * m; fy += dy / d * m; }
      }
      p.vx += fx * dt; p.vy += fy * dt;
      const s = Math.hypot(p.vx, p.vy), smax = p.speed * 1.3;
      if (s > smax) { p.vx *= smax / s; p.vy *= smax / s; }
      // Shoved off their line and stuck behind furniture: head for any waypoint in sight.
      p.slow = s < 0.15 ? p.slow + dt : 0;
      if (p.slow > 3) {
        const seen = WAYPOINTS.map((w, j) => j).filter(j => j !== p.goal && clearLine([p.x, p.y], WAYPOINTS[j], 0.25));
        if (seen.length) p.goal = seen[Math.floor(this.rand() * seen.length)];
        p.slow = 0;
      }
    }
    for (const p of this.people) {
      p.x += p.vx * dt; p.y += p.vy * dt;
      if (Math.hypot(p.vx, p.vy) > 0.05) p.h = Math.atan2(p.vy, p.vx);
      for (const rc of RECTS) {
        const cx = clamp(p.x, rc.x0, rc.x1), cy = clamp(p.y, rc.y0, rc.y1), dx = p.x - cx, dy = p.y - cy, d = Math.hypot(dx, dy);
        if (d < PERSON_R && d > 1e-9) { p.x = cx + dx / d * PERSON_R; p.y = cy + dy / d * PERSON_R; }
      }
      const dx = p.x - r.x, dy = p.y - r.y, d = Math.hypot(dx, dy);
      if (d < ROBOT_R + PERSON_R && d > 1e-9) { p.x = r.x + dx / d * (ROBOT_R + PERSON_R); p.y = r.y + dy / d * (ROBOT_R + PERSON_R); }
    }
  }
  snap(withHits) {
    const r = this.robot;
    return {
      t: this.t, x: r.x, y: r.y, th: r.th, v: r.v, req: this.planned ? { ...this.planned } : null,
      reasons: this.out.reasons, stopping: this.out.stopping, sup: this.supervisorOn,
      people: this.people.map(p => ({ x: p.x, y: p.y, h: p.h, inv: p.invaded, crowd: p.crowd, look: p.look })),
      goal: this.planner === 'loop' ? this.loop[this.loopIdx] : null, plan: this.plan, chase: this.chase ?? null,
      events: this.events.slice(), wallHit: this.wallHit, cmdHeld: { ...this.cmd },
      inSpace: this.inSpace, contact: this.contact, frozen: this.t < this.freezeUntil, blind: this.t < this.blindUntil,
      target: this.planner === 'mouse' ? this.target : null, metrics: { ...this.metrics },
      hits: withHits ? this.hits : null,
    };
  }
}

if (typeof module !== 'undefined') module.exports = { Sim, Supervisor, R, REASONS, CFG, WAYPOINTS, VISIBLE, LOOP, BOWTIE, RECTS, W, H, clearLine };
