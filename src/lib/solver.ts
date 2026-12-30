/*!
 * The parts of the C++ solver that this page needs, in TypeScript.
 * Copyright (c) 2023, AirLab. Copyright (c) 2026, Brigham Young University.
 * BSD 3-Clause Clear, as in the LICENSE file of the code.
 */

// Function by function, this follows src/trochoids.cpp of the C++ library, with the wind along +x.
// `npm test` compares it with results of the library. Meters, seconds, and radians.

/** A position and a heading. The heading is counterclockwise from +x. */
export interface Pose {
  x: number;
  y: number;
  heading: number;
}

export interface Problem {
  start: Pose;
  goal: Pose;
  /** Wind speed along +x, below the airspeed. */
  wind: number;
  airspeed: number;
  /** Minimum turn radius without wind. */
  radius: number;
}

/** L and R are full-rate turns, and S is straight. */
export type PathType = 'LSL' | 'RSL' | 'LSR' | 'RSR' | 'RLR' | 'LRL';

/** The fastest path of one type: how long each of its three parts takes. */
export interface Solution {
  type: PathType;
  time: number;
  parts: [number, number, number];
}

export const pathTypes: PathType[] = ['LSL', 'RSL', 'LSR', 'RSR', 'RLR', 'LRL'];

/** 1 is a left turn, -1 a right turn, and 0 straight. */
export const turns: Record<PathType, [number, number, number]> = {
  LSL: [1, 0, 1],
  RSL: [-1, 0, 1],
  LSR: [1, 0, -1],
  RSR: [-1, 0, -1],
  RLR: [-1, 1, -1],
  LRL: [1, -1, 1],
};

const EPSILON = 1e-7;
const TAU = 2 * Math.PI;
const { abs, atan2, cos, floor, hypot, max, min, sin, sqrt } = Math;

const wrapTo2Pi = (a: number) => a - TAU * floor(a / TAU);
const wrapToPi = (a: number) => {
  const b = wrapTo2Pi(a);
  return b > Math.PI ? b - TAU : b;
};

// ---------------------------------------------------------------------------------------------
// Solving one type
// ---------------------------------------------------------------------------------------------

/** The fastest path of all: it rules types out first, and then solves those that are left. */
export function fastestPath(p: Problem): Solution | undefined {
  let best: Solution | undefined;
  for (const type of classify(p).afterSwitching) {
    const s = solveType(p, type);
    if (s && (!best || s.time < best.time - 1e-9 * max(1, best.time))) best = s;
  }
  return best;
}

/** The fastest path of this type, or undefined if there is none. */
export function solveType(p: Problem, type: PathType): Solution | undefined {
  const [first, middle, last] = turns[type];
  const found = middle === 0 ? solveBSB(p, first, last) : solveBBB(p, first);
  return found && { type, ...found };
}

type Found = Omit<Solution, 'type'> | undefined;

/** A turn, a straight, and a turn. */
function solveBSB(p: Problem, d1: number, d2: number): Found {
  const { airspeed: v, wind: vw, radius: r } = p;
  const w = v / r;
  const period = TAU / w;
  const phi1 = p.start.heading % TAU;
  const phi2 = (p.goal.heading - d2 * TAU) % TAU;
  // Centers of the first and last turning circles
  const x10 = p.start.x - d1 * r * sin(phi1);
  const y10 = p.start.y + d1 * r * cos(phi1);
  const x20 = p.goal.x - d2 * r * sin(phi2 + d2 * TAU) - vw * period;
  const y20 = p.goal.y + d2 * r * cos(phi2 + d2 * TAU);
  const e = v * ((vw * (d1 - d2)) / (d1 * d2 * w) - (y20 - y10));
  const g = vw * (y20 - y10) + (v * v * (d2 - d1)) / (d1 * d2 * w);

  let best: Found;
  // t1 is the end of the first turn. The last turn runs from t2 to a full period.
  const consider = (t1: number, t2: number, direction: number, noLength: number) => {
    const theta1 = d1 * w * t1 + phi1;
    const theta2 = d2 * w * t2 + phi2;
    const dx = d2 * r * sin(theta2) + vw * t2 + x20 - (d1 * r * sin(theta1) + vw * t1 + x10);
    const dy = -d2 * r * cos(theta2) + y20 - (-d1 * r * cos(theta1) + y10);
    const length = hypot(dx, dy);
    // The straight has to be flown forward. Without a length it has no direction.
    if (length > noLength && abs(wrapToPi(atan2(dy, dx) - direction)) > Math.PI / 2) return;
    const straight = length / hypot(v * cos(theta2) + vw, v * sin(theta2));
    const time = t1 + straight + (period - t2);
    if (!best || time < best.time) best = { time, parts: [t1, straight, period - t2] };
  };

  if (d1 === d2) {
    // LSL and RSR have a closed form for each number k of full turns.
    const change = (phi1 - phi2) % TAU;
    for (let k = d2 < 0 ? -2 : -3; k < (d2 < 0 ? 3 : 2); k++) {
      const direction = atan2(y20 - y10, x20 - x10 + (vw * (change + k * TAU)) / (d2 * w));
      let t1 = (period / (d1 * TAU)) * (Math.asin((vw / v) * sin(direction)) + direction - phi1);
      if (t1 < 0 || t1 > period) t1 -= period * floor(t1 / period);
      let t2 = t1 + (change + k * TAU) / (d2 * w);
      if (t2 > period) {
        // A last turn of no length can round to just past the period, so move it back.
        const edge = t1 - (t2 - period);
        const f = v * (x20 - x10 + vw * (t2 - t1));
        const theta = d1 * w * edge + phi1;
        if (t2 - period > EPSILON || edge < 0 || abs(e * cos(theta) + f * sin(theta) - g) > EPSILON) continue;
        t1 = edge;
        t2 = period;
      }
      if (t2 > -period) consider(t1, t2, direction, EPSILON);
    }
    return best;
  }

  for (let k = -3; k < 3; k++) {
    // f is zero when the straight is parallel to the ground velocity at the end of the first turn.
    const shift = (wrapTo2Pi(phi1 - phi2) + k * TAU) / (d2 * w);
    const fOf = (t: number) => v * (x20 - x10 + vw * (t * (d1 / d2 - 1) + shift));
    const f = (t: number) => {
      const theta = d1 * w * t + phi1;
      return e * cos(theta) + fOf(t) * sin(theta) - g;
    };
    const slope = (t: number) => {
      const theta = d1 * w * t + phi1;
      return -e * d1 * w * sin(theta) + fOf(t) * d1 * w * cos(theta) + v * vw * (d1 / d2 - 1) * sin(theta);
    };
    let previous = -Infinity;
    for (let t1 of rootsBetweenTurningPoints(f, slope, 0, 2 * period).sort((a, b) => a - b)) {
      if (t1 - previous < EPSILON) continue;
      previous = t1;
      if (t1 < 0 || t1 >= 2 * period || !(abs(f(t1)) <= EPSILON)) continue;
      let t2 = (d1 / d2) * t1 + shift;
      if (t2 > period) {
        const edge = t1 - (d2 / d1) * (t2 - period);
        if (edge < 0 || edge >= 2 * period || abs(f(edge)) > EPSILON) continue;
        t1 = edge;
        t2 = period;
      }
      if (t2 <= -period) continue;
      const theta = d1 * w * t1 + phi1;
      consider(t1, t2, atan2(v * sin(theta), v * cos(theta) + vw), 1e-5);
    }
  }
  return best;
}

/** f has at most one root between two of its turning points, so find those first. */
function rootsBetweenTurningPoints(f: (t: number) => number, slope: (t: number) => number, from: number, to: number) {
  const intervals = 32;
  const step = (to - from) / intervals;
  const breaks = [from];
  let left = slope(from);
  for (let i = 1; i <= intervals; i++) {
    const t = i === intervals ? to : from + i * step;
    const right = slope(t);
    if (right === 0) {
      if (t < to) breaks.push(t);
    } else if (left * right < 0) {
      const turning = brent(slope, from + (i - 1) * step, t);
      if (!Number.isNaN(turning)) breaks.push(turning);
    }
    left = right;
  }
  breaks.push(to);

  const roots: number[] = [];
  let before = f(breaks[0]);
  for (let i = 1; i < breaks.length; i++) {
    const after = f(breaks[i]);
    if (abs(before) < EPSILON) roots.push(breaks[i - 1]);
    else if (before * after < 0) roots.push(brent(f, breaks[i - 1], breaks[i]));
    before = after;
  }
  if (abs(before) < EPSILON) roots.push(breaks[breaks.length - 1]);
  return roots;
}

/** Brent's method for a root of f between two points where it has opposite signs. */
function brent(f: (t: number) => number, from: number, to: number): number {
  let a = from;
  let b = to;
  let fa = f(a);
  let fb = f(b);
  if (abs(fa) < EPSILON) return a;
  if (abs(fb) < EPSILON) return b;
  if (fa * fb > 0) return NaN;
  let c = a;
  let fc = fa;
  let d = b - a;
  let e = d;
  for (let i = 0; i < 100; i++) {
    if (fb * fc > 0) {
      c = a;
      fc = fa;
      d = e = b - a;
    }
    if (abs(fc) < abs(fb)) {
      [a, b, c] = [b, c, b];
      [fa, fb, fc] = [fb, fc, fb];
    }
    const tolerance = 2 * Number.EPSILON * max(1, abs(b));
    const m = 0.5 * (c - b);
    if (abs(fb) < EPSILON || abs(m) <= tolerance) return b;
    if (abs(e) >= tolerance && abs(fa) > abs(fb)) {
      const s = fb / fa;
      let p: number;
      let q: number;
      if (a === c) {
        p = 2 * m * s;
        q = 1 - s;
      } else {
        const q1 = fa / fc;
        const r = fb / fc;
        p = s * (2 * m * q1 * (q1 - r) - (b - a) * (r - 1));
        q = (q1 - 1) * (r - 1) * (s - 1);
      }
      if (p > 0) q = -q;
      else p = -p;
      if (2 * p < min(3 * m * q - abs(tolerance * q), abs(e * q))) {
        e = d;
        d = p / q;
      } else {
        d = e = m;
      }
    } else {
      d = e = m;
    }
    a = b;
    fa = fb;
    b += abs(d) > tolerance ? d : m > 0 ? tolerance : -tolerance;
    fb = f(b);
  }
  return b;
}

/** Three turns, with the middle one the other way. One equation in u, the angle of the middle turn. */
function solveBBB(p: Problem, d1: number): Found {
  const { airspeed: v, wind: vw, radius: r } = p;
  const w = v / r;
  const period = TAU / w;
  const d2 = -d1;
  const phi1 = wrapTo2Pi(p.start.heading);
  const phiF = wrapTo2Pi(p.goal.heading);
  const amplitude = 2 * d1 * r;
  const x10 = p.start.x - d1 * r * sin(phi1);
  const y10 = p.start.y + d1 * r * cos(phi1);
  const slope = (2 * vw) / (d2 * w);
  const base = x10 - p.goal.x + d1 * r * sin(phiF);
  const k2 = y10 - p.goal.y - d1 * r * cos(phiF);

  let best: Found;
  // The path has to end at the goal, in position and in heading.
  const consider = (ta: number, tb: number, time: number) => {
    if (!(ta >= 0 && ta < 2 * period && ta < tb && tb < time && time <= 2 * period)) return;
    if (best && time >= best.time) return;
    const thetaA = d1 * w * ta + phi1;
    const thetaB = d2 * w * tb + 2 * d1 * w * ta + phi1;
    const x30 = p.goal.x - d1 * r * sin(phiF) - vw * time;
    const y30 = p.goal.y + d1 * r * cos(phiF);
    if (abs(amplitude * (sin(thetaA) - sin(thetaB)) + x10 - x30) > EPSILON) return;
    if (abs(amplitude * (cos(thetaB) - cos(thetaA)) + y10 - y30) > EPSILON) return;
    if (abs(wrapToPi(thetaB - (phiF - d1 * w * (time - tb)))) > EPSILON) return;
    best = { time, parts: [ta, tb - ta, time - tb] };
  };

  // The heading at the second switch is only known up to a half turn, so solve both cases.
  for (let parity = 0; parity < 2; parity++) {
    const u0 = (phiF - phi1) / 2 + Math.PI * parity;
    const offset = base - slope * u0;
    const g = (u: number) => 2 * amplitude * amplitude * (1 - cos(u)) - (offset + slope * u) ** 2 - k2 * k2;
    // The slope of g is zero where sin(u) = a u + b, and that has its turning points at cos(u) = a.
    const a = (slope * slope) / (amplitude * amplitude);
    const b = (slope * offset) / (amplitude * amplitude);
    const dg = (u: number) => sin(u) - a * u - b;
    const lo = min(u0, u0 + d2 * TAU);
    const hi = max(u0, u0 + d2 * TAU);

    const turning = [lo, hi];
    if (abs(a) <= 1) {
      for (const zero of [Math.acos(a), -Math.acos(a)]) {
        const u = zero - TAU * floor((zero - lo) / TAU);
        if (u > lo && u < hi) turning.push(u);
      }
    }
    turning.sort((m, n) => m - n);
    const breaks = [lo];
    for (let i = 1; i < turning.length; i++) {
      if (dg(turning[i - 1]) * dg(turning[i]) < 0) breaks.push(bisect(dg, turning[i - 1], turning[i]));
    }
    breaks.push(hi);

    const nearZero = EPSILON * (2 * amplitude * amplitude + k2 * k2);
    const roots: number[] = [];
    for (let i = 1; i < breaks.length; i++) {
      const left = g(breaks[i - 1]);
      if (left * g(breaks[i]) < 0) roots.push(bisect(g, breaks[i - 1], breaks[i]));
      else if (abs(left) < nearZero) roots.push(breaks[i - 1]);
    }
    if (abs(g(hi)) < nearZero) roots.push(hi);

    for (let u of roots) {
      const whole = TAU * Math.round(u / TAU);
      if (abs(u - whole) < EPSILON && abs(offset + slope * whole) <= EPSILON && abs(k2) <= EPSILON) u = whole;
      const time = ((u - u0) * 2) / (d2 * w);
      if (time < 0 || time > 2 * period) continue;
      // Every length of the middle turn that fits, up to whole turns
      const gap = (k: number) => time / 2 + (phiF - phi1 + TAU * (parity + 2 * k)) / (2 * d2 * w);
      const magnitude = -2 * amplitude * sin(u / 2);
      if (abs(magnitude) < EPSILON * abs(amplitude)) {
        for (let k = -4; k <= 4; k++) if (gap(k) >= 0 && gap(k) <= time) consider(0.5 * (time - gap(k)), 0.5 * (time + gap(k)), time);
        continue;
      }
      const theta = atan2(-k2 / magnitude, -(offset + slope * u) / magnitude) - u / 2;
      let ta = (theta - phi1) / (d1 * w);
      ta -= period * floor(ta / period);
      for (const t of [ta, ta + period]) for (let k = -4; k <= 4; k++) if (gap(k) >= 0) consider(t, t + gap(k), time);
    }
  }
  return best;
}

/** Bisection for the root of f between two points where it is monotone and changes sign. */
function bisect(f: (u: number) => number, left: number, right: number): number {
  let atLeft = f(left);
  for (let i = 0; i < 100; i++) {
    const mid = 0.5 * (left + right);
    if (mid === left || mid === right) break;
    const atMid = f(mid);
    if (atMid === 0) return mid;
    if (atLeft * atMid < 0) right = mid;
    else {
      left = mid;
      atLeft = atMid;
    }
  }
  return 0.5 * (left + right);
}

// ---------------------------------------------------------------------------------------------
// Ruling types out
// ---------------------------------------------------------------------------------------------

/** The classification table: the types that can be the fastest, by the quadrants of the start and goal headings. */
export const table: Record<string, PathType[]> = {
  '11': ['RSL'],
  '12': ['RSR', 'RSL', 'LSR'],
  '13': ['RSR', 'LSR'],
  '14': ['RSR', 'LSR', 'RSL'],
  '21': ['RSL', 'LSL', 'LSR'],
  '22': ['RSR', 'RSL', 'LSL'],
  '23': ['RSR'],
  '24': ['RSR', 'RSL'],
  '31': ['LSL', 'LSR'],
  '32': ['LSL'],
  '33': ['LSL', 'LSR', 'RSR'],
  '34': ['LSR', 'RSR', 'RSL'],
  '41': ['LSL', 'RSL', 'LSR'],
  '42': ['LSL', 'RSL'],
  '43': ['LSL', 'LSR', 'RSL'],
  '44': ['LSR'],
};

/**
 * A switching condition of a table entry: it compares the first or last turn of RSR or LSL with half a
 * circle. If the turn is longer, the types in `longer` can be the fastest. If not, the types in
 * `shorter` can be, or the next condition decides.
 */
export interface SwitchingCondition {
  of: 'RSR' | 'LSL';
  turn: 'first' | 'last';
  longer: PathType[];
  shorter?: PathType[];
}

const conditions: Record<string, SwitchingCondition[]> = {
  '12': [{ of: 'RSR', turn: 'first', longer: ['RSL', 'LSR'], shorter: ['RSR', 'RSL'] }],
  '13': [{ of: 'RSR', turn: 'first', longer: ['LSR'], shorter: ['RSR'] }],
  '14': [
    { of: 'RSR', turn: 'first', longer: ['LSR'] },
    { of: 'RSR', turn: 'last', longer: ['RSL'], shorter: ['RSR'] },
  ],
  '21': [{ of: 'LSL', turn: 'last', longer: ['RSL', 'LSR'], shorter: ['RSL', 'LSL'] }],
  '24': [{ of: 'RSR', turn: 'last', longer: ['RSL'], shorter: ['RSR'] }],
  '31': [{ of: 'LSL', turn: 'last', longer: ['LSR'], shorter: ['LSL'] }],
  '34': [{ of: 'RSR', turn: 'last', longer: ['RSL', 'LSR'], shorter: ['LSR', 'RSR'] }],
  '41': [
    { of: 'LSL', turn: 'first', longer: ['RSL'] },
    { of: 'LSL', turn: 'last', longer: ['LSR'], shorter: ['LSL'] },
  ],
  '42': [{ of: 'LSL', turn: 'first', longer: ['RSL'], shorter: ['LSL'] }],
  '43': [{ of: 'LSL', turn: 'first', longer: ['RSL', 'LSR'], shorter: ['LSR', 'LSL'] }],
};

/**
 * The turn is longer than half a circle if the center of the goal's turning circle is on this side of a
 * line: through the center of the start's turning circle, along the start heading for a first turn and
 * along the goal heading for a last one.
 */
export const longerIsLeft = (c: SwitchingCondition) => (c.of === 'RSR') === (c.turn === 'first');

/** 1 if the turn is longer than half a circle all over the interval, -1 if shorter, 0 if undecided. */
type Side = -1 | 0 | 1;

export interface Classification {
  /** Where the goal's x is when a heading enters a new quadrant, in the order in which the goal passes. */
  transitions: number[];
  /** The goal's x at the start and the end of each interval up to the one where they meet. */
  intervals: { from: number; to: number; passes: boolean }[];
  /** Whether every one of these intervals passes the long-path test. If not, all six types stay. */
  passes: boolean;
  /** The quadrants of the start and goal headings in the last of the intervals. */
  quadrants?: [number, number];
  /** The switching conditions of that table entry that become linear inequalities. */
  conditions: SwitchingCondition[];
  /** What the table leaves, and what the switching inequalities then leave. */
  afterTable: PathType[];
  afterSwitching: PathType[];
}

export type LongPathTest = 'tighter' | '4R';

/** The quadrant of an angle, from 1 to 4. */
export const quadrant = (angle: number) => min(3, floor(wrapTo2Pi(angle) / (Math.PI / 2))) + 1;

/** Finds the interval where the aircraft meets the goal, and the types that can be the fastest there. */
export function classify(p: Problem, test: LongPathTest = 'tighter'): Classification {
  const { start, goal, wind, airspeed, radius } = p;
  const psi1 = wrapTo2Pi(start.heading);
  const psi2 = wrapTo2Pi(goal.heading);
  const dy = goal.y - start.y;
  const drifts = transitionDistances(p);
  const all: Classification = {
    transitions: drifts.slice(1).map((d) => goal.x - d),
    intervals: [],
    passes: false,
    conditions: [],
    afterTable: pathTypes,
    afterSwitching: pathTypes,
  };
  const passes = (from: number, to: number) => {
    const ok = test === '4R' ? passes4RTest(p, from, to) : passesLongPathTest(p, from, to);
    all.intervals.push({ from, to, passes: ok });
    return ok;
  };

  let bearing: number | undefined;
  let from = goal.x;
  let to = -Infinity;
  if (wind === 0) {
    // The goal stays where it is.
    to = from;
    if (!passes(from, to)) return all;
    bearing = atan2(dy, goal.x - start.x);
  }
  for (let i = 1; i < drifts.length && bearing === undefined; i++) {
    from = goal.x - drifts[i - 1];
    to = goal.x - drifts[i];
    if (!passes(from, to)) return all;
    const ofGoal = drifts[i] / wind;
    const ofAircraft = shortestDubins(to - start.x, dy, psi1, psi2, radius) / airspeed;
    // They meet right at the transition, where rounding would pick the interval.
    if (abs(ofAircraft - ofGoal) <= 1e-7 * ofGoal) return all;
    if (ofAircraft < ofGoal) bearing = 0.5 * (atan2(dy, to - start.x) + atan2(dy, from - start.x));
  }
  if (bearing === undefined) {
    // After the last transition the goal keeps drifting.
    from = goal.x - drifts[drifts.length - 1];
    to = -Infinity;
    if (!passes(from, to)) return all;
    const last = atan2(dy, from - start.x);
    bearing = last > 0 ? (last + Math.PI) / 2 : (last - Math.PI) / 2;
  }

  const quadrants: [number, number] = [quadrant(psi1 - bearing), quadrant(psi2 - bearing)];
  const entry = quadrants.join('');
  const afterTable = table[entry];
  const linear = conditions[entry] ?? [];
  const kept = new Set<PathType>(linear.length ? [] : afterTable);
  for (const c of linear) {
    const side = sideOverInterval(p, psi1, psi2, to, from, c);
    if (side >= 0) c.longer.forEach((t) => kept.add(t));
    if (side <= 0) c.shorter?.forEach((t) => kept.add(t));
    if (side > 0) break;
  }
  return { ...all, passes: true, quadrants, conditions: linear, afterTable, afterSwitching: afterTable.filter((t) => kept.has(t)) };
}

/** How far the goal has drifted when a heading, measured from the direction to it, enters a new quadrant. */
function transitionDistances({ start, goal }: Problem): number[] {
  const dx = goal.x - start.x;
  const dy = goal.y - start.y;
  const above = dy > 0;
  const theta = atan2(dy, dx);
  const quarter = Math.PI / 2;
  const found = [0];
  for (const heading of [start.heading, goal.heading]) {
    const relative = wrapTo2Pi(wrapTo2Pi(heading) - theta);
    let angle = wrapToPi(theta) + (above ? relative % quarter : (relative - TAU) % -quarter);
    for (let i = 0; i < 2; i++) {
      if (above ? !(angle < Math.PI) : !(angle > -Math.PI)) break;
      found.push(dx - dy / Math.tan(angle));
      angle += above ? quarter : -quarter;
    }
  }
  const sorted = found.filter((d) => Number.isFinite(d) && d >= 0).sort((a, b) => a - b);
  return sorted.filter((d, i) => i === 0 || !(abs(d - sorted[i - 1]) < EPSILON));
}

/** Shortest Dubins path with a straight, for a goal that is far enough away. */
function shortestDubins(dx: number, dy: number, psi1: number, psi2: number, radius: number): number {
  const turn = (a: number) => {
    const b = wrapTo2Pi(a);
    return TAU - b < 5e-7 ? 0 : b;
  };
  let best = Infinity;
  for (const s1 of [1, -1]) {
    for (const s2 of [1, -1]) {
      // From the center of the first turning circle to that of the last
      const cx = dx / radius - s2 * sin(psi2) + s1 * sin(psi1);
      const cy = dy / radius + s2 * cos(psi2) - s1 * cos(psi1);
      const squared = cx * cx + cy * cy - (s1 === s2 ? 0 : 4);
      if (squared < 0) continue;
      const straight = sqrt(squared);
      const heading = atan2(cy, cx) + (s1 === s2 ? 0 : s1 * atan2(2, straight));
      best = min(best, turn(s1 * (heading - psi1)) + straight + turn(s2 * (psi2 - heading)));
    }
  }
  return best * radius;
}

/** How far away the goal has to be for these headings, in turn radii. Never above 4. */
export function longPathDistance(psi1: number, psi2: number, bearing: number): number {
  const half = 0.5 * (psi1 - psi2);
  const phi = 0.5 * (psi1 + psi2) - bearing;
  return abs(sin(phi + half)) + abs(sin(phi - half)) + 2 * sqrt(max(0, 1 - (cos(half) * cos(phi)) ** 2));
}

/** The part of an interval that is within 4R of the start, or undefined if there is none. */
export function within4R({ start, goal, radius }: Problem, from: number, to: number): [number, number] | undefined {
  const dy = goal.y - start.y;
  if (abs(dy) > 4 * radius) return undefined;
  const half = sqrt(16 * radius * radius - dy * dy);
  const lo = max(to, start.x - half);
  const hi = min(from, start.x + half);
  return lo > hi ? undefined : [lo, hi];
}

/** True if the goal stays far enough away all over the interval. */
function passesLongPathTest(p: Problem, from: number, to: number): boolean {
  const inside = within4R(p, from, to);
  if (!inside) return true;
  const { start, goal, radius } = p;
  const dy = goal.y - start.y;
  const psi1 = wrapTo2Pi(start.heading);
  const psi2 = wrapTo2Pi(goal.heading);
  const [lo, hi] = inside;
  const step = (hi - lo) / 8;
  let before = 0;
  for (let i = 0; i < 9; i++) {
    const dx = lo + i * step - start.x;
    const distance = hypot(dx, dy);
    if (distance === 0) return false;
    const margin = distance / radius - longPathDistance(psi1, psi2, atan2(dy, dx));
    if (margin <= 0) return false;
    if (i > 0) {
      // Between two samples, the margin cannot fall faster than this.
      const last = dx - step;
      const nearest = last * dx <= 0 ? abs(dy) : min(hypot(last, dy), distance);
      const rate = nearest === 0 ? Infinity : 1 / radius + (4 * abs(dy)) / (nearest * nearest);
      if (min(margin, before) <= rate * 0.5 * step) return false;
    }
    before = margin;
  }
  return true;
}

/** Earlier work's test: the goal never comes within 4R. */
const passes4RTest = (p: Problem, from: number, to: number) => within4R(p, from, to) === undefined;

/** The answer to a switching condition for every goal position from lo to hi, or 0 if it changes in between. */
function sideOverInterval(p: Problem, psi1: number, psi2: number, lo: number, hi: number, c: SwitchingCondition): Side {
  const { start, goal, radius: r } = p;
  const d = c.of === 'LSL' ? 1 : -1;
  // From the center of the start's turning circle to that of the goal's, which is at (x + a, b)
  const a = -d * r * (sin(psi2) - sin(psi1)) - start.x;
  let b = goal.y + d * r * cos(psi2) - (start.y + d * r * cos(psi1));
  const size = abs(start.x) + abs(start.y) + abs(goal.y) + 2 * r + (Number.isFinite(hi) ? abs(hi) : 0);
  if (abs(b) <= max(EPSILON, 8 * Number.EPSILON * size)) b = 0;

  const heading = c.turn === 'first' ? psi1 : psi2;
  const sense = longerIsLeft(c) ? 1 : -1;
  let slope = sense * sin(heading);
  if (abs(slope) <= 8 * Number.EPSILON) slope = 0;
  const offset = -sense * b * cos(heading);
  const side = (x: number): Side => {
    if (!Number.isFinite(x)) {
      if (slope !== 0) return slope > 0 ? 1 : -1;
      return offset < 0 ? 1 : offset > 0 ? -1 : 0;
    }
    const term = slope * (x + a);
    const f = term + offset;
    // Below the rounding error, the sign means nothing.
    if (!(abs(f) > max(EPSILON, 8 * Number.EPSILON * (abs(term) + abs(offset))))) return 0;
    return f < 0 ? 1 : -1;
  };
  // The expression is linear in x, so the same sign at both ends holds everywhere in between.
  return side(lo) === side(hi) ? side(lo) : 0;
}
