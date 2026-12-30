// The waypoint mission of Fig. 5 in the paper: its wind, its keep-out zones, and the A* search that
// routes a leg whose direct path is blocked. `npm test` compares the flight times with Table II.
import type { Point } from './geometry.ts';
import { fastestPath, turns, type Pose, type Problem, type Solution } from './solver.ts';

const AIRSPEED = 15;
const RADIUS = 150;

/** The part of the world that the map shows, in meters. */
export const area = { x: 150, y: 230, width: 2850, height: 2320 };

export const waypoints: Pose[] = [
  { x: 800, y: 600, heading: 1.57 },
  { x: 800, y: 2200, heading: 1.2 },
  { x: 2000, y: 2400, heading: 0 },
  { x: 2000, y: 1800, heading: 3.14159 },
  { x: 2000, y: 1100, heading: -1.4 },
  { x: 2200, y: 800, heading: -1.75 },
];

export const zones = [
  { x: 600, y: 1850, r: 140 },
  { x: 1050, y: 1850, r: 140 },
  { x: 800, y: 1450, r: 140 },
  { x: 600, y: 1050, r: 140 },
  { x: 1050, y: 1050, r: 140 },
];

/** A steady flow with two swirls in it. */
export function windAt(x: number, y: number): Point {
  let [wx, wy] = [1, 0.27];
  for (const swirl of [
    { x: 1550, y: 1500, core: 500, strength: 1.6e4 },
    { x: 500, y: 750, core: 350, strength: -1e4 },
  ]) {
    const [dx, dy] = [x - swirl.x, y - swirl.y];
    const r = Math.max(Math.hypot(dx, dy), 1e-9);
    const along = r < swirl.core ? (swirl.strength * r) / (2 * Math.PI * swirl.core ** 2) : swirl.strength / (2 * Math.PI * r);
    wx -= (along * dy) / r;
    wy += (along * dx) / r;
  }
  const speed = 1.6 * Math.hypot(wx, wy);
  const share = -1.6 * Math.min(1, (0.8 * AIRSPEED) / speed);
  return [wx * share, wy * share];
}

/** One path: its points over the ground, and how long it takes to fly in the real wind. */
export interface Leg {
  points: Point[];
  /** Infinite if it crosses a keep-out zone. */
  time: number;
}

const SPACING = 2;

/** Plans as if the wind halfway held everywhere, and then times the path in the wind along it. */
export function fly(from: Pose, to: Pose): Leg {
  const [wx, wy] = windAt((from.x + to.x) / 2, (from.y + to.y) / 2);
  // The solver has the wind along +x, so turn everything into the wind and back.
  const bearing = Math.atan2(wy, wx);
  const [c, s] = [Math.cos(bearing), Math.sin(bearing)];
  const turned = (p: Pose): Pose => ({ x: p.x * c + p.y * s, y: p.y * c - p.x * s, heading: p.heading - bearing });
  const problem: Problem = { start: turned(from), goal: turned(to), wind: Math.hypot(wx, wy), airspeed: AIRSPEED, radius: RADIUS };
  const solution = fastestPath(problem);
  if (!solution) return { points: [], time: Infinity };
  const points = sample(problem, solution).map(([x, y]): Point => [x * c - y * s, x * s + y * c]);
  points.push([to.x, to.y]);
  const blocked = points.some(([x, y]) => zones.some((z) => Math.hypot(x - z.x, y - z.y) < z.r));
  return { points, time: blocked ? Infinity : times(points).at(-1)! };
}

/** Points along a path over the ground, about `SPACING` meters apart. */
function sample(p: Problem, s: Solution): Point[] {
  let { x, y, heading } = p.start;
  const points: Point[] = [];
  turns[s.type].forEach((d, part) => {
    const lasts = s.parts[part];
    const at = (t: number): [number, number, number] => {
      if (d === 0) return [x + (p.airspeed * Math.cos(heading) + p.wind) * t, y + p.airspeed * Math.sin(heading) * t, heading];
      const h = heading + (d * p.airspeed * t) / p.radius;
      return [x + d * p.radius * (Math.sin(h) - Math.sin(heading)) + p.wind * t, y - d * p.radius * (Math.cos(h) - Math.cos(heading)), h];
    };
    const speed = d === 0 ? Math.hypot(p.airspeed * Math.cos(heading) + p.wind, p.airspeed * Math.sin(heading)) : p.airspeed;
    for (let t = 0; t < lasts; t += SPACING / speed) points.push(at(t).slice(0, 2) as Point);
    [x, y, heading] = at(lasts);
  });
  return points;
}

/** When the aircraft is at each point, pointing into the wind as far as it needs to stay on the path. */
export function times(points: Point[]): number[] {
  const at = [0];
  for (let i = 1; i < points.length; i++) {
    const [[x0, y0], [x1, y1]] = [points[i - 1], points[i]];
    const length = Math.hypot(x1 - x0, y1 - y0);
    if (length < 1e-9) {
      at.push(at[i - 1]);
      continue;
    }
    const [wx, wy] = windAt((x0 + x1) / 2, (y0 + y1) / 2);
    const [tx, ty] = [(x1 - x0) / length, (y1 - y0) / length];
    const across = wx * ty - wy * tx;
    at.push(at[i - 1] + length / (wx * tx + wy * ty + Math.sqrt(AIRSPEED ** 2 - across ** 2)));
  }
  return at;
}

const GRID = 15;
const HEADINGS = 16;
const CELL = 2600 / (GRID - 1);

interface Node {
  pose: Pose;
  /** The least time to get here so far. */
  time: number;
  before?: Node;
  leg?: Leg;
}

/**
 * A* over a lattice of positions and headings. It yields the paths that it tries, one step of the
 * search at a time, and returns the route.
 */
export function* route(from: Pose, to: Pose): Generator<Leg[], Leg[]> {
  // At most 0.8 of the airspeed of wind from behind, so this never overestimates.
  const atLeast = (p: Pose) => Math.hypot(to.x - p.x, to.y - p.y) / (1.8 * AIRSPEED);
  const START = -1;
  const GOAL = -2;
  const nodes = new Map<number, Node>([[START, { pose: from, time: 0 }]]);
  const open: [number, number][] = [[atLeast(from), START]];

  while (open.length) {
    let first = 0;
    open.forEach(([cost, id], i) => {
      if (cost < open[first][0] || (cost === open[first][0] && id < open[first][1])) first = i;
    });
    const [[cost, id]] = open.splice(first, 1);
    if (id === GOAL) break;
    const node = nodes.get(id)!;
    if (cost > node.time + atLeast(node.pose) + 1e-9) continue;

    const tried: Leg[] = [];
    const attempt = (next: number, pose: Pose) => {
      const leg = fly(node.pose, pose);
      tried.push(leg);
      const time = node.time + leg.time;
      if (!Number.isFinite(time) || time >= (nodes.get(next)?.time ?? Infinity) - 1e-12) return;
      nodes.set(next, { pose, time, before: node, leg });
      open.push([time + (next === GOAL ? 0 : atLeast(pose)), next]);
    };

    attempt(GOAL, to);
    for (let i = 0; i < GRID; i++) {
      for (let j = 0; j < GRID; j++) {
        const [x, y] = [200 + i * CELL, j * CELL];
        const far = Math.hypot(x - node.pose.x, y - node.pose.y);
        if (far < 1e-6 || far > 2.2 * CELL || zones.some((z) => Math.hypot(x - z.x, y - z.y) < z.r)) continue;
        const toward = Math.atan2(y - node.pose.y, x - node.pose.x);
        for (let h = 0; h < HEADINGS; h++) {
          const heading = (h * 2 * Math.PI) / HEADINGS;
          const off = heading - toward;
          if (Math.abs(off - 2 * Math.PI * Math.round(off / (2 * Math.PI))) > Math.PI / 2 + 1e-9) continue;
          attempt((j * GRID + i) * HEADINGS + h, { x, y, heading });
        }
      }
    }
    yield tried;
  }

  const legs: Leg[] = [];
  for (let node = nodes.get(GOAL); node?.leg; node = node.before) legs.unshift(node.leg);
  return legs;
}
