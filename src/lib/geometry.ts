import { turns, type Problem, type Solution } from './solver.ts';

export type Point = [number, number];

/** The aircraft of the figures from above, flying to the right. It is 28 units long, around 0, 0. */
export const aircraft =
  'M15 0C15 1.5 12.5 2.4 9 2.5L4.5 2.7 2.2 17.5H-1.8L-2 2.5-9.6 1.5-10.8 6.5H-13.4L-12.8 0-13.4-6.5H-10.8L-9.6-1.5-2-2.5-1.8-17.5H2.2L4.5-2.7 9-2.5C12.5-2.4 15-1.5 15 0Z';

// In the functions below, `air` says which frame the picture is in: 0 is over the ground, and 1 is
// relative to the air. In between, the frame moves with that share of the wind, which is how one
// picture turns into the other.

const TAU = 2 * Math.PI;
const FINEST = Math.PI / 45;

/** The points of a path, from its start until `until` seconds. */
export function trace(p: Problem, s: Solution, air: number, until = s.time): Point[] {
  const drift = p.wind * (1 - air);
  let { x, y, heading } = p.start;
  let left = until;
  const points: Point[] = [[x, y]];
  turns[s.type].forEach((d, part) => {
    const lasts = Math.min(s.parts[part], left);
    if (lasts <= 0) return;
    left -= lasts;
    const steps = d === 0 ? 1 : Math.ceil((lasts * p.airspeed) / p.radius / FINEST);
    const from: Point = [x, y];
    const before = heading;
    for (let i = 1; i <= steps; i++) {
      const t = (i * lasts) / steps;
      if (d === 0) {
        x = from[0] + (p.airspeed * Math.cos(before) + drift) * t;
        y = from[1] + p.airspeed * Math.sin(before) * t;
      } else {
        heading = before + (d * p.airspeed * t) / p.radius;
        x = from[0] + d * p.radius * (Math.sin(heading) - Math.sin(before)) + drift * t;
        y = from[1] - d * p.radius * (Math.cos(heading) - Math.cos(before));
      }
      points.push([x, y]);
    }
  });
  return points;
}

/** Where the aircraft points after t seconds. */
export function headingAt(p: Problem, s: Solution, t: number): number {
  let heading = p.start.heading;
  turns[s.type].forEach((d, part) => {
    heading += (d * p.airspeed * Math.min(s.parts[part], Math.max(0, t))) / p.radius;
    t -= s.parts[part];
  });
  return heading;
}

/** The center of the turning circle of a left (1) or right (-1) turn at a pose. */
export function turningCenter(pose: { x: number; y: number; heading: number }, d: number, radius: number): Point {
  return [pose.x - d * radius * Math.sin(pose.heading), pose.y + d * radius * Math.cos(pose.heading)];
}

/**
 * A slower type sometimes needs an extra full turn. It takes as long in the first turn as in the last,
 * so put it in the first, as Fig. 1 does. That keeps the picture clear around the goal.
 */
export function extraTurnFirst(p: Problem, s: Solution): Solution {
  const full = (TAU * p.radius) / p.airspeed;
  const [first, middle, last] = s.parts;
  if (turns[s.type][1] !== 0 || last < full || first >= full) return s;
  return { ...s, parts: [first + full, middle, last - full] };
}
