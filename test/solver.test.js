// Compares the solver in the page with version 2.0.0 of the C++ library. Each case in cases.json is the
// start heading, the goal's x, y, and heading, the wind speed, the arrival time of each type, and the
// types that are left with the 4R test, with the tighter test, and with the switching inequalities as
// well. The start is at the origin, the airspeed is 20 m/s, and the turn radius is 70 m.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import { extraTurnFirst, trace } from '../src/lib/geometry.ts';
import { classify, pathTypes, solveType } from '../src/lib/solver.ts';

const cases = JSON.parse(readFileSync(new URL('cases.json', import.meta.url), 'utf8')).map(
  ([startHeading, x, y, heading, wind, times, ...left]) => ({
    problem: { start: { x: 0, y: 0, heading: startHeading }, goal: { x, y, heading }, wind, airspeed: 20, radius: 70 },
    times,
    left,
  }),
);
const names = (types) => (types.length === 6 ? 'all' : [...types].sort().join(' '));

test('every type takes as long as in the library', () => {
  for (const { problem, times } of cases) {
    pathTypes.forEach((type, i) => {
      const time = solveType(problem, type)?.time ?? null;
      const same = time === null || times[i] === null ? time === times[i] : Math.abs(time - times[i]) < 1e-7 * time;
      assert.ok(same, `${type}: ${time} s here, ${times[i]} s in the library, for ${JSON.stringify(problem)}`);
    });
  }
});

test('the same types are ruled out as in the library', () => {
  for (const { problem, left } of cases) {
    const tighter = classify(problem);
    const mine = [classify(problem, '4R').afterTable, tighter.afterTable, tighter.afterSwitching].map(names);
    assert.deepEqual(mine, left, JSON.stringify(problem));
  }
});

test('every path ends at the goal', () => {
  for (const { problem } of cases) {
    for (const type of pathTypes) {
      const solution = solveType(problem, type);
      if (!solution) continue;
      const [x, y] = trace(problem, extraTurnFirst(problem, solution), 0).at(-1);
      const miss = Math.hypot(x - problem.goal.x, y - problem.goal.y);
      assert.ok(miss < 1e-4, `${type} misses by ${miss} m for ${JSON.stringify(problem)}`);
    }
  }
});
