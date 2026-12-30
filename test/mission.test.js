// Compares the mission figure with Table II of the paper.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { dubinsTrack } from '../src/data/dubins-track.ts';
import { mission } from '../src/data/tables.ts';
import { fly, route, times, waypoints } from '../src/lib/mission.ts';

test('the trochoidal paths take as long as in Table II', () => {
  const steps = route(waypoints[0], waypoints[1]);
  let step = steps.next();
  while (!step.done) step = steps.next();
  const routed = step.value.reduce((sum, leg) => sum + leg.time, 0);
  const legs = [routed, ...waypoints.slice(2).map((to, i) => fly(waypoints[i + 1], to).time)];
  legs.push(legs.reduce((a, b) => a + b));
  assert.deepEqual(
    legs.map((t) => t.toFixed(1)),
    mission.rows.map((r) => r.cells[2]),
  );
});

test('the Dubins track takes as long as in Table II', () => {
  const points = dubinsTrack.flatMap((x, i) => (i % 2 ? [] : [[x, dubinsTrack[i + 1]]]));
  // The track has only a point every 17 m or so, so allow a second.
  assert.ok(Math.abs(times(points).at(-1) - Number(mission.rows.at(-1).cells[4])) < 1);
});
