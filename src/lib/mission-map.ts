// The behavior of MissionMap.astro: it draws the wind, runs the search for the blocked first leg, and
// flies the mission on both kinds of paths.
import { dubinsTrack } from '../data/dubins-track';
import type { Point } from './geometry';
import { area, fly, route, times, waypoints, windAt } from './mission';

/** How much faster than real time the aircraft fly. */
const FASTER = 100;
/** How long each step of the search stays before the next one, in milliseconds. */
const STEP = 130;

/** The map in its own units of 4 m, with y down. */
export const map = { width: area.width / 4, height: area.height / 4 };
export const toMap = ([x, y]: Point): Point => [(x - area.x) / 4, (area.y + area.height - y) / 4];
const command = (p: Point, i: number) => (i ? 'L' : 'M') + toMap(p).map((v) => v.toFixed(1)).join(' ');
export const line = (points: Point[]) => points.map(command).join('');
/** Every nth point and the last one, to keep the drawing light. */
export const thin = (points: Point[], n: number) => points.filter((_, i) => i % n === 0 || i === points.length - 1);

export const dubins = dubinsTrack.flatMap((x, i): Point[] => (i % 2 ? [] : [[x, dubinsTrack[i + 1]]]));
/** The trochoidal paths of the mission, given those of the first leg. */
export const trochoids = (first: Point[]) => [...first, ...waypoints.slice(2).flatMap((to, i) => fly(waypoints[i + 1], to).points)];

/** The wind as in the video: darker where it is strong, with streaks that point along it. */
function drawWind(canvas: HTMLCanvasElement) {
  const { clientWidth: w, clientHeight: h } = canvas;
  const sharp = window.devicePixelRatio || 1;
  canvas.width = w * sharp;
  canvas.height = h * sharp;
  const g = canvas.getContext('2d')!;
  const at = (x: number, y: number) => windAt(area.x + x * area.width, area.y + (1 - y) * area.height);

  // A few cells, scaled up smoothly
  const small = document.createElement('canvas');
  [small.width, small.height] = [56, 44];
  const cells = small.getContext('2d')!;
  for (let i = 0; i < small.width; i++) {
    for (let j = 0; j < small.height; j++) {
      cells.fillStyle = `rgb(143 168 180 / ${0.5 * (Math.hypot(...at((i + 0.5) / small.width, (j + 0.5) / small.height)) / 12) ** 1.5})`;
      cells.fillRect(i, j, 1, 1);
    }
  }
  g.imageSmoothingQuality = 'high';
  g.drawImage(small, 0, 0, canvas.width, canvas.height);

  g.scale(sharp, sharp);
  const gap = Math.max(20, w / 24);
  for (let row = 0; row * gap < h; row++) {
    for (let column = 0; column * gap < w; column++) {
      const x = (column + 0.5 + 0.35 * Math.sin(row * 2.4 + column)) * gap;
      const y = (row + 0.5 + 0.35 * Math.cos(column * 1.7 + row)) * gap;
      const [wx, wy] = at(x / w, y / h);
      const speed = Math.hypot(wx, wy);
      const length = gap * (0.15 + (0.75 * speed) / 12);
      g.save();
      g.translate(x, y);
      g.rotate(Math.atan2(-wy, wx));
      const fade = g.createLinearGradient(-length / 2, 0, length / 2, 0);
      fade.addColorStop(0, 'rgb(104 127 138 / 0)');
      fade.addColorStop(1, 'rgb(104 127 138 / 0.65)');
      g.fillStyle = fade;
      g.beginPath();
      g.moveTo(-length / 2, 0);
      g.lineTo(length / 2, -0.9);
      g.lineTo(length / 2, 0.9);
      g.fill();
      g.restore();
    }
  }
}

const frame = () => new Promise<number>(requestAnimationFrame);

export function missionMap(root: HTMLElement) {
  const one = <T extends Element>(selector: string) => root.querySelector<T>(selector)!;
  const box = one<HTMLElement>('[data-box]');
  const canvas = one<HTMLCanvasElement>('canvas');
  const search = one<SVGGElement>('[data-search]');
  const status = one<HTMLElement>('[data-status]');
  const button = one<HTMLButtonElement>('[data-play]');

  /** One of the two flights: its line, its aircraft, and its bar. */
  const flight = (name: string, points: Point[]) => {
    const bar = one<HTMLElement>(`[data-bar="${name}"]`);
    // End at the time that Table II has, although the drawing has fewer points than the planner
    const lasts = Number(bar.dataset.seconds);
    const drawn = times(points);
    const at = drawn.map((t) => (t * lasts) / drawn.at(-1)!);
    // Where the nose points: the way over the ground, without the wind's share
    const noses = points.map(([x, y], i) => {
      const [a, b] = [Math.max(0, i - 1), Math.min(points.length - 1, i + 1)];
      const [wx, wy] = windAt(x, y);
      const between = Math.max(1e-6, at[b] - at[a]);
      return Math.atan2((points[b][1] - points[a][1]) / between - wy, (points[b][0] - points[a][0]) / between - wx);
    });
    const commands = points.map(command);
    const path = one<SVGPathElement>(`[data-path="${name}"]`);
    const aircraft = one<SVGElement>(`[data-aircraft="${name}"]`);
    let passed = 0;
    let flown = '';
    return {
      lasts,
      fly(t: number) {
        while (passed < points.length - 1 && at[passed + 1] <= t) flown += commands[passed++];
        const i = Math.min(passed, points.length - 2);
        const share = Math.min(1, (t - at[i]) / Math.max(1e-6, at[i + 1] - at[i]));
        const here: Point = [0, 1].map((k) => points[i][k] + share * (points[i + 1][k] - points[i][k])) as Point;
        path.setAttribute('d', `${flown}${commands[passed]}${command(here, 1)}`);
        const turn = noses[i + 1] - noses[i];
        const nose = noses[i] + share * (turn - 2 * Math.PI * Math.round(turn / (2 * Math.PI)));
        const [x, y] = toMap(here);
        const k = box.clientWidth / map.width;
        aircraft.style.transform = `translate(${(x * k).toFixed(1)}px, ${(y * k).toFixed(1)}px) rotate(${(-nose).toFixed(3)}rad)`;
        bar.style.setProperty('--now', String(t / lasts));
        one(`[data-time="${name}"]`).textContent = String(Math.round(t));
      },
    };
  };

  /** Counts the plays, so that a new one ends the one before. */
  let plays = 0;
  const play = async () => {
    const mine = ++plays;
    /** Runs until `step` says stop. A hidden page has no frames, so it waits there. */
    const each = async (step: (passed: number) => boolean) => {
      for (let before = performance.now(), passed = 0; ; ) {
        const now = await frame();
        if (mine !== plays) return false;
        passed += Math.min(60, now - before);
        before = now;
        if (!step(passed)) return true;
      }
    };
    root.dataset.phase = 'search';
    search.replaceChildren();
    for (const el of root.querySelectorAll('[data-path], [data-plan]')) el.setAttribute('d', '');
    for (const el of root.querySelectorAll<HTMLElement>('[data-bar]')) el.style.setProperty('--now', '0');
    for (const el of root.querySelectorAll('[data-time]')) el.textContent = '0';

    const steps = route(waypoints[0], waypoints[1]);
    let tried = 0;
    let step = steps.next();
    while (!step.done) {
      const clear = step.value.filter((leg) => leg.time < Infinity);
      search.insertAdjacentHTML('beforeend', `<path d="${clear.map((leg) => line(thin(leg.points, 8))).join('')}"/>`);
      tried += step.value.length;
      status.textContent = `A* search: ${tried.toLocaleString('en-US')} paths tried`;
      if (!(await each((passed) => passed < STEP))) return;
      step = steps.next();
    }
    const planned = trochoids(step.value.flatMap((leg) => leg.points));
    one('[data-plan="trochoid"]').setAttribute('d', line(thin(planned, 5)));
    if (!(await each((passed) => passed < 700))) return;

    root.dataset.phase = 'flight';
    one('[data-plan="dubins"]').setAttribute('d', line(dubins));
    status.textContent = `The mission at ${FASTER} times real speed`;
    const flights = [flight('dubins', dubins), flight('trochoid', thin(planned, 3))];
    const lasts = Math.max(...flights.map((f) => f.lasts));
    const landed = await each((passed) => {
      const t = Math.min(lasts, (passed / 1000) * FASTER);
      for (const f of flights) f.fly(Math.min(t, f.lasts));
      return t < lasts;
    });
    if (!landed) return;
    root.dataset.phase = 'done';
    status.textContent = '';
    for (const el of button.querySelectorAll<HTMLElement>('[data-icon]')) el.hidden = el.dataset.icon !== 'replay';
    one('[data-label]').textContent = 'Replay';
  };
  button.addEventListener('click', play);

  new ResizeObserver(() => canvas.clientWidth && drawWind(canvas)).observe(canvas);
}
