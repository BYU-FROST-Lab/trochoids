// The behavior of PathExplorer.astro: it solves, draws, and lets people drag.
import { extraTurnFirst, headingAt, trace, turningCenter, type Point } from './geometry';
import { classify, longerIsLeft, longPathDistance, pathTypes, quadrant, solveType, turns, within4R } from './solver';
import type { Classification, PathType, Pose, Problem, Solution } from './solver';

// The example of Fig. 1 in the paper: an airspeed of 20 m/s and a turn radius of 70 m.
const AIRSPEED = 20;
const R = 70;
const DEGREE = Math.PI / 180;
/** How much faster than real time the aircraft fly. */
const FASTER = 7;
/** At rest, the aircraft is drawn this far along its path. */
const AT_REST = 0.62;
/** The farthest the goal can be from the start. */
const FARTHEST = 14 * R;
/** Lengths on the map, in pixels: the heading arrows, and the quadrants at the start and the goal. */
const ARROW = 46;
const WEDGE = 36;

export interface Example {
  /** The start heading, in degrees. */
  start: number;
  /** The goal's position in turn radii, and its heading in degrees. */
  goal: number[];
  /** The wind speed as a share of the airspeed. */
  wind: number;
}

/** Eases in and out, as cubic-bezier(0.4, 0, 0.2, 1) does in CSS. */
export function ease(x: number): number {
  let lo = 0;
  let hi = 1;
  for (let i = 0; i < 24; i++) {
    const m = (lo + hi) / 2;
    if (1.2 * (1 - m) ** 2 * m + 0.6 * (1 - m) * m * m + m ** 3 < x) lo = m;
    else hi = m;
  }
  return 3 * (1 - lo) * lo * lo + lo ** 3;
}

/**
 * Runs animations on one clock and draws once a frame. A new one replaces the old one of its name. For
 * people who asked their system for less motion, only a flight moves, because they start it themselves.
 */
function animator(draw: () => void, calm: boolean) {
  const running = new Map<string, { from: number; lasts: number; update: (share: number) => void; done?: () => void }>();
  let frame = 0;
  const run = (now: number) => {
    for (const [name, a] of [...running]) {
      const share = Math.min(1, Math.max(0, (now - a.from) / a.lasts));
      a.update(share);
      if (share < 1 || running.get(name) !== a) continue;
      running.delete(name);
      a.done?.();
    }
    draw();
    frame = running.size ? requestAnimationFrame(run) : 0;
  };
  return {
    start(name: string, lasts: number, update: (share: number) => void, done?: () => void) {
      running.set(name, { from: performance.now(), lasts: calm && name !== 'flight' ? 1 : Math.max(1, lasts), update, done });
      frame ||= requestAnimationFrame(run);
    },
    stop: (name: string) => running.delete(name),
  };
}

/** Puts each label where it covers the least of what is drawn, and of the labels before it. */
function labeler(w: number, h: number) {
  const taken: [number, number, number][] = [];
  const avoid = (points: Point[], r: number) => {
    // Along a line, one circle every few pixels
    points.forEach(([x, y], i) => {
      const [x0, y0] = points[i - 1] ?? [x, y];
      const n = Math.max(1, Math.min(60, Math.ceil(Math.hypot(x - x0, y - y0) / 12)));
      for (let k = 1; k <= n; k++) taken.push([x0 + ((x - x0) * k) / n, y0 + ((y - y0) * k) / n, r]);
    });
  };
  const half = (el: SVGElement) => (el.textContent ?? '').length * 3.3 + 3;
  const place = (el: SVGElement, options: Point[]) => {
    const wide = half(el);
    let least = Infinity;
    let best = options[0];
    options.forEach(([x, y], i) => {
      let cost = i * 0.7;
      for (const [bx, by, r] of taken) {
        const d = Math.hypot(Math.max(0, Math.abs(bx - x) - wide), Math.max(0, Math.abs(by - y) - 8));
        if (d < r) cost += r - d + 1;
      }
      cost += 50 * (Math.max(0, wide + 4 - x) + Math.max(0, x + wide + 4 - w) + Math.max(0, 12 - y) + Math.max(0, y + 12 - h));
      if (cost < least) [least, best] = [cost, [x, y]];
    });
    el.setAttribute('x', best[0].toFixed(1));
    el.setAttribute('y', (best[1] + 4.5).toFixed(1));
    for (const dx of [-wide * 0.7, 0, wide * 0.7]) taken.push([best[0] + dx, best[1], 14]);
  };
  return { avoid, place, half };
}
type Labels = ReturnType<typeof labeler>;

const list = (names: string[], word = 'and') => (names.length < 3 ? names.join(` ${word} `) : `${names.slice(0, -1).join(', ')}, ${word} ${names.at(-1)}`);
const seconds = (t: number) => `${t.toFixed(1)}\u00a0s`;

export function explore(root: HTMLElement) {
  const one = <T extends Element>(selector: string) => root.querySelector<T>(selector)!;
  const all = <T extends Element>(selector: string) => [...root.querySelectorAll<T>(selector)];
  const parts = (name: string) => all<SVGElement>(`[data-part="${name}"]`);
  const part = (name: string) => parts(name)[0];
  const set = (name: string, attributes: Record<string, string | number>) => {
    for (const el of parts(name)) for (const [k, v] of Object.entries(attributes)) el.setAttribute(k, typeof v === 'number' ? v.toFixed(1) : v);
  };
  const svg = one<SVGSVGElement>('[data-map]');
  const calm = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

  let step = 1;
  let start: Pose;
  let goal: Pose;
  /** The wind speed as a share of the airspeed. */
  let wind: number;

  // What follows from them
  let problem: Problem;
  let solutions: Partial<Record<PathType, Solution>>;
  let fastest: Solution;
  let found: Classification;
  let earlier: Classification;

  /** What the map shows: its center in meters, and pixels per meter. */
  let view = { x: 0, y: 0, k: 1 };
  let size = { w: 0, h: 0 };
  /** 0 over the ground, 1 relative to the air, and in between while one turns into the other. */
  let air = 0;
  /** Seconds since takeoff while the figure plays, and undefined at rest. */
  let clock: number | undefined;
  /** Where the hand of the drag hint is, in pixels, and whether it holds the goal. */
  let hand: { x: number; y: number; holds: boolean; seen: number } | undefined;

  const px = (x: number) => (x - view.x) * view.k + size.w / 2;
  const py = (y: number) => size.h / 2 - (y - view.y) * view.k;
  const toMap = (points: Point[]) => points.map(([x, y]): Point => [px(x), py(y)]);
  const line = (points: Point[]) => toMap(points).map(([x, y], i) => `${i ? 'L' : 'M'}${x.toFixed(1)} ${y.toFixed(1)}`).join('');

  // -------------------------------------------------------------------------------------------
  // Solving
  // -------------------------------------------------------------------------------------------

  const solve = () => {
    problem = { start, goal, wind: wind * AIRSPEED, airspeed: AIRSPEED, radius: R };
    solutions = {};
    for (const type of pathTypes) {
      const s = solveType(problem, type);
      if (s) solutions[type] = extraTurnFirst(problem, s);
    }
    fastest = Object.values(solutions).reduce((a, b) => (b.time < a.time - 1e-9 ? b : a));
    found = classify(problem);
    earlier = classify(problem, '4R');
  };

  /** Whether the last step has something to decide. */
  const decides = () => found.conditions.length > 0;
  /** Which step's picture to show. When a step is not needed, that is the one that says why. */
  const scene = () => (step > 3 && !found.passes ? 3 : step === 5 && !decides() ? 2 : step);

  /** The types that are still in play after a step. */
  const left = (at: number): PathType[] => {
    if (at < 3 || !found.passes) return pathTypes;
    return at === 3 ? pathTypes.filter((t) => turns[t][1] === 0) : at === 4 ? found.afterTable : found.afterSwitching;
  };

  /** The few words next to a step's title. */
  const count = (at: number): string => {
    if (at === 1) return '6 types';
    if (at === 2) return '';
    if (!found.passes) return at === 3 ? 'does not pass' : 'skipped';
    if (at === 5 && found.afterTable.length === 1) return 'skipped';
    return `${left(at).length} left`;
  };

  /** What a step says about this problem. */
  const say = (at: number): string => {
    const { afterTable, afterSwitching, passes, quadrants } = found;
    if (at === 1) {
      const slowest = Object.values(solutions).reduce((a, b) => (b.time > a.time ? b : a));
      return `${fastest.type} takes ${seconds(fastest.time)}, and ${slowest.type} takes ${seconds(slowest.time)}.`;
    }
    if (at === 2) return wind === 0 ? 'Without wind, the goal stays where it is.' : `They meet after ${seconds(fastest.time)}.`;
    if (at === 3) {
      if (!passes) return 'The goal comes too close, so all six types are solved.';
      const how = earlier.passes ? 'The thick line stays outside 4R, so both tests pass.' : 'Part of the thick line is inside 4R (orange), so only our test passes.';
      return `${how} RLR and LRL are out.`;
    }
    if (!passes) return 'This step is skipped, because the long-path test does not pass.';
    if (at === 4) return `They meet on the thick line. There, start quadrant ${quadrants![0]} and goal quadrant ${quadrants![1]} leave ${afterTable.length === 1 ? 'only ' : ''}${list(afterTable)}.`;
    if (afterTable.length === 1) return `This step is skipped, because the table leaves only ${afterTable[0]}.`;
    const stay = afterTable.length === 2 ? 'both types stay' : 'all three types stay';
    if (!decides()) return `For this entry, the table compares path lengths instead. That is not linear, so ${stay}.`;
    const out = afterTable.filter((t) => !afterSwitching.includes(t));
    const dashed = `${found.conditions.length === 1 ? 'the' : 'a'} dashed line`;
    if (!out.length) return `It can be anywhere on the thick line, which crosses ${dashed}, so ${stay}.`;
    return `It can be anywhere on the thick line, which stays on one side of ${dashed}. That rules out ${list(out)}, and ${
      afterSwitching.length === 1 ? `only ${afterSwitching[0]} is` : `${list(afterSwitching)} are`
    } solved.`;
  };

  const describe = () => {
    for (const el of all('[data-show]')) el.classList.toggle('shown', el.getAttribute('data-show')!.split(' ').includes(String(scene())));
    for (const el of all<HTMLElement>('[data-live]')) el.textContent = say(Number(el.dataset.live));
    for (const el of all<HTMLElement>('[data-count]')) el.textContent = count(Number(el.dataset.count));
    for (const type of pathTypes) root.style.setProperty(`--${type}`, type === fastest.type ? 'var(--color-copper)' : colors[type]);
    for (const el of all<HTMLElement>('[data-type]')) {
      const type = el.dataset.type as PathType;
      const solution = solutions[type];
      el.classList.toggle('fastest', type === fastest.type);
      el.classList.toggle('out', !left(step).includes(type));
      el.querySelector('[data-time]')!.textContent = solution ? seconds(solution.time) : '–';
    }
    one('[data-wind-value]').textContent = `${(wind * AIRSPEED).toFixed(1)}\u00a0m/s`;
  };
  const colors = Object.fromEntries(pathTypes.map((t) => [t, getComputedStyle(root).getPropertyValue(`--${t}`)])) as Record<PathType, string>;

  /** Marks the entry of the small table that applies while the goal is at x. */
  const markTable = (x: number) => {
    const bearing = Math.atan2(goal.y - start.y, x - start.x);
    const entry = [start, goal].map((p) => quadrant(p.heading - bearing));
    one('[data-table]').classList.toggle('unused', !found.passes);
    for (const cell of all<HTMLElement>('[data-cell]')) cell.classList.toggle('on', found.passes && cell.dataset.cell === entry.join(''));
    return { bearing, entry };
  };

  // -------------------------------------------------------------------------------------------
  // Drawing
  // -------------------------------------------------------------------------------------------

  const arrow = (x: number, y: number, heading: number, length: number, head: number) => {
    const [c, s] = [Math.cos(heading), -Math.sin(heading)];
    const at = (along: number, across: number) => `${(x + along * c - across * s).toFixed(1)} ${(y + along * s + across * c).toFixed(1)}`;
    return `M${at(0, 0)}L${at(length - head, 0)}M${at(length, 0)}L${at(length - head * 1.35, head * 0.55)}L${at(length - head * 1.35, -head * 0.55)}Z`;
  };
  const circle = ([x, y]: Point, r: number, attributes = '') => `<circle cx="${px(x).toFixed(1)}" cy="${py(y).toFixed(1)}" r="${r.toFixed(1)}" ${attributes}/>`;
  const put = (selector: string, [x, y]: Point) => {
    one(selector).setAttribute('cx', x.toFixed(1));
    one(selector).setAttribute('cy', y.toFixed(1));
  };

  const draw = () => {
    const { w, h } = size;
    if (!w) return;
    const showing = scene();
    const now = clock ?? AT_REST * fastest.time;
    const drifted = air * problem.wind * now;
    const met = goal.x - problem.wind * fastest.time;
    const edge = view.x - w / 2 / view.k - R;
    const labels = labeler(w, h);
    drawGround(drifted);
    for (const pose of [start, goal]) {
      const [x, y] = [px(pose.x), py(pose.y)];
      labels.avoid([[x, y], [x + ARROW * Math.cos(pose.heading), y - ARROW * Math.sin(pose.heading)]], 9);
      labels.avoid([[x, y]], 16);
    }

    if (showing === 1 || air < 1) drawTypes(now);
    if (showing < 3) drawFastest(now, labels);
    if (showing > 1 && showing < 5) drawDrift(met, edge, labels);
    const labelTest = showing === 3 ? drawLongPathTest(edge, labels) : undefined;
    if (showing === 4) drawQuadrants(clock === undefined ? met : goal.x - drifted, labels);
    else markTable(met);
    if (showing === 5) drawSwitching(edge, clock === undefined ? 0 : drifted, labels);

    part('moving-goal').style.opacity = clock !== undefined && showing > 1 ? '1' : '0';
    part('aircraft').style.opacity = showing === 1 || (showing === 2 && clock !== undefined) ? '1' : '0';
    set('moving-goal', { cx: px(goal.x - drifted), cy: py(goal.y) });
    drawHandles(labels);
    labelTest?.();
  };

  const drawHandles = (labels: Labels) => {
    for (const [name, pose] of [['start', start], ['goal', goal]] as const) {
      const at: Point = [px(pose.x), py(pose.y)];
      const tip: Point = [at[0] + (ARROW - 5) * Math.cos(pose.heading), at[1] - (ARROW - 5) * Math.sin(pose.heading)];
      one(`[data-arrow="${name}"]`).setAttribute('d', arrow(at[0], at[1], pose.heading, ARROW, 11));
      put(`[data-spot="${name}"]`, at);
      for (const kind of ['halo', 'grab']) {
        put(`[data-${kind}="${name}-move"]`, at);
        put(`[data-${kind}="${name}-turn"]`, tip);
      }
      // Behind the arrow if there is room, or else to its sides
      const el = one<SVGElement>(`[data-name="${name}"]`);
      const options = [180, 135, 225, 90, 270].map((turn): Point => {
        const a = pose.heading + turn * DEGREE;
        return [at[0] + (21 + labels.half(el)) * Math.cos(a), at[1] - 28 * Math.sin(a)];
      });
      labels.place(el, options);
    }
    const el = part('hand');
    el.style.opacity = String(hand?.seen ?? 0);
    if (!hand) return;
    el.setAttribute('transform', `translate(${hand.x.toFixed(1)} ${hand.y.toFixed(1)})`);
    one<SVGElement>('[data-hand="open"]').style.display = hand.holds ? 'none' : '';
    one<SVGElement>('[data-hand="closed"]').style.display = hand.holds ? '' : 'none';
  };

  /** The grid belongs to the ground, with one square to a turn radius. The wind belongs to the air. */
  const drawGround = (drifted: number) => {
    const { w, h } = size;
    let grid = '';
    const [x0, y0] = [view.x - w / 2 / view.k + drifted, view.y - h / 2 / view.k];
    for (let i = Math.ceil(x0 / R); i * R < x0 + w / view.k; i++) grid += `M${px(i * R - drifted).toFixed(1)} 0V${h}`;
    for (let i = Math.ceil(y0 / R); i * R < y0 + h / view.k; i++) grid += `M0 ${py(i * R).toFixed(1)}H${w}`;
    set('grid', { d: grid });

    // Faint streaks that end in nothing behind them, as in the video
    const blown = (clock ?? 0) * problem.wind * (1 - air) * view.k;
    const n = Math.round((w * h) / 13000);
    let streaks = '';
    for (let i = 0; i < n; i++) {
      const length = (14 + 80 * wind) * (0.6 + 0.8 * ((i * 0.37) % 1));
      const x = ((((i * 0.618) % 1) * (w + 120) + blown) % (w + 120)) - 10;
      const y = ((i + 0.5) / n) * h;
      streaks += `M${(x - length).toFixed(1)} ${y.toFixed(1)}L${x.toFixed(1)} ${(y - 0.9).toFixed(1)}v1.8Z`;
    }
    set('wind', { d: streaks });
    set('wind-arrow', { d: arrow(14, 19, 0, 16 + 44 * wind, 7) });
    part('wind-key').querySelector('text')!.setAttribute('x', String(24 + 44 * wind + 14));
    part('wind-key').querySelector('text')!.setAttribute('y', '23.5');
    for (const name of ['wind', 'wind-key']) part(name).style.opacity = String(wind === 0 ? 0 : 1 - air);
  };

  const drawTypes = (now: number) => {
    for (const type of pathTypes) {
      const s = solutions[type];
      const other = s && type !== fastest.type;
      one(`[data-path="${type}"]`).setAttribute('d', other ? line(trace(problem, s, air)) : '');
      const flying = other && step === 1 && clock !== undefined;
      one<SVGElement>(`[data-dot="${type}"]`).style.opacity = flying ? '1' : '0';
      if (flying) put(`[data-dot="${type}"]`, toMap(trace(problem, s, air, Math.min(now, s.time))).at(-1)!);
    }
  };

  const drawFastest = (now: number, labels: Labels) => {
    const path = trace(problem, fastest, air);
    set('fastest', { d: line(path) });
    labels.avoid(toMap(path), 5);
    const [x, y] = toMap(trace(problem, fastest, air, now)).at(-1)!;
    const turn = (-headingAt(problem, fastest, now) / DEGREE).toFixed(1);
    set('aircraft', { transform: `translate(${x.toFixed(1)} ${y.toFixed(1)}) rotate(${turn})` });
  };

  /** The goal's way upwind, seen from the air */
  const drawDrift = (met: number, edge: number, labels: Labels) => {
    const showing = scene();
    const y = goal.y;
    const last = found.intervals.at(-1)!;
    const far = Math.max(last.to, edge);
    const end = showing === 2 ? met : Math.min(met, far);
    set('track', { d: line([[goal.x, y], [end, y]]) });
    set('track-rest', { d: wind === 0 ? '' : line([[end, y], [edge, y]]) });
    const middle = px((goal.x + met) / 2);
    set('drift-arrow', { d: showing < 4 && (goal.x - met) * view.k > 40 ? `M${(middle - 7).toFixed(1)} ${py(y).toFixed(1)}l12 -5.5v11Z` : '' });
    // The thick line: in step 3 all that the test checks, and in step 4 where one table entry applies
    set('checked', { d: line([[showing === 4 ? last.from : goal.x, y], [far, y]]) });
    const ticks = [last.from, last.to].filter((x) => x > edge);
    set('ticks', { d: ticks.map((x) => `M${px(x).toFixed(1)} ${(py(y) - 8).toFixed(1)}v16`).join('') });
    part('circles').innerHTML = [turningCenter(start, turns[fastest.type][0], R), turningCenter({ ...goal, x: met }, turns[fastest.type][2], R)]
      .map((c) => circle(c, R * view.k))
      .join('');
    if (showing !== 4) set('goal-heading', { d: '' });

    // The goal's place in this frame, and where the aircraft meets it
    const shown = wind > 0 && (showing !== 3 || found.passes);
    for (const name of ['meet', 'meet-label']) part(name).style.display = shown ? '' : 'none';
    if (!shown) return;
    const at = px(goal.x - air * (goal.x - met));
    set('meet', { cx: at, cy: py(y) });
    labels.avoid(toMap([[goal.x, y], [edge, y]]), 5);
    labels.avoid([[at, py(y)]], 9);
    const above = showing === 2 ? turningCenter(goal, turns[fastest.type][2], R)[1] < y : y > start.y;
    const far4 = showing === 4 ? WEDGE - 6 : 0;
    const options: Point[] = [[0, -19], [0, 19], [-40, -19], [40, -19], [-40, 19], [40, 19]].map(([dx, dy]) => [at + dx, py(y) + (above ? 1 : -1) * (dy + Math.sign(dy) * far4)]);
    labels.place(part('meet-label'), options);
  };

  /** Returns how to place its labels, once the start and the goal have their names. */
  const drawLongPathTest = (edge: number, labels: Labels) => {
    const y = goal.y;
    const end = Math.max(found.intervals.at(-1)!.to, edge);
    const reach = (bearing: number) => R * longPathDistance(start.heading, goal.heading, bearing);
    const around = (bearing: number, r: number): Point => [start.x + r * Math.cos(bearing), start.y + r * Math.sin(bearing)];
    set('disc', { cx: px(start.x), cy: py(start.y), r: 4 * R * view.k });
    const boundary = Array.from({ length: 181 }, (_, i) => around(2 * i * DEGREE, reach(2 * i * DEGREE)));
    set('boundary', { d: `${line(boundary)}Z` });
    labels.avoid(toMap(boundary), 4);

    const inside = within4R(problem, goal.x, end);
    set('gained', { d: found.passes && inside && inside[1] > inside[0] ? line([[inside[0], y], [inside[1], y]]) : '' });

    // If the test does not pass, mark where the goal has the least room.
    set('too-close', { d: '' });
    part('too-close-label').style.display = found.passes ? 'none' : '';
    let cross: Point | undefined;
    if (!found.passes) {
      let least = Infinity;
      let at = goal.x;
      for (let i = 0; i <= 200; i++) {
        const x = goal.x + ((end - goal.x) * i) / 200;
        const room = Math.hypot(x - start.x, y - start.y) - reach(Math.atan2(y - start.y, x - start.x));
        if (room < least) [least, at] = [room, x];
      }
      const [cx, cy] = [px(at), py(y)];
      set('too-close', { d: `M${cx - 7} ${cy - 7}l14 14m0-14l-14 14` });
      labels.avoid(toMap([[goal.x, y], [end, y]]), 5);
      labels.avoid([[cx, cy]], 9);
      cross = [cx, cy];
    }

    return () => {
      if (cross) {
        const [cx, cy] = cross;
        const beside = [[0, -20], [0, 20], [-38, -18], [38, -18], [-38, 18], [38, 18], [30, -34], [-30, -34], [30, 34], [-30, 34]];
        labels.place(part('too-close-label'), beside.map(([dx, dy]): Point => [cx + dx, cy + dy]));
      }
      const ours = [270, 300, 240, 330, 210, 0, 180, 30, 150, 60, 120, 90].flatMap((a) => [0.72, 0.56].map((share) => around(a * DEGREE, share * reach(a * DEGREE))));
      labels.place(part('boundary-label'), toMap(ours));
      const half = labels.half(part('ring-label'));
      const outside = [-38, -50, -25, -142, -130, -155, 38, 142].map((a): Point => {
        const [x, yy] = toMap([around(a * DEGREE, 4 * R)])[0];
        return [x + (half + 5) * Math.cos(a * DEGREE), yy - 14 * Math.sin(a * DEGREE)];
      });
      labels.place(part('ring-label'), outside);
    };
  };

  /** The quadrants of the two headings, measured from the direction to the goal, which is at x */
  const drawQuadrants = (x: number, labels: Labels) => {
    const { bearing, entry } = markTable(x);
    const places = [[start.x, start.y], [x, goal.y]] as Point[];
    let lines = line(places);
    let wedges = '';
    toMap(places).forEach(([cx, cy], i) => {
      const at = (angle: number, r: number) => `${(cx + r * Math.cos(angle)).toFixed(1)} ${(cy - r * Math.sin(angle)).toFixed(1)}`;
      for (let k = 0; k < 4; k++) lines += `M${at(bearing + k * 90 * DEGREE, 7)}L${at(bearing + k * 90 * DEGREE, WEDGE + 6)}`;
      const from = bearing + (entry[i] - 1) * 90 * DEGREE;
      wedges += `M${cx.toFixed(1)} ${cy.toFixed(1)}L${at(from, WEDGE)}A${WEDGE} ${WEDGE} 0 0 0 ${at(from + 90 * DEGREE, WEDGE)}Z`;
      labels.avoid([[cx, cy]], WEDGE);
    });
    set('bearing', { d: lines });
    set('wedges', { d: wedges });
    labels.avoid(toMap(places), 4);
    const [gx, gy] = toMap(places)[1];
    set('goal-heading', { d: arrow(gx, gy, goal.heading, ARROW, 11) });
    labels.avoid([[gx, gy], [gx + ARROW * Math.cos(goal.heading), gy - ARROW * Math.sin(goal.heading)]], 9);
    // Each number goes into its quadrant, on the roomier side of the heading
    part('quadrant-numbers').querySelectorAll('text').forEach((text, i) => {
      const from = bearing + (entry[i] - 1) * 90 * DEGREE;
      const heading = [start, goal][i].heading - from;
      const into = heading - 2 * Math.PI * Math.floor(heading / (2 * Math.PI));
      const at = from + (into > 45 * DEGREE ? into / 2 : (into + 90 * DEGREE) / 2);
      const [cx, cy] = toMap(places)[i];
      text.textContent = String(entry[i]);
      text.setAttribute('x', (cx + 24 * Math.cos(at)).toFixed(1));
      text.setAttribute('y', (cy - 24 * Math.sin(at) + 4.5).toFixed(1));
    });
  };

  const drawSwitching = (edge: number, drifted: number, labels: Labels) => {
    const { conditions } = found;
    const d = conditions[0].of === 'LSL' ? 1 : -1;
    const [cx, cy] = turningCenter(start, d, R);
    const [gx, gy] = turningCenter(goal, d, R);
    const last = found.intervals.at(-1)!;
    const ends = [last.from, Math.max(last.to, edge)].map((x): Point => [x + gx - goal.x, gy]);
    set('start-circle', { cx: px(cx), cy: py(cy), r: R * view.k });
    set('goal-circle', { cx: px(gx - drifted), cy: py(gy), r: R * view.k });
    set('center-track', { d: wind === 0 ? '' : line([[gx, gy], [edge, gy]]) });
    set('center-interval', { d: line(ends) });
    part('centers').innerHTML = [circle([cx, cy], 5, 'fill="#4f6b78"'), circle([gx - drifted, gy], 5, 'fill="#4f6b78"'), ...ends.map((e) => circle(e, 5, 'fill="#273d47"'))].join('');

    // Only the half of each line on the goal's side of the start counts.
    const up = gy >= cy;
    const cuts = conditions
      .map((c) => (c.turn === 'first' ? start.heading : goal.heading))
      .map((a) => a - Math.PI * Math.floor(a / Math.PI) - (up ? 0 : Math.PI));
    const along = (angle: number, r: number): Point => [cx + r * Math.cos(angle), cy + r * Math.sin(angle)];
    set('switching-line', { d: cuts.map((a) => line([[cx, cy], along(a, (size.w + size.h) / view.k)])).join('') });
    for (const a of cuts) labels.avoid(toMap([[cx, cy], along(a, 8 * R)]), 4);
    labels.avoid(toMap(ends), 6);
    if (wind > 0) labels.avoid(toMap([[gx, gy], [edge, gy]]), 4);
    for (const c of [[gx, gy], [cx, cy]] as Point[]) labels.avoid(toMap([c]), 8);

    /** The types that can be the fastest if the goal's center is in this direction. */
    const stays = (angle: number): PathType[] => {
      for (const c of conditions) {
        const heading = c.turn === 'first' ? start.heading : goal.heading;
        const isLeft = Math.sin(angle - heading) > 0;
        if (isLeft === longerIsLeft(c)) return c.longer;
        if (c.shorter) return c.shorter;
      }
      return [];
    };
    const texts = [...part('side-labels').querySelectorAll<SVGTextElement>('text')];
    const from = up ? 0 : -Math.PI;
    const sectors = [from, ...cuts.sort((a, b) => a - b), from + Math.PI];
    texts.forEach((text, i) => {
      text.textContent = '';
      if (i + 1 >= sectors.length || sectors[i + 1] - sectors[i] < 0.02) return;
      const types = stays((sectors[i] + sectors[i + 1]) / 2);
      text.textContent = `${types.join(' or ')} faster`;
      const kept = types.length === found.afterSwitching.length && types.every((t) => found.afterSwitching.includes(t));
      text.style.fill = kept ? 'var(--color-copper-ink)' : '#687f8a';
      // Beside the line, somewhere between the two centers
      const next = i === 0 ? sectors[1] : sectors[i];
      const away = i === 0 ? -1 : 1;
      const across = Math.abs(gy - cy) / Math.max(0.2, Math.abs(Math.sin(next)));
      const options = [0.68, 0.5, 0.85, 1.25, 1.5, 0.3, 1.8].map((share): Point => {
        const [x, y] = toMap([along(next, Math.min(share * across, 4.5 * R))])[0];
        const gap = away * (15 + (labels.half(text) + 1) * Math.abs(Math.sin(next)));
        return [x - gap * Math.sin(next), y - gap * Math.cos(next)];
      });
      labels.place(text, options);
    });
  };

  // -------------------------------------------------------------------------------------------
  // Moving
  // -------------------------------------------------------------------------------------------

  const animate = animator(draw, calm);

  /** The view for this step: the paths in steps 1 and 2, and the 4R circle after that. */
  const fit = () => {
    const box = (points: Point[]) => {
      const xs = points.map((p) => p[0]);
      const ys = points.map((p) => p[1]);
      const [x0, x1, y0, y1] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)];
      const k = Math.min((size.w - 84) / Math.max(x1 - x0, 5 * R), (size.h - 84) / Math.max(y1 - y0, 4 * R));
      return { x: (x0 + x1) / 2, y: (y0 + y1) / 2, k };
    };
    const main: Point[] = [[goal.x, goal.y], ...trace(problem, fastest, 0), ...trace(problem, fastest, 1)];
    if (step > 2) return box([...main, [start.x - 4 * R, start.y - 4 * R], [start.x + 4 * R, start.y + 4 * R]]);
    // In a strong wind, some of the slower types go far out. Leave those parts outside.
    const close = box(main);
    const wide = box([...main, ...Object.values(solutions).flatMap((s) => trace(problem, s, 0))]);
    return wide.k > 0.7 * close.k ? wide : { ...close, k: 0.7 * close.k };
  };
  const refit = (lasts = 600) => {
    const [a, b] = [view, fit()];
    animate.start('view', lasts, (share) => {
      const e = ease(share);
      view = { x: a.x + (b.x - a.x) * e, y: a.y + (b.y - a.y) * e, k: a.k * (b.k / a.k) ** e };
    });
  };

  const play = one<HTMLButtonElement>('[data-play]');
  const setPlay = (again: boolean) => {
    for (const el of play.querySelectorAll<HTMLElement>('[data-icon]')) el.hidden = (el.dataset.icon === 'replay') !== again;
    one('[data-play-label]').textContent = again ? 'Replay' : 'Play';
  };
  const rest = () => {
    animate.stop('flight');
    clock = undefined;
    setPlay(false);
  };
  const run = () => {
    endHint();
    const total = fastest.time;
    clock = 0;
    setPlay(false);
    animate.start('flight', (total / FASTER) * 1000, (share) => (clock = share * total), () => setPlay(true));
  };

  const go = (to: number) => {
    endHint();
    step = to;
    for (const b of all<HTMLButtonElement>('button[data-step]')) b.setAttribute('aria-expanded', String(Number(b.dataset.step) === to));
    for (const el of all<HTMLElement>('[data-step-text]')) el.hidden = Number(el.dataset.stepText) !== to;
    rest();
    describe();
    const [from, target] = [air, to === 1 ? 0 : 1];
    animate.start('frame', 1100 * Math.abs(target - from), (share) => (air = from + (target - from) * ease(share)));
    if (size.w) refit(900);
  };

  const status = one<HTMLElement>('[data-status]');
  const settle = (lasts?: number) => {
    refit(lasts);
    status.textContent = say(step);
  };
  const solved = () => {
    solve();
    describe();
    draw();
  };
  const change = (update: () => void) => {
    endHint();
    rest();
    one<HTMLElement>('[data-hint]').style.opacity = '0';
    update();
    const away = Math.hypot(goal.x - start.x, goal.y - start.y) / FARTHEST;
    if (away > 1) goal = { ...goal, x: start.x + (goal.x - start.x) / away, y: start.y + (goal.y - start.y) / away };
    solved();
  };

  // A hand drags the goal away and back once, to show that it can be dragged.
  let before: Pose | undefined;
  const endHint = () => {
    animate.stop('hint');
    hand = undefined;
    one('[data-halo="goal-move"]').classList.remove('held');
    if (!before) return;
    goal = before;
    before = undefined;
    solved();
  };
  const hint = () => {
    const home = (before = { ...goal });
    const [dx, dy] = [-1.9 * R, -1.5 * R];
    animate.start(
      'hint',
      4200,
      (share) => {
        const t = share * 4200;
        const part = (from: number, to: number) => ease(Math.min(1, Math.max(0, (t - from) / (to - from))));
        const out = part(1100, 2100) - part(2500, 3500);
        const holds = t > 900 && t < 3650;
        if (holds) {
          goal = { ...home, x: home.x + dx * out, y: home.y + dy * out };
          solve();
          describe();
        }
        const near = 1 - part(150, 800);
        hand = { x: Math.min(px(goal.x) + 60 * near, size.w - 22), y: py(goal.y) + 60 * near + 4, holds, seen: part(100, 500) - part(3700, 4200) };
        one('[data-halo="goal-move"]').classList.toggle('held', holds);
      },
      endHint,
    );
  };

  for (const grab of all<SVGCircleElement>('[data-grab]')) {
    const [which, how] = grab.dataset.grab!.split('-');
    const pose = () => (which === 'start' ? start : goal);
    const halo = one(`[data-halo="${grab.dataset.grab}"]`);
    const near = (on: boolean) => () => halo.classList.toggle('held', on || grab.classList.contains('held'));
    for (const e of ['pointerenter', 'focus']) grab.addEventListener(e, near(true));
    for (const e of ['pointerleave', 'blur']) grab.addEventListener(e, near(false));

    // Browsers apply CSS's touch-action to the map as a whole, so keep the page from scrolling here.
    grab.addEventListener('touchstart', (e) => e.preventDefault(), { passive: false });
    grab.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      e.preventDefault();
      endHint();
      grab.focus({ preventScroll: true });
      grab.setPointerCapture(e.pointerId);
      grab.classList.add('held');
      animate.stop('view');
      const box = svg.getBoundingClientRect();
      const [x0, y0] = [px(pose().x), py(pose().y)];
      const offset = how === 'move' ? [x0 - (e.clientX - box.left), y0 - (e.clientY - box.top)] : [0, 0];
      const drag = (ev: PointerEvent) => {
        const inside = (v: number, most: number) => Math.min(most - 14, Math.max(14, v));
        const x = ev.clientX - box.left + offset[0];
        const y = ev.clientY - box.top + offset[1];
        change(() => {
          if (how === 'move') {
            pose().x = view.x + (inside(x, size.w) - size.w / 2) / view.k;
            pose().y = view.y - (inside(y, size.h) - size.h / 2) / view.k;
          } else {
            pose().heading = Math.atan2(py(pose().y) - y, x - px(pose().x));
          }
        });
      };
      const drop = () => {
        grab.classList.remove('held');
        near(false)();
        grab.removeEventListener('pointermove', drag);
        settle();
      };
      grab.addEventListener('pointermove', drag);
      grab.addEventListener('lostpointercapture', drop, { once: true });
    });

    grab.addEventListener('keydown', (e) => {
      const arrows: Record<string, Point> = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
      if (!arrows[e.key]) return;
      e.preventDefault();
      const [x, y] = arrows[e.key];
      change(() => {
        if (how === 'move') {
          pose().x += (x * R) / 4;
          pose().y += (y * R) / 4;
        } else {
          pose().heading -= (x - y) * 5 * DEGREE;
        }
      });
      settle();
    });
  }

  const slider = one<HTMLInputElement>('[data-wind]');
  slider.addEventListener('input', () => {
    change(() => (wind = Number(slider.value) / 100));
    settle(250);
  });

  const load = (e: Example) => {
    start = { x: 0, y: 0, heading: e.start * DEGREE };
    goal = { x: e.goal[0] * R, y: e.goal[1] * R, heading: e.goal[2] * DEGREE };
    wind = e.wind;
    slider.value = String(Math.round(wind * 100));
    solve();
    describe();
  };
  const examples = all<HTMLButtonElement>('[data-example]');
  for (const b of examples) {
    b.addEventListener('click', () => {
      endHint();
      rest();
      load(JSON.parse(b.dataset.example!));
      settle();
    });
  }
  for (const b of all<HTMLButtonElement>('button[data-step]')) b.addEventListener('click', () => go(Number(b.dataset.step)));
  play.addEventListener('click', run);

  load(JSON.parse(examples[0].dataset.example!));
  go(1);
  new ResizeObserver(() => {
    const { width, height } = svg.getBoundingClientRect();
    if (!width) return;
    size = { w: width, h: height };
    svg.setAttribute('viewBox', `0 0 ${width} ${height}`);
    view = fit();
    draw();
  }).observe(svg);

  // Show the hand once, when the figure first comes into view and nobody has touched it yet.
  if (calm) return;
  let touched = false;
  for (const e of ['pointerdown', 'keydown']) root.addEventListener(e, () => (touched = true), { once: true });
  const seen = new IntersectionObserver(
    (entries) => {
      if (!entries.some((e) => e.isIntersecting)) return;
      seen.disconnect();
      setTimeout(() => !touched && hint(), 700);
    },
    { threshold: 0.6 },
  );
  seen.observe(svg);
}
