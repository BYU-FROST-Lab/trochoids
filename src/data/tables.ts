// The numbers of the paper's tables, as printed there.

/** Table I: mean computation time and scalar root solves per test, by start–goal distance. */
export const timing = {
  groups: [
    { label: '', span: 1 },
    { label: 'Time (µs) by <i>d</i>/<i>R</i>', span: 4 },
    { label: 'Solves', span: 1 },
  ],
  columns: ['Configuration', '&lt; 2', '2–4', '4–8', '≥ 8', '≥ 8'],
  rows: [
    { head: 'Exhaustive', cells: ['32.0', '31.4', '28.7', '25.0', '16.00'] },
    { head: 'Classification, 4<i>R</i>', cells: ['32.0', '31.4', '19.2', '15.0', '7.90'] },
    { head: '+ switching', cells: ['32.0', '31.4', '15.3', '9.6', '4.92'] },
    { head: '+ tighter test', cells: ['31.9', '28.3', '18.0', '14.8', '7.80'] },
    { head: 'Both refinements', cells: ['31.8', '27.3', '13.8', '9.4', '4.80'], ours: true },
  ],
};

/** Table II: flight time per leg of the waypoint mission. */
export const mission = {
  groups: [
    { label: '', span: 1 },
    { label: '', span: 1 },
    { label: 'Wind', span: 1 },
    { label: 'Time (s)', span: 3 },
    { label: '', span: 2 },
  ],
  columns: ['Leg', 'Len/<i>R</i>', '(m/s)', 'Trochoid', 'No BBB', 'Dubins', 'Saving', 'Type'],
  rows: [
    { head: '1', cells: ['10.7', '8.5', '97.1', '97.1', '214.4', '54.7%', 'Routed'] },
    { head: '2', cells: ['8.1', '2.4', '76.0', '76.0', '76.7', '0.9%', 'RSR'] },
    { head: '3', cells: ['4.0', '3.3', '43.9', '43.9', '51.0', '14.0%', 'RSR'] },
    { head: '4', cells: ['4.7', '7.1', '70.2', '70.2', '219.3', '68.0%', 'RSR'] },
    { head: '5', cells: ['2.4', '6.1', '65.8', '109.1', '158.4', '58.5%', 'LRL'] },
    { head: 'All', cells: ['–', '–', '353.0', '396.3', '719.8', '51.0%', '–'], total: true },
  ],
};

/** Table III: flight test, mean ± standard deviation over three trials. */
export const flight = {
  columns: ['', 'Dubins', 'Trochoid'],
  rows: [
    { head: 'Total turning (°)', cells: ['115.21 ± 0.08', '29.77 ± 0.02'] },
    { head: 'Cross-track RMS (cm)', cells: ['3.08 ± 0.41', '2.72 ± 0.65'] },
    { head: 'Direction RMS (°)', cells: ['14.16 ± 5.09', '9.82 ± 0.33'] },
  ],
};
