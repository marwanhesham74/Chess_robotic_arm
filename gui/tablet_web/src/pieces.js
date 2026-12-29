// Original vector chess pieces shared with the design study.
const forms = {
  p: [
    'M11.7 40 C11.9 34 16 31 18.1 26 Q14.3 25 14.3 22.8 Q14.3 20 19 19 C14.3 13 18 6.9 24 6.9 C30 6.9 33.7 13 29 19 Q33.7 20 33.7 22.8 Q33.7 25 29.9 26 C32 31 36.1 34 36.3 40Z',
    'M18 25 H30',
  ],
  r: [
    'M11 35 Q16 30 15.1 19 L10 14.5 V6 H16 V11 H21 V6 H27 V11 H32 V6 H38 V14.5 L32.9 19 Q32 30 37 35Z',
    'M14 18 H34 M15 31 H33',
  ],
  n: [
    'M11 35 C11.6 30.5 19 27.8 19.7 21.1 L15.9 22.4 Q10 29.6 6 23.5 L9.8 15.5 L15.1 10.7 L14.4 5 L21.3 7.7 L26.7 5 L27.5 9 C37 11 39.6 23 38 35Z',
    'M23.8 11.5 Q33.4 14 33.6 29.9 M15.9 15.1h1 M10.1 21.5l1.7-.8',
  ],
  b: [
    'M20 27 Q12 23 15 16 L24 6 L33 16 Q36 23 28 27 Q28 31 36.5 35 H11.5 Q20 31 20 27Z',
    'M16.6 25.1 H31.4 M18 28.7 H30 M29 13 L23 19',
    [[24, 6]],
  ],
  q: [
    'M12 35 L7 13 L17 22 L15.3 10.3 L22.1 20 L24 6.7 L26 20 L32.7 10.3 L31 22 L41 13 L36 35Z',
    'M12.6 27 Q24 23.5 35.4 27 M13 31 Q24 28 35 31',
    [
      [6.7, 12.4],
      [15.1, 9.2],
      [24, 6.6],
      [32.9, 9.2],
      [41.3, 12.4],
    ],
  ],
  k: [
    'M24 3.7 V13 M19.7 7.5 H28.3 M12 35 L10.9 27 C1 15 14 10 19.2 16 Q24 7 28.8 16 C34 10 47 15 37.1 27 L36 35Z',
    'M12.1 27 Q24 23.3 35.9 27 M13.2 31 Q24 28 34.8 31 M19.3 16 Q24 20 24 24 Q24 20 28.7 16',
  ],
};
export function piece({ type, color }) {
  const [body, lines, dots = []] = forms[type],
    w = color === 'w',
    ink = '#121c25',
    fill = w ? '#fffdf2' : ink,
    stroke = w ? ink : '#f5f2e9';
  return (
    '<svg class="man ' +
    type +
    '" aria-hidden="true" viewBox="0 0 48 48" stroke="' +
    ink +
    '" stroke-width="1.85" stroke-linecap="round" stroke-linejoin="round" fill="' +
    fill +
    '"><path d="' +
    body +
    '"/>' +
    dots.map(([x, y]) => '<circle cx="' + x + '" cy="' + y + '" r="2.4"/>').join('') +
    '<path d="M8 41Q8 36 12 35H36Q40 36 40 41Z"/><path fill="none" stroke-width="1.65" stroke="' +
    stroke +
    '" d="' +
    lines +
    ' M12 35.5H36"/></svg>'
  );
}
