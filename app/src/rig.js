import { Matrix4, Vector3 } from 'three';
import rig from '../assets/cad/rig.json' with { type: 'json' };
const matrix = (values) => new Matrix4().set(...values);
const roots = rig.mounts.map(matrix),
  links = rig.links.map(matrix);
export const bench = matrix(rig.bench);
export const home = () => rig.home.slice();
export const squares = (name) => [
  (Number(name[1]) - 4.5) * rig.square,
  (3.5 - (name.charCodeAt(0) - 97)) * rig.square,
];
export const degrees = (rad) => (rad * 180) / Math.PI;
export const fmt = (v, i) =>
  i === 0 ? (v * 1000).toFixed(3) + ' mm' : Math.round(degrees(v)) + '°';
export function matrices(arm, q) {
  const out = [roots[arm]];
  links.forEach((l, j) => {
    const m = out[j].clone().multiply(l);
    if (j === 0) m.multiply(new Matrix4().makeTranslation(0, -q[0], 0));
    if (j === 1 || j === 2) m.multiply(new Matrix4().makeRotationZ(q[j]));
    out.push(m);
  });
  return out;
}
export const tipAt = (ms) => new Vector3(...rig.tip).applyMatrix4(ms[5]);
const norm = (a) => Math.atan2(Math.sin(a), Math.cos(a));
// Display-only inverse kinematics. Z stays within the CAD slide range.
// No trajectory or joint target from this module is sent to hardware.
export function overSquare(arm, square, lift = 0.065) {
  const m = matrices(arm, home()),
    [x, y] = squares(square),
    p = new Vector3().setFromMatrixPosition(m[2]);
  const elbow = new Vector3().setFromMatrixPosition(m[3]),
    u = elbow.clone().sub(p),
    v = tipAt(m).sub(elbow);
  const a = Math.hypot(u.x, u.y),
    b = Math.hypot(v.x, v.y);
  const dx = x - p.x,
    dy = y - p.y;
  const bend = -Math.acos(
    Math.max(-1, Math.min(1, (dx * dx + dy * dy - a * a - b * b) / (2 * a * b))),
  );
  const angle = Math.atan2(dy, dx) - Math.atan2(b * Math.sin(bend), a + b * Math.cos(bend));
  const first = Math.atan2(u.y, u.x);
  return [lift, norm(rig.home[1] - (angle - first)), norm(bend - Math.atan2(v.y, v.x) + first)];
}
export function sequence(move) {
  const arm = move.color === 'w' ? 0 : 1;
  const ops = [];
  if (move.captured)
    ops.push({ from: move.flags.includes('e') ? move.to[0] + move.from[1] : move.to, to: null });
  ops.push({ from: move.from, to: move.to });
  if (move.flags.includes('k')) ops.push({ from: 'h' + move.from[1], to: 'f' + move.from[1] });
  if (move.flags.includes('q')) ops.push({ from: 'a' + move.from[1], to: 'd' + move.from[1] });
  const frames = [];
  for (const op of ops) {
    const a = op.from,
      b = op.to;
    frames.push(
      [overSquare(arm, a), 'Approach ' + a, 380, a],
      [overSquare(arm, a, 0.004), 'Pick up on ' + a, 230, a, 'pick', op],
      [overSquare(arm, a, 0.084), 'Lift piece', 220, a],
    );
    if (b)
      frames.push(
        [overSquare(arm, b, 0.084), 'Move to ' + b, 365, b],
        [overSquare(arm, b, 0.004), 'Place on ' + b, 230, b, 'drop', op],
      );
    else frames.push([home(), 'Remove capture', 460, null, 'drop', op]);
  }
  frames.push([home(), 'Return home', 450, null]);
  return { arm, frames, ms: frames.reduce((n, f) => n + f[2], 0) };
}
export function sample(plan, elapsed, start) {
  let prev = start,
    carried = null;
  const changes = [];
  for (const [q, label, ms, target, action, op] of plan.frames) {
    if (elapsed < ms) {
      let s = Math.min(1, Math.max(0, elapsed / ms));
      s = s * s * (3 - 2 * s);
      return { q: q.map((w, k) => prev[k] + (w - prev[k]) * s), label, target, changes, carried };
    }
    if (action === 'pick') carried = op.from;
    if (action === 'drop') {
      changes.push(op);
      carried = null;
    }
    elapsed -= ms;
    prev = q;
  }
  return { q: prev, changes, label: 'At home', target: null, carried: null, finished: true };
}
