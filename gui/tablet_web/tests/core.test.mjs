import test from 'node:test';
import assert from 'node:assert/strict';
import { Chess } from 'chess.js';
import { Match, legal, choose } from '../src/chess.js';

import { squares, matrices, overSquare, tipAt, home, sequence, sample } from '../src/rig.js';
const config = { roles: ['You', 'You'], minutes: 3, level: 'Medium' };
function apply(m, s, i = 9) {
  const p = m.stage(s, m.actor, i, 0);
  assert.ok(p, s);
  p.finished = true;
  assert.equal(m.commit(), true);
  return p.m;
}
test('No change for a three-square opening pawn move, wrong side, bad UCI or wrong actor', () => {
  const m = new Match(config);
  const f = m.board.fen();
  for (const s of ['e2e5', 'e7e5', 'e2e2', 'e2e4q', 'e2 e4', 'e2e4\n', 'e2e4a'])
    assert.equal(m.stage(s, 'You', 1, 1), null);
  assert.equal(m.stage('e2e4', 'AI', 12, 1), null);
  assert.equal(m.board.fen(), f);
  assert.equal(m.pending, null);
});
test('Pinned rook cannot expose its own king', () => {
  const g = new Chess('k3r3/8/8/8/8/8/4R3/4K3 w - - 0 1');
  assert.ok(!legal(g, 'e2f2'));
  assert.ok(legal(g, 'e2e8'));
});
test('Checkmate ends the game and blocks new plans', () => {
  const m = new Match(config);
  for (const s of ['f2f3', 'e7e5', 'g2g4', 'd8h4']) apply(m, s);
  assert.match(m.over, /Black wins by checkmate/);
  assert.ok(!m.stage('e2e4', 'You', 7, 1));
});
test('Threefold draw', () => {
  const m = new Match(config);
  for (const s of ['g1f3', 'g8f6', 'f3g1', 'f6g8', 'g1f3', 'g8f6', 'f3g1', 'f6g8']) apply(m, s);
  assert.match(m.over, /Threefold/);
});
test('Separate movement stages for castling, en passant and underpromotion', () => {
  const m = new Match(config, 'r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1');
  const castle = sequence(apply(m, 'e1g1'));
  assert.deepEqual(sample(castle, castle.ms, home()).changes, [
    { from: 'e1', to: 'g1' },
    { from: 'h1', to: 'f1' },
  ]);
  const n = new Match(config);
  for (const s of ['e2e4', 'a7a6', 'e4e5', 'd7d5']) apply(n, s);
  const ep = sequence(apply(n, 'e5d6'));
  assert.equal(sample(ep, ep.ms, home()).changes[0].from, 'd5');
  const pr = new Match(config, '4k3/P7/8/8/8/8/8/4K3 w - - 0 1');
  assert.ok(!legal(pr.board, 'a7a8'));
  apply(pr, 'a7a8n');
  assert.equal(pr.board.get('a8').type, 'n');
});
test('Both clocks freeze in motion and on pause', () => {
  const m = new Match(config);
  m.tick(100);
  assert.equal(m.clocks[0], 179900);
  m.paused = true;
  m.tick(1000);
  assert.ok(!m.stage('e2e3', 'You', 2, 0));
  m.paused = false;
  m.stage('a2a3', 'You', 1, 10);
  m.tick(999);
  assert.equal(m.clocks[0], 179900);
  m.pending.finished = true;
  m.commit();
  m.tick(181000);
  assert.match(m.over, /White wins on time/);
});
test('All four controller pairings and three AI levels choose legal moves', () => {
  for (const roles of [
    ['You', 'AI'],
    ['AI', 'You'],
    ['AI', 'AI'],
    ['You', 'You'],
  ]) {
    const m = new Match({ ...config, roles });
    for (let j = 0; j < 6; j++) {
      assert.equal(m.actor, roles[j % 2]);
      apply(
        m,
        m.actor === 'AI'
          ? choose(m.board.fen(), ['Easy', 'Medium', 'Hard'][j % 3])
          : m.board.moves({ verbose: true })[0].lan,
        j + 100,
      );
    }
  }
});
test('CAD rig matches bench home and XY projection for 128 targets', () => {
  assert.deepEqual(home(),[.125579,Math.PI/2,0]);
  const homeTip = tipAt(matrices(0, home()));
  assert.ok(Math.abs(homeTip.z - 0.227598741) < 1e-7);
  for (const a of [0, 1])
    for (const f of 'abcdefgh')
      for (const r of '12345678') {
        const sq = f + r,
          [x, y] = squares(sq),
          q = overSquare(a, sq, 0.004),
          p = tipAt(matrices(a, q));
        assert.ok(Math.hypot(p.x - x, p.y - y) < 0.00001);
        assert.ok(
          q[0] >= 0 && q[0] <= 0.1 && Math.abs(q[1]) <= Math.PI && Math.abs(q[2]) <= Math.PI,
        );
        assert.ok(p.z > 0.1, 'Do not hide the preview height gap');
      }
});
test('Standard initial position perft and stalemate', () => {
  assert.equal(new Chess().perft(3), 8902);
  const m = new Match(config, 'k7/2Q5/2K5/8/8/8/8/8 b - - 0 1');
  assert.match(m.over, /stalemate/);
});
