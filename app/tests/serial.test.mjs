import test from 'node:test';
import assert from 'node:assert/strict';
import { Chess } from 'chess.js';
import { Session, NODES, OPS, jointPacket, validFen } from '../src/bridge.js';
import { Lines } from '../src/transport.js';

const sid = 'd7099882090111aa',
  fen = new Chess().fen(),
  post = new Chess();
post.move('e4');
const done = { type: 'done', id: 1, uci: 'e2e4', verified: true, fen: post.fen() };
const status = {
  type: 'status',
  caps: [...OPS],
  nodes: Object.fromEntries(NODES.map((k) => [k, 'ready'])),
};
function fixture(auto = true) {
  let t = 0;
  const tx = [],
    events = [];
  const s = new Session(
    (line) => {
      tx.push(JSON.parse(line));
      return true;
    },
    (...args) => events.push(args),
    () => t,
    () => sid,
  );
  s.open('test');
  const rx = (m) => s.receive(JSON.stringify({ v: 2, sid, ...m }));
  const ready = () => {
    rx({ type: 'ready', peer: 'laptop', mode: 'ros' });
    rx(status);
  };
  if (auto) ready();
  return {
    s,
    tx,
    events,
    rx,
    ready,
    at: (n) => {
      t = n;
      s.tick();
    },
  };
}
test('Line boundaries, CRLF, corruption, non-ASCII, limit and recovery', () => {
  const out = [],
    parser = new Lines();
  for (const part of [
    '{\u0022a\u0022:',
    '1}\r',
    '\n{}\nno\rx\n',
    'x'.repeat(1025) + '\n',
    'ok\n\x01test\n\n',
    'w'.repeat(1024) + '\r\n',
  ])
    parser.push(new TextEncoder().encode(part), (line) => out.push(line));
  assert.deepEqual(out, ['{"a":1}', '{}', 'ok', 'w'.repeat(1024)]);
});
test('Handshake demands the laptop, v2, the current session and a complete status', () => {
  const { s, rx, at, tx, ready } = fixture(false);
  s.receive('SC1 READY MEGA2560 DRY');
  s.receive('{}');
  s.receive('bad json');
  for (const p of [{ v: 1 }, { sid: 'bad' }, { mode: '???' }, { peer: 'mega' }])
    rx({ type: 'ready', mode: 'demo', peer: 'laptop', ...p });
  rx(status);
  assert.ok(!s.online);
  assert.ok(!s.request('move'));
  at(1000);
  assert.equal(tx[1].type, 'hello');
  rx({ type: 'ready', peer: 'laptop', mode: 'ros' });
  rx({ ...status, nodes: {} });
  assert.ok(!s.online);
  ready();
  assert.ok(s.online);
  at(2100);
  assert.equal(tx.at(-1).type, 'ping');
  rx({ ...status, caps: [] });
  assert.ok(!s.request('start'));
  assert.ok(s.request('stop', { arm: 0 }));
});
test('No automatic retry after handshake loss or a stalled link', () => {
  const f = fixture(false);
  f.at(8000);
  assert.ok(!f.s.link);
  const { s, rx, at, tx } = fixture();
  s.request('move', { fen, uci: 'e2e4', arm: 1 });
  rx({ type: 'ack', id: 1 });
  at(3510);
  assert.ok(!s.link);
  assert.equal(tx.filter((e) => e.type === 'cmd').length, 1);
});
test('ACK precedes DONE, late duplicates, stale sessions and wrong IDs ignored', () => {
  const { s, events, rx } = fixture();
  assert.ok(s.request('move', { fen, uci: 'e2e4', arm: 1 }));
  assert.ok(!s.request('start'));
  rx(done);
  rx({ type: 'ack', id: 2 });
  rx({ type: 'ack', id: 1, sid: 'bad' });
  assert.equal(s.pending.ack, false);
  rx({ type: 'ack', id: 1 });
  rx({ ...done, id: 9 });
  rx({ type: 'progress', id: 1, stage: 'Executing' });
  assert.equal(s.pending.stage, 'Executing');
  rx(done);
  rx(done);
  assert.equal(s.pending, null);
  assert.equal(events.filter(([k]) => k === 'done').length, 1);
});
test('AI legal UCI and exact post-move FEN must be verified, including the counters', () => {
  for (const p of [
    { verified: false },
    { fen },
    { uci: 'e2e5' },
    { uci: 'd2d4' },
    { uci: 'bad' },
    { fen: post.fen().replace('0 1', '1 1') },
    {},
  ]) {
    const { s, events, rx } = fixture();
    s.request('ai', { fen, arm: 1, level: 'easy' });
    rx({ type: 'ack', id: 1 });
    rx({ ...done, ...p });
    assert.equal(events.at(-1)[0], Object.keys(p).length ? 'fault' : 'done');
  }
});
test('The requested human move cannot be substituted, even by another legal move', () => {
  const { s, rx, events } = fixture();
  s.request('move', { fen, arm: 1, uci: 'd2d4' });
  rx({ type: 'ack', id: 1 });
  rx(done);
  assert.equal(events.at(-1)[0], 'fault');
});
test('Stops cancel the pending ID and superseded completions are ignored', () => {
  const { s, rx, events } = fixture();
  s.request('move', { fen, arm: 1, uci: 'e2e4' });
  rx({ type: 'ack', id: 1 });
  s.request('stop', { arm: 0 });
  rx(done);
  assert.equal(s.pending.req.op, 'stop');
  rx({ type: 'ack', id: 2 });
  rx({ type: 'done', id: 2 });
  assert.equal(events.at(-1)[1].req.op, 'stop');
});
test('ACK timeout, completion timeout, pre-ACK rejection, and malformed plan tokens', () => {
  const a = fixture();
  a.s.request('start', { fen });
  a.at(3001);
  assert.equal(a.events.at(-1)[0], 'fault');
  const b = fixture();
  b.s.request('start', { fen });
  b.rx({ type: 'ack', id: 1 });
  for (let t = 1000; t <= 180000; t += 1000) {
    b.rx(status);
    b.at(t);
  }
  assert.equal(b.events.at(-1)[0], 'fault');
  for (const x of [
    { type: 'error', id: 1, reason: 'blocked' },
    { type: 'done', id: 1, token: 'bad token' },
  ]) {
    const f = fixture();
    f.s.request('plan', { square: 'e4', arm: 1 });
    if (x.type === 'done') f.rx({ type: 'ack', id: 1 });
    f.rx(x);
    assert.equal(f.events.at(-1)[0], 'fault');
  }
});
test('Fresh six-joint SI packets and canonical board state have independent lifetimes', () => {
  const { s, rx, at } = fixture();
  assert.equal(jointPacket([0, 0, 0, 0, 0]), null);
  assert.equal(jointPacket([0.4, 0, 0, 0.1, 0, 0]), null);
  assert.ok(!validFen('not a board'));
  assert.ok(!validFen('8/8/8/8/8/8/8/8 w - - 0 1'));
  rx({ type: 'joints', q: [0.09, 0, 0, 0.07, 0, 1] });
  rx({ type: 'state', fen, synced: true, blocked: false, pending: null });
  assert.ok(s.live && s.synchronized);
  at(1800);
  assert.ok(!s.live && s.fresh);
  rx(status);
  at(3500);
  rx(status);
  at(5100);
  assert.ok(!s.synchronized && s.online);
});

test('Gripper requires matching acknowledged state', () => {
  const a=fixture();
  a.s.caps.push('gripper');
  a.s.request('gripper',{arm:1,action:'open'});
  a.rx({type:'ack',id:1});
  a.rx({type:'done',id:1,grip:'CLOSED'});
  assert.equal(a.events.at(-1)[0],'fault');
});
