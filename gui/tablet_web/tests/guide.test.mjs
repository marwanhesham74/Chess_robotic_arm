import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { Session, OPS } from '../src/bridge.js';
test('README transcript agrees with the session, capabilities, UCI and post-move FEN', () => {
  const doc = readFileSync(new URL('../README.md', import.meta.url), 'utf8');
  const blocks = [...doc.matchAll(/```jsonl?\n([\s\S]*?)\n```/g)];
  const packets = blocks.flatMap(([, block]) => block.split('\n').map(l => JSON.parse(l)));
  const tx = [], results = [];
  let now = 0;
  const session = new Session(s => tx.push(JSON.parse(s)), (kind, req, m) => {
    if (kind === 'done') results.push(m);
    assert.notEqual(kind, 'fault');
  }, () => now, () => packets[0].sid);
  session.open('guide');
  for (const packet of packets) {
    const {type, op, v, id, sid, ...fields} = packet;
    if (type === 'error' || !type) continue; // Alternative failure path and ROS-only examples.
    assert.equal(v, 2);
    assert.equal(sid, session.sid);
    if (type === 'ping') {now = 1000; session.tick();}
    if (type === 'cmd') {
      assert.ok(session.synchronized);
      assert.equal(session.board.fen, fields.fen);
      assert.ok(session.request(op, fields));
    }
    if (['cmd','ping','hello'].includes(type)) assert.deepEqual(tx.shift(), packet);
    else session.receive(JSON.stringify(packet));
  }
  assert.deepEqual(new Set(session.caps), new Set(OPS.filter(x=>!x.startsWith("start_"))));
  assert.equal(results.length, 2);
  assert.equal(results[1].uci, 'e2e4');
  assert.equal(results[1].fen, session.board.fen);
  assert.ok(session.live && session.synchronized);
});
