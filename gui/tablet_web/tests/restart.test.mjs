import test from 'node:test';
import assert from 'node:assert/strict';

import { Chess } from 'chess.js';
import { Session, NODES } from '../src/bridge.js';

const SID = '0123456789abcdef';

function setup() {
  const events = [];
  const packets = [];

  const session = new Session(
    line => {
      packets.push(JSON.parse(line));
      return true;
    },
    (...args) => events.push(args),
    () => 1000,
    () => SID
  );

  function receive(type, fields = {}) {
    session.receive(JSON.stringify({
      v: 2,
      sid: SID,
      type,
      ...fields
    }));
  }

  session.open('Test USB');

  receive('ready', {
    peer: 'laptop',
    mode: 'ros'
  });

  receive('status', {
    nodes: Object.fromEntries(
      NODES.map(n => [n, 'ready'])
    ),
    caps: ['restart', 'stop'],
    exec: 'sim',
    modes: ['sim']
  });

  assert.equal(session.online, true);

  assert.equal(
    session.request('restart', {
      confirmed: true
    }),
    true
  );

  const id = session.pending.req.id;

  return {
    session,
    events,
    packets,
    receive,
    id
  };
}

test('Restart requires ACK and verified initial FEN', () => {
  const t = setup();

  t.receive('done', {
    id: t.id,
    verified: true,
    fen: new Chess().fen()
  });

  assert.ok(t.session.pending);

  t.receive('ack', { id: t.id });

  t.receive('done', {
    id: t.id,
    verified: true,
    fen: new Chess().fen()
  });

  assert.equal(t.session.pending, null);
  assert.equal(t.events.at(-1)[0], 'done');
});

test('Restart rejects unverified HOME completion', () => {
  const t = setup();

  t.receive('ack', { id: t.id });

  t.receive('done', {
    id: t.id,
    verified: false,
    fen: new Chess().fen()
  });

  assert.equal(t.events.at(-1)[0], 'fault');
});

test('Restart rejects incorrect board reset', () => {
  const t = setup();

  const board = new Chess();
  board.move('e4');

  t.receive('ack', { id: t.id });

  t.receive('done', {
    id: t.id,
    verified: true,
    fen: board.fen()
  });

  assert.equal(t.events.at(-1)[0], 'fault');
});

test('STOP supersedes pending Restart', () => {
  const t = setup();

  t.receive('ack', { id: t.id });

  assert.equal(
    t.session.request('stop', { arm: 0 }),
    true
  );

  const stopId = t.session.pending.req.id;

  t.receive('done', {
    id: t.id,
    verified: true,
    fen: new Chess().fen()
  });

  assert.equal(
    t.session.pending.req.id,
    stopId
  );
});

test('STOP cannot supersede verified simulation shutdown; original DONE remains valid', () => {
  const t = setup();
  t.receive('ack', { id:t.id });
  t.receive('progress', { id:t.id, stage:'HOME verified - closing previous ROS session', phase:'closing' });
  assert.equal(t.session.request('stop',{arm:0}),false);
  assert.equal(t.session.pending.req.id,t.id);
  t.receive('done',{id:t.id,verified:true,fen:new Chess().fen()});
  assert.equal(t.events.at(-1)[0],'done');
});

test('late STOP rejection preserves the request whose HOME was verified', () => {
  const t = setup();
  t.receive('ack', {id:t.id});
  assert.equal(t.session.request('stop',{arm:0}),true);
  const stop=t.session.pending.req.id;
  t.receive('error',{id:stop,reason:'Previous ROS session is closing'});
  assert.equal(t.session.pending.req.id,t.id);
  t.receive('done',{id:t.id,verified:true,fen:new Chess().fen()});
  assert.equal(t.events.at(-1)[0],'done');
});

test('idle lifecycle clears old board and joint packets', () => {
  const t=setup();
  t.receive('joints',{q:[0.125579,1.57,0,0.125579,1.57,0]});
  t.receive('state',{fen:new Chess().fen(),synced:true,blocked:false,pending:null});
  const status={nodes:Object.fromEntries(NODES.map(n=>[n,'unknown'])),caps:['set_mode','start_rviz'],exec:'sim',modes:['sim','hardware'],lifecycle:'idle'};
  t.receive('status',status);
  t.receive('joints',{q:[0.125579,1.57,0,0.125579,1.57,0]});
  assert.equal(t.session.live,false);
  assert.equal(t.session.fresh,false);
});

test('verified shutdown DONE arriving before a late STOP rejection is not lost', () => {
  const t=setup();
  t.receive('ack',{id:t.id});
  assert.equal(t.session.request('stop',{arm:0}),true);
  const stop=t.session.pending.req.id;
  t.receive('done',{id:t.id,verified:true,fen:new Chess().fen()});
  assert.equal(t.session.pending.req.id,stop);
  t.receive('error',{id:stop,reason:'No active coordinator: STOP not verified'});
  assert.equal(t.session.pending,null);
  assert.equal(t.events.at(-1)[0],'done');
});
