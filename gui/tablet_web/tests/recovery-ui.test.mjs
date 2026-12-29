import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import { webcrypto } from 'node:crypto';
import { build } from 'esbuild';
import { Chess } from 'chess.js';
import { OPS, NODES } from '../src/bridge.js';

// Exercise the actual delegated click handler and protocol engine. Layout and
// graphics need a real WebView; the fixture supplies only persistent UI nodes.
test('idle STOP and two-arm recovery through native transport and setup controls', async () => {
  const bundle = await build({ entryPoints: [new URL('../src/app.js', import.meta.url).pathname],
    bundle: true, write: false, loader: { '.STL': 'binary' } });
  const nodes = {};
  const listeners = {};
  for (const id of ['root','head','screen','modal','splash','toast']) {
    nodes[id] = { innerHTML: '', addEventListener(type, fn) { listeners[type] = fn; } };
  }
  const sent = [];
  const ctx = {
    document: { getElementById: id => nodes[id], addEventListener(){}, body:{dataset:{}}, documentElement:{style:{}} },
    innerWidth:1280, innerHeight:800, performance:{now:()=>1000}, crypto:webcrypto,
    Tablet:{connect(){}, send(line){sent.push(JSON.parse(line));return true;}},
    ART:{}, setTimeout(){}, clearTimeout(){}, setInterval(){}, addEventListener(){},
    atob, TextDecoder, TextEncoder, URL, console
  };
  ctx.window = ctx;
  vm.runInNewContext(bundle.outputFiles[0].text, ctx);
  function click(action) {
    const modal = nodes.modal.innerHTML;
    const markup = modal || nodes.head.innerHTML + nodes.screen.innerHTML;
    const button = markup.match(new RegExp('<button[^>]*data-a="' + action + '"[^>]*>'));
    assert.ok(button, 'missing ' + action);
    assert.doesNotMatch(button[0], / disabled/, action + ' disabled');
    const target = {dataset:{a:action}, classList:{contains:()=>false}, isConnected:true,
      closest: query => query === '.dialog' ? !!modal : target};
    listeners.click({target});
  }
  click('connect');
  ctx.usbEvent('open','ADB');
  const sid = sent[0].sid;
  const rx = (type, fields) => ctx.usbEvent('line',JSON.stringify({v:2,sid,type,...fields}));
  rx('ready',{peer:'laptop',mode:'ros'});
  rx('status',{exec:'sim',modes:['sim','hardware'],caps:OPS,nodes:Object.fromEntries(NODES.map(n=>[n,'ready']))});
  rx('joints',{q:[0.125579,1.57,0,0.125579,1.57,0]});
  const fen = new Chess().fen();
  rx('state',{fen,synced:true,pending:null,blocked:false,roles:null,paused:false,stopped:false});
  click('settings');
  click('stop');
  assert.equal(sent.at(-1).op,'stop');
  let id = sent.at(-1).id;
  rx('ack',{id}); rx('done',{id});
  click('restart'); click('restartConfirmed');
  assert.equal(sent.at(-1).op,'restart');
  assert.equal(sent.at(-1).confirmed,true);
  id = sent.at(-1).id;
  rx('ack',{id}); rx('done',{id,verified:true,fen});

  // Restart closes the previous ROS session.
  // The tablet stays connected but requires mode selection.

  const bootstrap = {
    exec:'sim',
    modes:['sim','hardware'],
    caps:['set_mode','start_rviz','start_bridge'],
    nodes:Object.fromEntries(
      NODES.map(n=>[n,'unknown'])
    )
  };

  rx('status',bootstrap);

  const startButton = () =>
    nodes.screen.innerHTML.match(
      /<button[^>]*data-a="start"[^>]*>/
    )?.[0] || '';

  // Verified restart must show the End Game screen.
  assert.match(
    nodes.screen.innerHTML,
    /Restart completed/
  );

  assert.match(
    nodes.screen.innerHTML,
    /HOME verified/
  );

  // Starting another game is not allowed yet.
  assert.equal(startButton(), '');

  const countBeforeEnd = sent.length;

  // Backend session is already closed by Restart.
  // End Game only clears the tablet session.
  click('endRecoveredGame');

  assert.equal(sent.length, countBeforeEnd);

  assert.doesNotMatch(
    nodes.screen.innerHTML,
    /data-a="endRecoveredGame"/
  );

  // New match setup must now be available.
  assert.ok(startButton());
  assert.match(startButton(), / disabled/);

  const previousCount = sent.length;

  click('xmode-sim');

  assert.equal(sent.length, previousCount + 1);
  assert.equal(sent.at(-1).op,'set_mode');
  assert.equal(sent.at(-1).value,'sim');

  // START must remain disabled before mode ACK/DONE.
  assert.match(startButton(), / disabled/);

  id = sent.at(-1).id;

  rx('ack',{id});
  assert.match(startButton(), / disabled/);

  rx('done',{id});
  rx('status',bootstrap);

  click('start');

  assert.equal(sent.at(-1).op,'start_rviz');
  assert.equal(sent.at(-1).sid,sid);
});
