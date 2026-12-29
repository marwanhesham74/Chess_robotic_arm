import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { SerialPortLink } from '../src/transport.js';
import { OPS } from '../src/bridge.js';

test('Android accepts all session commands, including Restart', () => {
  const java = readFileSync(new URL('../android/MainActivity.java', import.meta.url), 'utf8');
  assert.deepEqual(new Set(java.match(/op\.matches\("([^"]+)"/)[1].split('|')), new Set(OPS));
});

test('20 explicit connections and 20 native retries use one timer and never resend commands', async t => {
  const timers = new Map();
  let id = 0, connects = 0;
  t.mock.method(globalThis, 'setTimeout', (fn, delay) => {
    timers.set(++id, {fn, delay});
    return id;
  });
  t.mock.method(globalThis, 'clearTimeout', key => timers.delete(key));
  globalThis.window = { Tablet: {
    connect() { connects++; },
    disconnect() {},
    send() { assert.fail('Automatic reconnect transmitted a command'); }
  }};
  try {
    const link = new SerialPortLink(() => {});
    for (let i=0; i<20; i++) {
      await link.connect();
      await link.connect();
      await link.close();
      assert.equal(timers.size, 0);
    }
    assert.equal(connects, 20);
    await link.connect();
    for (let i=0; i<20; i++) {
      window.usbEvent('closed', 'USB lost');
      window.usbEvent('closed', 'duplicate');
      assert.equal(timers.size, 1);
      const [key, timer] = [...timers][0];
      assert.equal(timer.delay, Math.min(15000, 500 * 2**i));
      timers.delete(key);
      timer.fn();
    }
    assert.equal(connects, 41);
    window.usbEvent('closed', 'Listener stopped');
    await link.close();
    assert.equal(timers.size, 0);
    assert.equal(link.wanted, false);
  } finally { delete globalThis.window; }
});
