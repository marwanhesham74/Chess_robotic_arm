import { Chess } from 'chess.js';

export const NODES = ['ros', 'moveit', 'mega', 'uno1', 'uno2', 'camera', 'engine'];
export const OPS = [
  'restart',
  'start',
  'move',
  'ai',
  'pause',
  'resume',
  'end',
  'stop',
  'set_home',
  'return_home',
  'jog',
  'gripper',
  'plan',
  'execute',
  'sync',
  'set_mode',
  'start_bridge','start_rviz',
  'plan_joints',
  'run_joints',
];
const LEVELS = ['ready', 'offline', 'fault', 'busy', 'idle', 'unknown'];
export const LIMIT = {
  hello: 8000,
  heartbeat: 3500,
  ack: 3000,
  result: 180000,
  joints: 1800,
  state: 5100,
  plan: 30000,
};
export const clean = (s) =>
  typeof s === 'string' ? s.slice(0, 100).replace(/[^\x20-\x7e]/g, ' ') : '';
const token = (x) => typeof x === 'string' && /^[a-zA-Z0-9_-]{1,64}$/.test(x);
export const uci = (x) => typeof x === 'string' && /^[a-h][1-8][a-h][1-8][qrbn]?$/.test(x);
export function validFen(f) {
  if (
    typeof f !== 'string' ||
    f.length > 120 ||
    f.split(' ').length !== 6 ||
    !/^[a-zA-Z0-9/ -]+$/.test(f)
  )
    return false;
  try {
    return new Chess(f).fen() === f;
  } catch (_) {
    return false;
  }
}
export function jointPacket(q) {
  if (
    !Array.isArray(q) ||
    q.length !== 6 ||
    !q.every(
      (x, i) =>
        Number.isFinite(x) && (i % 3 === 0 ? x >= -0.001 && x <= 0.126001 : Math.abs(x) <= 3.15),
    )
  )
    return null;
  return [q.slice(0, 3), q.slice(3)];
}
function sid() {
  const values = new Uint8Array(8);
  window.crypto.getRandomValues(values);
  return Array.from(values, (x) => x.toString(16).padStart(2, '0')).join('');
}
export class Session {
  constructor(write, change, clock = () => performance.now(), makeId = sid) {
    this.write = write;
    this.change = change;
    this.clock = clock;
    this.makeId = makeId;
    this.log = [];
    this.workcellLogs = [];
    this.label = 'Disconnected';
    this.link = false;
    this.id = 0;
    this.pending = null;
    this.clear();
  }
  clear() {
    this.workcellLogs = [];
    this.mode = '';
    this.sid = '';
    this.statusAt = null;
    this.qAt = null;
    this.stateAt = null;
    this.nodes = {};
    this.health = null;
    this.caps = [];
    this.exec = '';
    this.lifecycle = '';
    this.modes = [];
    this.q = null;
    this.board = null;
  }
  record(dir, frame) {
    if (
      frame.type === 'ping' ||
      frame.type === 'joints' ||
      frame.type === 'status' ||
      frame.type === 'state'
    )
      return;
    this.log.unshift(dir + ' ' + JSON.stringify(frame));
    this.log.length = Math.min(40, this.log.length);
  }
  send(body) {
    const frame = { v: 2, sid: this.sid, ...body };
    if (!this.link || !this.write(JSON.stringify(frame))) return false;
    this.record('TX', frame);
    return true;
  }
  open(label) {
    this.clear();
    this.link = true;
    this.label = label;
    this.sid = this.makeId();
    this.opened = this.clock();
    this.sent = this.opened;
    if (!this.send({ type: 'hello', client: 'INNO_CHESS' }))
      return this.failure('Handshake write failed');
    this.change('link');
  }
  close(reason) {
    const p = this.pending;
    this.pending = null;
    this.clear();
    this.link = false;
    this.label = clean(reason) || 'Disconnected';
    this.change('lost', p, this.label);
  }
  failure(reason) {
    this.close(reason);
    this.change('drop', null, reason);
  }
  get online() {
    return !!this.mode && this.statusAt !== null && this.clock() - this.statusAt < LIMIT.heartbeat;
  }
  get live() {
    return this.online && this.qAt !== null && this.clock() - this.qAt < LIMIT.joints;
  }
  get fresh() {
    return this.online && this.stateAt !== null && this.clock() - this.stateAt < LIMIT.state;
  }
  get synchronized() {
    return this.fresh && this.board.synced && !this.board.blocked && !this.board.pending;
  }
  get status() {
    return this.online
      ? (this.mode==='demo'?'Serial demo':({sim:'Simulation',game:'Game only',hardware:'Hardware'}[this.exec]||'USB online'))
      : this.link
        ? this.mode
          ? 'Waiting for status'
          : 'Waiting for laptop'
        : this.label;
  }
  can(op) {
    return this.online && this.caps.includes(op) && !this.pending;
  }
  get stopAllowed() {
    return this.link && this.mode && this.pending?.req.op !== 'stop' &&
      !(this.exec === 'sim' && (this.lifecycle === 'closing' || this.pending?.phase === 'closing'));
  }
  request(op, fields = {}) {
    if (!OPS.includes(op)) return false;
    if (op === 'stop') {
      if (!this.stopAllowed) return false;
    } else if (!this.can(op)) return false;
    const req = { type: 'cmd', id: ++this.id, op, ...fields };
    const previous = op === 'stop' ? this.pending : null;
    this.pending = { req, at: this.clock(), started: this.clock(), ack: false, stage: 'Waiting for ACK', previous };
    if (!this.send(req)) {
      this.failure('USB write failed');
      return false;
    }
    this.change('sent', this.pending);
    return true;
  }
  tick() {
    if (!this.link) return;
    const now = this.clock();
    if (!this.mode && now - this.opened >= LIMIT.hello)
      return this.failure('No INNO v2 laptop response');
    if (this.mode && now - (this.statusAt ?? this.readyAt) >= LIMIT.heartbeat)
      return this.failure('Laptop heartbeat lost');
    if (now - this.sent >= 1000) {
      this.sent = now;
      if (!this.send(this.mode ? { type: 'ping' } : { type: 'hello', client: 'INNO_CHESS' }))
        return this.failure('USB write failed');
    }
    const p = this.pending;
    if (p && (now - p.at >= (p.ack ? LIMIT.result : LIMIT.ack) || now - p.started >= 900000)) {
      this.pending = null;
      this.change('fault', p, p.ack ? 'Completion timed out' : 'ACK timed out');
    }
  }
  receive(line) {
    if (
      !this.link ||
      typeof line !== 'string' ||
      line.length > 1024 ||
      !/^[-\x20-\x7e]+$/.test(line)
    )
      return;
    let m;
    try {
      m = JSON.parse(line);
    } catch (_) {
      return;
    }
    if (!m || m.v !== 2 || m.sid !== this.sid || typeof m.type !== 'string') return;
    const now = this.clock();
    if (m.type === 'ready') {
      if (this.mode || m.peer !== 'laptop' || !['hardware', 'demo', 'ros'].includes(m.mode)) return;
      this.mode = m.mode;
      this.readyAt = now;
      this.record('RX', m);
      this.change('link');
      return;
    }
    if (!this.mode) return;
    if (now - (this.statusAt ?? this.readyAt) >= LIMIT.heartbeat)
      return this.failure('Laptop heartbeat lost');
    if (m.type === 'status') {
      if (
        !m.nodes ||
        !NODES.every((n) => LEVELS.includes(m.nodes[n])) ||
        !Array.isArray(m.caps) ||
        !m.caps.every((c) => OPS.includes(c))
      )
        return;
      const exec = ['game', 'sim', 'hardware'].includes(m.exec) ? m.exec : '';
      const modes = Array.isArray(m.modes) ? m.modes.filter((x) => ['game', 'sim', 'hardware'].includes(x)) : [];
      const lifecycle = ['idle','starting','active','closing','unknown'].includes(m.lifecycle) ? m.lifecycle : '';
      const h = m.health;
      const health = (
        h &&
        LEVELS.includes(h.rviz) &&
        LEVELS.includes(h.controllers) &&
        Array.isArray(h.arms) &&
        h.arms.length === 2 &&
        h.arms.every(a =>
          a &&
          ['feedback','model_home','active'].every(
            k => typeof a[k] === 'boolean'
          ) &&
          ['home','enabled','busy','cancelled'].every(
            k => a[k] === null || typeof a[k] === 'boolean'
          )
        )
      ) ? h : null;

      const changed =
        !this.online ||
        exec !== this.exec || lifecycle !== this.lifecycle ||
        String(modes) !== String(this.modes) ||
        JSON.stringify(m.nodes) !== JSON.stringify(this.nodes) ||
        String(m.caps) !== String(this.caps) ||
        JSON.stringify(health) !== JSON.stringify(this.health);
      this.nodes = m.nodes;
      this.health = health;
      this.caps = m.caps;
      this.exec = exec;
      this.lifecycle = lifecycle;
      if (lifecycle === 'idle' || lifecycle === 'closing') {
        this.q = this.board = null;
        this.qAt = this.stateAt = null;
      }
      this.modes = modes;
      this.statusAt = now;
      if (changed) this.change('status');
      return;
    }
    if (!this.online) return;

    if (m.type === 'log') {
      if (
        typeof m.message !== 'string' ||
        !m.message.trim() ||
        m.message.length > 120
      ) return;

      this.workcellLogs.unshift(m.message);
      this.workcellLogs.length = Math.min(
        200, this.workcellLogs.length
      );

      this.change('workcellLog');
      return;
    }

    if (m.type === 'joints') {
      if (['idle','closing'].includes(this.lifecycle)) return;
      const q = jointPacket(m.q);
      if (!q) return;
      this.q = q;
      this.qAt = now;
      this.change('joints');
      return;
    }
    if (m.type === 'state') {
      if (['idle','closing'].includes(this.lifecycle)) return;
      if (
        !validFen(m.fen) ||
        typeof m.synced !== 'boolean' ||
        typeof m.blocked !== 'boolean' ||
        !(m.pending === null || uci(m.pending))
      )
        return;
      this.board = { fen: m.fen, synced: m.synced, blocked: m.blocked, pending: m.pending };
      if (typeof m.stopped === 'boolean' && typeof m.paused === 'boolean') {
        this.board.stopped = m.stopped;
        this.board.paused = m.paused;
        this.board.roles = Array.isArray(m.roles) && m.roles.length === 2 &&
          m.roles.every(role => ['human','ai'].includes(role)) ? m.roles : null;
        this.board.grippers = Array.isArray(m.grippers) && m.grippers.length === 2 &&
          m.grippers.every(g => ['OPEN','CLOSED','UNKNOWN'].includes(g)) ? m.grippers : null;
      }
      this.stateAt = now;
      this.change('state');
      return;
    }
    const p = this.pending;
    // In the narrow race where STOP is sent just before HOME/closure completes,
    // retain the previous verified result until STOP is accepted or rejected.
    // Never apply it while STOP might still cancel motion.
    if (p?.req.op === 'stop' && p.previous &&
        ['end','restart'].includes(p.previous.req.op) && m.id === p.previous.req.id) {
      if (m.type === 'progress' && m.phase === 'closing') {
        p.previous.phase = 'closing'; p.previous.at = now;
      } else if (m.type === 'done' && p.previous.ack) p.previousDone = line;
      return;
    }
    if (!p || m.id !== p.req.id || now - p.at >= (p.ack ? LIMIT.result : LIMIT.ack)) return;
    if (m.type === 'ack' && !p.ack) {
      p.ack = true;
      p.previous = null;
      p.at = now;
      p.stage = 'Accepted by laptop';
      this.record('RX', m);
      this.change('progress', p);
      return;
    }
    if (m.type === 'error') {
      this.record('RX', m);
      if (p.req.op === 'stop' && p.previous &&
          ['end','restart'].includes(p.previous.req.op) &&
          (m.reason === 'Previous ROS session is closing' ||
           (m.reason === 'No active coordinator: STOP not verified' && p.previousDone))) {
        this.pending = p.previous;
        this.pending.phase = 'closing';
        this.pending.at = now;
        if (p.previousDone) this.receive(p.previousDone);
        else this.change('progress', this.pending);
        return;
      }
      this.pending = null;
      this.change('fault', p, clean(m.reason) || 'Laptop rejected command');
      return;
    }
    if (!p.ack) return;
    if (m.type === 'progress') {
      if (clean(m.stage)) {
        p.stage = clean(m.stage);
        p.at = now;
        if (m.phase === 'closing') p.phase = 'closing';
        this.record('RX', m);
        this.change('progress', p);
      }
      return;
    }
    if (m.type !== 'done') return;
    this.record('RX', m);
    this.pending = null;
    const op = p.req.op;
    if (['move', 'ai'].includes(op)) {
      const board = new Chess(p.req.fen);
      let correct = uci(m.uci) && m.verified === true && (op === 'ai' || p.req.uci === m.uci);
      try {
        if (correct)
          board.move({ from: m.uci.slice(0, 2), to: m.uci.slice(2, 4), promotion: m.uci[4] });
        correct = correct && board.fen() === m.fen;
      } catch (_) {
        correct = false;
      }
      if (!correct) return this.change('fault', p, 'Move or verified FEN mismatch');
    } else if (
      ['execute', 'run_joints', 'return_home'].includes(op)
      && this.exec !== 'game'
      && m.verified !== true
    ) {
      return this.change('fault', p, 'Motion completion not verified');
    } else if (op === 'gripper' && m.grip !== (p.req.action === 'open' ? 'OPEN' : 'CLOSED')) {
      return this.change('fault', p, 'Gripper ACK mismatch');
    } else if (op === 'restart' || (op === 'end' && this.mode !== 'demo')) {
      if (
        m.verified !== true ||
        m.fen !== new Chess().fen()
      ) {
        return this.change(
          'fault', p, 'HOME or board reset not verified'
        );
      }
    } else if (['start', 'resume', 'sync'].includes(op)) {
      if (!validFen(m.fen) || m.fen !== p.req.fen || m.verified !== true)
        return this.change('fault', p, 'Board differs from the requested position');
    } else if (['plan', 'plan_joints'].includes(op) && !token(m.token))
      return this.change('fault', p, 'Missing or invalid plan token');
    this.change('done', p, m);
  }
}
