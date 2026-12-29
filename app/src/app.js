import { Chess } from 'chess.js';
import icons from '../assets/icons.json';
import { Match, side, legal, choose } from './chess.js';
import { SCENARIOS, PIECE_CHOICES } from './scenarios.js';
import { piece } from './pieces.js';
import { Session, NODES, LIMIT } from './bridge.js';
import { SerialPortLink } from './transport.js';
import { Twin } from './twin.js';
import { home, fmt } from './rig.js';

const $ = (id) => document.getElementById(id);
const esc = (t) =>
  String(t).replace(
    /[&<>"']/g,
    (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c],
  );
function ic(name) {
  if (!name) return '';
  return (
    '<svg class="ic" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">' +
    icons[name]
      .map(
        ([type, attrs]) =>
          '<' +
          type +
          ' ' +
          Object.keys(attrs)
            .map((k) => k + '="' + esc(attrs[k]) + '"')
            .join(' ') +
          '/>',
      )
      .join('') +
    '</svg>'
  );
}
const btn = (a, s, i = '', cls = 'btn', disabled = false) =>
  `<button data-a="${a}" class="${cls}" ${disabled ? 'disabled' : ''}>${ic(i)}<span>${s}</span></button>`;
const round = (a, i, name) =>
  `<button class="round" data-a="${a}" aria-label="${name}" title="${name}">${ic(i)}</button>`;
const badge = (a) => `<b class="badge ${a ? 'b' : 'w'}">${ic('ChessKing')}</b>`;
const nameOf = (a) => (a ? 'Black' : 'White');
const last = (arr) => arr[arr.length - 1];
const names = { n: 'knight', r: 'rook', b: 'bishop', k: 'king', p: 'pawn', q: 'queen' };
const themes = ['Onyx', 'Ivory', 'Ion'];
const simpleBoard = new Chess();
const pref = (k, v) => {
  try {
    return localStorage.getItem('inno.' + k) || v;
  } catch (_) {
    return v;
  }
};
const remember = (k, v) => {
  try {
    localStorage.setItem('inno.' + k, v);
  } catch (_) {}
};
let theme = pref('theme', 'Onyx');
if (!themes.includes(theme)) theme = 'Onyx';
const settings = { roles: ['You', 'AI'], level: 'Medium', minutes: 0, serial: true, levels:['Medium','Medium'], scenario: 0 };
const scenarioFen = () => SCENARIOS[settings.scenario].fen;
const defaultTest = () => ({
  gripper: false,
  piece: 'hover',
  z: false,
  ik: 'cal',
  strict: true,
  home: false,
  j2: 90,
  j3: 0
});

const armTests = [defaultTest(), defaultTest()];
let test = armTests[0];
let jplan = null;
const testFields = () => ({
  piece: test.piece,
  z: test.piece !== 'hover' && test.z,
  gripper: test.piece !== 'hover' && test.z && !!test.gripper,
  ik: test.ik,
  strict: test.strict,
  home: test.home,
});
let match = null,
  screen = 'setup',
  dialog = '',
  selected = '',
  preview = null,
  bad = '',
  promotions = [],
  targets = [],
  notice = '';
let twin = null,
  joints = [home(), home()],
  grips = [false, false],
  arm = 0,
  pose = null,
  anim = null,
  moveId = Date.now() % 1000000000;
let jogMotion = null,
  aiAt = 0,
  lastTick = performance.now(),
  lastFrame = -100,
  toastTimer;
let lastTouch = -1000,
  boardOnly = false;
let plan = null,
  square = '',
  fault = '',
  latest = '',
  feedKey = '',
  nextUpdate = 0,
  needsSync = false;

let restartCompleted = false;
const tx = new SerialPortLink((kind, s) => {
  if (kind === 'line') link.receive(s);
  if (kind === 'open') link.open(s);
  if (kind === 'waiting') {
    link.label = s;
    refresh();
  }
  if (kind === 'closed' && (link.link || link.label === 'Disconnected' || s !== 'Disconnected'))
    link.close(s);
});
const link = new Session((line) => tx.send(line), linkEvent);
// Game only is local; a robot match remains wired even if USB drops.
const wired = () => match ? match.config.serial : choiceMode !== 'game';
let lastConfirmedBoard = null, restoreSession = true;
let choiceMode='', requested='', receivedPose=false, confirmedSid='';
let deferred = '';
let uncertainHardware = false;
const localAvailable = () => !link.pending && !needsSync && !uncertainHardware &&
  (!link.online || link.lifecycle === 'idle' || link.mode === 'demo');
const canStart = () => !startingAfterRviz && !startingAfterBridge && (choiceMode === 'game' ? localAvailable() :
  !link.pending && !needsSync && link.online && !!choiceMode &&
  confirmedSid === link.sid && link.exec === choiceMode &&
  (readyFor('start') || readyFor('start_rviz') || readyFor('start_bridge')));
const labels = {
  ros: 'ROS 2',
  moveit: 'MoveIt 2',
  mega: 'Mega',
  uno1: 'UNO 1',
  uno2: 'UNO 2',
  camera: 'Camera',
  engine: 'Chess engine',
};
const opNames = {
  restart: 'Returning both arms to HOME',
  start: 'Starting match',
  move: 'Move requested',
  ai: 'Laptop AI',
  pause: 'Pausing',
  resume: 'Resuming',
  stop: 'Stop requested',
  end: 'Ending match',
  sync: 'Checking position',
  set_home: 'Setting reference',
  return_home: 'Returning home',
  plan: 'Planning route',
  execute: 'Executing plan',
  jog: 'Jogging joint',
  gripper: 'Gripper',
  start_bridge:'Start bridge', start_rviz:'Start RViz',
  set_mode: 'Changing mode',
  plan_joints: 'Planning joint target',
  run_joints: 'Moving to joint target',
};
const EXEC_LABEL = { game: 'Game only', sim: 'Simulation', hardware: 'Hardware' };
function execSwitch() {

  const locked = !!match || !!link.pending || restartCompleted;
  return `<div class="switch execsw">${['game', 'sim', 'hardware']
    .map((k) =>
      btn('xmode-' + k, EXEC_LABEL[k], '', choiceMode === k ? 'active' : '', locked || (k === 'game' ? !localAvailable() : (link.online && link.modes.length>0 && !link.modes.includes(k)))),
    )
    .join('')}</div>`;
}
function applyMode(){
  if (!choiceMode || choiceMode === 'game' || requested || match || !link.can('set_mode')) return;
  if (!link.modes.includes(choiceMode)) {toast('Mode unavailable on laptop'); choiceMode='';return;}
  requested=choiceMode;
  if(!link.request('set_mode',{value:choiceMode})) requested='';
}
function sameBoard() {
  return link.synchronized && link.board.fen === (match?.board || simpleBoard).fen();
}
function boardStatus() {
  if (!link.online) return 'Connect the laptop in Settings';
  if (!link.fresh) return 'Waiting for a fresh board';
  if (link.board.blocked) return 'Board blocked at the laptop';
  if (link.board.pending) return 'Laptop processing ' + link.board.pending;
  if (!link.board.synced) return 'Waiting for board verification';
  if (!sameBoard())
    return match ? 'Checking position with laptop' : 'Set the starting position on the laptop';
  return 'Board synchronized';
}
function readyFor(op) {
  if (restartCompleted || !wired() || link.lifecycle === 'closing') return false;
  if (!link.can(op)) return false;

  if (op === 'restart') {
    return (
      ['sim', 'hardware'].includes(link.exec) &&
      link.live &&
      !link.pending
    );
  }
  if (['sync', 'end', 'pause'].includes(op)) return true;
  if (op === 'start_bridge' && choiceMode !== 'hardware') return false;
  if (op==='set_mode') return true;
  if(!match && confirmedSid!==link.sid) return false;
  if (!choiceMode || choiceMode!==link.exec || requested) return false;
  if (needsSync && !['start_bridge','start_rviz'].includes(op)) return false;
  if (['execute','run_joints','return_home','jog','set_home','gripper'].includes(op) && link.exec!=='game' && !link.live) return false;
  if (['plan','plan_joints','execute','run_joints','return_home','gripper','jog','set_home'].includes(op) && !(link.synchronized && link.live)) return false;
  if (op === 'start') return link.synchronized && (link.exec!=='hardware' || link.nodes.mega==='ready');
  if (['move', 'ai', 'resume'].includes(op)) return sameBoard();
  return true;
}
function job(op, fields = {}) {
  if (op !== 'stop' && !readyFor(op)) {
    toast(
      !link.online
        ? 'Connect the laptop in Settings'
        : needsSync
          ? 'Check the position before continuing'
          : link.pending
            ? 'Another command is pending'
            : !link.caps.includes(op)
              ? 'Unavailable on this laptop'
              : boardStatus(),
    );
    return false;
  }
  if (!link.request(op, fields)) {
    toast('Request could not be sent');
    return false;
  }
  return true;
}
function lock(reason) {
  plan = null;
  notice = reason;
  fault = reason;
  needsSync = true;
  resetSelection();
  if (match?.config.serial) {
    match.paused = true;
    match.pending = null;
    anim = null;
    pose = null;
  }
}
function refresh() {
  if (dialog === 'settings') settingsDialog();
  if (dialog === 'traffic') trafficDialog();
  draw();
}
function linkEvent(kind, p, reply) {
  if (kind === 'drop') {
    tx.close(reply);
    return;
  }
  if (kind==='status') {
    tx.retryDelay = 500;
    if (link.lifecycle === 'idle' && !link.pending && !uncertainHardware && !restartCompleted && wired()) {
      if (match) { match = null; screen = 'setup'; close(); resetSelection(); }
      needsSync = false; fault = notice = '';
      receivedPose = false; lastConfirmedBoard = null; restoreSession = false;
    }
  }
  if (kind === 'state') {
    const b = link.board;
    if (wired() && b.synced && (!match || match.board.fen() === b.fen) && lastConfirmedBoard?.fen() !== b.fen) lastConfirmedBoard = new Chess(b.fen);
    // Highlight, never commit, the coordinator's proposed legal AI move.
    if (match?.config.serial && !match.pending && link.pending?.req.op === 'ai' &&
        link.pending.req.fen === match.board.fen() && b.fen === match.board.fen() && b.pending) {
      match.stage(b.pending, 'AI', link.pending.req.id, performance.now());
      feedKey = '';
    }
    if (wired() && restoreSession && link.online && typeof b.stopped === 'boolean' && !link.pending) {
      if (b.stopped) {
        needsSync = true;
        notice = 'Game stopped. Check HOME recovery.';
      }
      if (b.roles && b.paused && b.synced && !b.pending &&
          !b.blocked && !b.stopped && link.live &&
          link.exec && link.lifecycle === 'active') {
        settings.roles = b.roles.map(role => role === 'ai' ? 'AI' : 'You');
        if (!match || match.board.fen() !== b.fen) match = new Match(settings, b.fen);
        match.paused = needsSync = true;
        choiceMode = link.exec;
        confirmedSid = link.sid;
        screen = 'play';
        notice = 'Game paused. Verify the board before resuming.';
      } else if (b.roles) return;
      restoreSession = false;
      refresh();
    }
  }
  if (kind==='joints' && wired()) receivedPose=true;
  if(kind==='status' && match?.config.serial && link.exec && choiceMode!==link.exec) lock('Laptop mode changed. End the match.');
  if (kind==='status' && !match && choiceMode && !confirmedSid && !uncertainHardware) applyMode();
  if (kind === 'joints' || kind === 'state') return;
  if (kind === 'workcellLog') {
    const panel = document.getElementById('workcellLogs');
    if (panel) panel.textContent = link.workcellLogs.join('\n');
    return;
  }

  if (kind === 'progress') {
    if (p?.phase === 'closing') refresh();
    else updateModel();
    if (dialog === 'traffic') trafficDialog();
    return;
  }
  if (kind === 'lost') {
    restoreSession = true;
    if (!wired()) { refresh(); return; }
    if (choiceMode === 'hardware' && (match || p || receivedPose)) uncertainHardware = true;
    receivedPose = false; lastConfirmedBoard = null; deferred = '';
    if (dialog === 'restartCheck') close();

    startingAfterRviz=false;
    startingAfterBridge=false;
    if(dialog==='homeCheck') close();
    requested=confirmedSid=''; if(!match)choiceMode='';
    plan = null;
    jplan = null;
    latest = '';
    if(!match && !p && reply && reply!=='Disconnected')toast(reply);
    if (wired() && (match || p)) lock('Link lost. Check the robot and board before continuing.');
    if (['confirmControl', 'chooseSquare', 'end', 'testopts', 'joints', 'scenario'].includes(dialog)) close();
  }
  if (kind === 'fault') {
    deferred = '';
    startingAfterRviz=false;
    startingAfterBridge=false;
    if(p.req.op==='set_mode'){requested=choiceMode=confirmedSid='';}
    if(['start_bridge','start_rviz','set_mode','plan','plan_joints'].includes(p.req.op) || (p.req.op==='start' && /HOME|initialized|engine|Hardware Z|bridge|rviz|probe|serial|MoveIt/i.test(reply))) fault=reply;
    else lock(reply);
    toast(reply);
    close();
    if (p.req.op !== 'stop' && link.online && /timed out|mismatch/.test(reply))
      link.request('stop', { arm: 0 });
  }
  if (kind === 'status' && plan && !link.caps.includes('execute')) {
    plan = null;
    latest = 'Plan unavailable. Plan again.';
  }
  if (kind === 'sent') {
    if (p.req.op !== 'plan') plan = null;
    if (p.req.op !== 'plan_joints') jplan = null;
    latest = '';
    fault = '';
  }
  if (kind === 'done') {
    const r = p.req;
    latest = opNames[r.op] + ' · complete';
    fault = '';
    switch (r.op) {
      case 'set_mode':
        confirmedSid=link.sid;requested='';latest=EXEC_LABEL[r.value];break;
      case 'start_bridge':
        toast('Arduino bridge ready');
        if (startingAfterBridge) {
          startingAfterBridge=false;
          start(false, false, true);
        }
        break;
      case 'start_rviz':
        toast('RViz ready'); if (startingAfterRviz) { startingAfterRviz = 'verified'; } break;
      case 'gripper':
        latest='Arm '+r.arm+' · Gripper '+esc(reply.grip || 'acknowledged'); toast(latest); break;
      case 'start':
        if (choiceMode !== link.exec || !wired()) { lock('Unexpected start confirmation'); break; }
        restoreSession = false;
        startMatch(true);
        break;
      case 'move':
      case 'ai': {
        const m = match;
        if (
          !m ||
          m.paused ||
          m.board.fen() !== r.fen ||
          (!m.pending && !m.stage(reply.uci, m.actor, r.id, performance.now())) ||
          m.pending?.m.lan !== reply.uci
        ) {
          lock('Unexpected move confirmation');
          break;
        }
        m.pending.finished = true;
        if (!m.commit()) {
          lock('Position mismatch. Check the board.');
          break;
        }
        lastConfirmedBoard = new Chess(m.board.fen());
        resetSelection();
        schedule();
        if (m.over && deferred === 'pause') deferred = '';
        if (m.over && !deferred) close();
        break;
      }
      case 'pause':
        if (match) {
          match.paused = true;
          notice = 'Paused by laptop.';
        }
        break;
      case 'resume':
        if (match) {
          match.paused = false;
          notice = '';
          schedule();
        }
        break;
      case 'stop':
        deferred = '';
        lock(
          'Game stopped. Wait for the laptop to enable Restart.'
        );
        break;

      case 'restart':
        uncertainHardware = false;
        receivedPose = false; lastConfirmedBoard = null;
        restartCompleted = true;
        choiceMode = '';
        confirmedSid = '';
        square = requested = '';
        startingAfterRviz = startingAfterBridge = false;
        needsSync = false;
        fault = '';
        notice = '';
        plan = null;
        jplan = null;

        if (match) match.pending = null;

        match = null;
        anim = null;
        pose = null;

        settings.scenario = 0;

        resetSelection();
        close();

        screen = 'setup';

        latest = 'Both arms HOME · Board reset verified';

        toast(latest);
        break;
      case 'sync':
        needsSync = false; uncertainHardware = false;
        notice = 'Laptop confirmed the same position.';
        latest = notice;
        toast(notice);
        break;
      case 'end':
        needsSync = false; uncertainHardware = false;
        confirmedSid = requested = choiceMode = '';
        receivedPose = false; lastConfirmedBoard = null;
        finish();
        break;
      case 'plan_joints':
        jplan = {
          token: reply.token,
          arm: r.arm,
          j2: r.j2,
          j3: r.j3,
          until: performance.now() + LIMIT.plan,
        };
        latest = 'Joint plan ready · Arm ' + r.arm;
        if (dialog === 'joints') jointDialog();
        break;
      case 'plan':
        plan = {
          token: reply.token,
          arm: r.arm,
          square: r.square,
          until: performance.now() + LIMIT.plan,
        };
        latest = 'Plan ready · Arm ' + r.arm + ' to ' + r.square.toUpperCase()+(r.home?' + HOME':'')+(r.z?' · Z cycle':'');
        break;
      default:
        latest = 'Arm ' + r.arm + ' · ' + r.op.replace(/_/g, ' ') + ' complete';
        toast(latest);
    }
  }
  feedKey = '';
  refresh();
}
function serialInfo() {
  const p = link.pending,
    m = match;
  if (p)
    return (
      `<section class="explain"><div class="eyebrow">Request #${p.req.id} · ${link.status}</div>
 <h2>${opNames[p.req.op]}</h2><p id="serialStep">${esc(deferred === 'pause' ? 'Pause queued after this move' : deferred === 'end' ? 'End queued after this move' : p.stage)}</p><div class="panel legalbox"><div class="inline">${ic('Clock3')}<strong>${(p.req.uci || m?.pending?.m.lan) ? esc((p.req.uci || m.pending.m.lan).toUpperCase()) : 'Waiting for the laptop'}</strong></div><p>The board stays unchanged until the laptop verifies the position.</p></div></section>` +
      actions(
        btn('live', 'Live view', 'Box'),
        ...(['ai','move'].includes(p.req.op) ? [btn('pause','Pause','Pause','btn',deferred==='pause'),btn('end','End match','SquareStop','btn',deferred==='end')] : []),
        btn('stop', 'Stop all', 'CircleStop', 'btn danger', !link.stopAllowed),
      )
    );
  // BUG-025: Connection recovery is not an emergency STOP.
  if (
    m.paused &&
    needsSync &&
    choiceMode === 'sim' &&
    restoreSession &&
    (!link.online || !link.fresh ||
      (!link.board.stopped && !link.board.blocked))
  ) {
    return (
      `<section class="explain">
        <div class="eyebrow">Connection recovery</div>
        <h2>Restoring match</h2>
        <p>${esc(link.online
          ? 'Waiting for verified laptop state.'
          : 'Waiting for automatic reconnection.')}</p>
        <div class="panel legalbox">
          <strong>Match temporarily locked</strong>
          <p>${esc(link.online
            ? boardStatus()
            : 'No new moves will be requested.')}</p>
        </div>
      </section>` +
      actions(
        btn('live', 'Live view', 'Box'),
        btn('settings', 'Status', 'Activity'),
        btn('stop', 'Stop all', 'CircleStop',
          'btn danger', !link.stopAllowed)
      )
    );
  }

  const recoverableSimulation =
    link.exec === 'sim' &&
    link.lifecycle === 'active' &&
    link.online &&
    link.live &&
    link.synchronized &&
    link.board.paused &&
    !link.board.stopped &&
    !link.board.blocked &&
    !link.board.pending &&
    sameBoard();

  if (
    m.paused &&
    needsSync &&
    ['sim', 'hardware'].includes(link.exec) &&
    !recoverableSimulation
  ) {
    return (
      `<section class="explain">
        <div class="eyebrow">Game stopped</div>
        <h2>Restart required</h2>
        <p>${esc(notice)}</p>
        <div class="panel legalbox">
          <strong>HOME recovery</strong>
          <p>${
            readyFor('restart')
              ? 'Ready to return both arms to HOME.'
              : 'Waiting for the laptop to permit recovery.'
          }</p>
        </div>
      </section>` +
      actions(
        btn('live', 'Live view', 'Box'),
        btn(
          'restart',
          'Restart',
          'RefreshCcw',
          'btn primary',
          !readyFor('restart')
        )
      )
    );
  }

  if (m.over) return '';
  if (m.paused)
    return (
      `<section class="explain"><div class="eyebrow">Match paused</div><h2>${nameOf(m.turn)} to move</h2><p>${esc(notice)}</p>
 <div class="panel legalbox"><div class="inline">${ic('LockKeyhole')}<strong>Manual control locked</strong></div><p>${esc(boardStatus())}</p></div></section>` +
      actions(
        btn('end', 'End match', '', 'btn danger'),
        !link.online
          ? btn('settings', 'Reconnect', 'Usb', 'btn primary')
          : needsSync
            ? btn('sync', 'Check board', 'RefreshCw', 'btn primary',
                !link.can('sync') ||
                (link.exec === 'sim' && !recoverableSimulation))
            : btn('resume', 'Resume', 'Play', 'btn primary', !readyFor('resume')),
      )
    );
  if (!readyFor(m.actor === 'AI' ? 'ai' : 'move')) {
    const msg = !sameBoard() ? boardStatus() : 'The laptop has not enabled this turn.';
    return (
      `<section class="explain"><div class="eyebrow">Turn on hold</div><h2>${esc(msg)}</h2><p>Waiting for the laptop to be ready.</p></section>` +
      actions(
        btn('end', 'End match'),
        btn('settings', 'Status', 'Activity'),
        btn('stop', 'Stop all', 'CircleStop', 'btn danger', !link.link),
      )
    );
  }
  return '';
}
function serialLive() {
  const m = match,
    p = link.pending;
  const headline = p
    ? opNames[p.req.op]
    : m?.paused
      ? 'Match paused'
      : m?.over || (m ? nameOf(m.turn) + ' to move' : 'Robot telemetry');
  const inspect = boardOnly && !m;
  const stage = inspect
    ? `<div class="remoteBoard">${link.fresh ? boardView(new Chess(link.board.fen), true) : '<p class="muted">Waiting for a fresh board</p>'}</div><div class="caption">Read-only laptop position · ${esc(boardStatus())}</div>`
    : `<div class="viewport" id="viewport"></div><div class="caption" id="modelhint"></div><div class="caption">${link.mode === 'demo' ? 'Test data only. No motors connected.' : 'Joint values come from the laptop. Check the source before operating.'}</div>`;
  return `<div class="scene"><div class="stage">${inspect ? '' : toolbar()}<h2>${inspect ? 'Board position' : 'Live view'}</h2><small>${esc(link.status)} · ${inspect ? 'Laptop board feed' : 'Laptop joint feed'}</small>${stage}</div>
 <div class="status panel livefeed"><div class="eyebrow">${esc(link.status)}</div><h2>${esc(headline)}</h2>
 <div class="muted" id="serialStep">${esc(p?.stage || fault || boardStatus())}</div><div class="live-details"><hr>${readings(0)}${armHealth(0)}<hr>${readings(1)}${armHealth(1)}<hr>
 ${m ? [0, 1].map((a) => `<div class="row"><strong>${nameOf(a)} / ${m.config.roles[a]}</strong></div>`).join('') : `<div class="pair feedbuttons">${btn('settings', 'Status', 'Activity', 'btn compact')}${btn('inspect', inspect ? 'View arms' : 'View board', inspect ? 'Box' : 'Grid2x2', 'btn compact')}</div>`}
 </div>${actions(btn('match', m ? 'Board' : 'Match setup', m ? 'Grid2x2' : 'Swords'), btn('stop', 'Stop all', 'CircleStop', 'btn danger', !wired() || !link.stopAllowed))}
 </div></div>`;
}
function updateFeed() {
  if ($('serialStep') && link.pending) $('serialStep').textContent = deferred ? (deferred === 'pause' ? 'Pause queued after this move' : 'End queued after this move') : link.pending.stage;
  for (const a of [0, 1]) {
    if ($('arm' + a))
      $('arm' + a).textContent = link.live
        ? link.mode === 'demo'
          ? 'Demo'
          : link.nodes['uno' + (a + 1)] || 'unknown'
        : 'No fresh data';
    for (let i = 0; i < 3; i++)
      if ($('v' + a + i)) $('v' + a + i).textContent = link.live ? fmt(link.q[a][i], i) : '—';
  }
  if ($('viewport') && twin) {
    if (!wired()) {
      twin.show([home(),home()], match?.board || simpleBoard, theme);
      if ($('poseSource')) $('poseSource').textContent = 'Game only · No robot motion';
      if ($('modelhint')) $('modelhint').textContent = 'Game only · HOME reference, no robot motion';
      return;
    }
    if($('poseSource')) $('poseSource').textContent=link.live?'ROS · Joint feed':receivedPose?'Joint feed lost':'HOME · Reference only';
    twin.canvas.style.visibility = 'visible';
    if ($('modelhint'))
      $('modelhint').textContent = link.live ? modelHint() : receivedPose ? 'Feedback lost · Last received pose held' : 'HOME reference only · Waiting for ROS';
    if ($('feedLabel')) $('feedLabel').textContent = link.live ? 'Joint feed' : 'No joint feed';
    if(!receivedPose && !link.live) twin.show([home(),home()],lastConfirmedBoard || simpleBoard,theme);
    if (link.live)
      twin.show(link.q, match?.board || lastConfirmedBoard || simpleBoard, theme);
  }
}
function serialControl() {
  const p = link.pending,
    showPlan = plan && plan.arm === arm + 1 && performance.now() < plan.until;
  const disable = (op) => !readyFor(op);
  const jogDisabled = disable('jog') ? ' disabled' : '';
  return `<div class="scene"><div class="stage">${toolbar()}<h2>Arm control</h2><small>${esc(link.status)} · Confirm each request on the tablet</small>
 <div class="viewport" id="viewport"></div><div class="caption" id="modelhint"></div>
 <div id="serialStep" class="caption ${fault ? 'bad' : 'accent'}">${esc(p ? p.stage : fault || latest || 'The laptop decides which actions are available.')}</div></div>
 <div class="status panel manual"><div class="switch">${[0, 1].map((a) => btn('arm-' + a, 'Arm ' + (a + 1), '', arm === a ? 'active' : '', !!p)).join('')}</div>
 ${armHealth(arm)}<hr><div class="row"><h3>Joint position</h3><small>${link.live ? 'Live' : 'Waiting for data'}</small></div>
 ${['Lift', 'Shoulder', 'Elbow'].map((name, i) => `<div class="row jog">${name}<span class="mono" id="v${arm}${i}">—</span>${['0', '1'].map((d, j) => round('jog-' + i + '-' + d, j ? 'Plus' : 'Minus', (j ? 'Increase ' : 'Decrease ') + name).replace('<button ', '<button ' + (i===0?' disabled':jogDisabled) + ' ')).join('')}</div>`).join('')}
 <div class="pair">${btn('reference', 'Set home', '', 'btn compact', disable('set_home'))}${btn('home', 'Return home', 'House', 'btn compact', disable('return_home'))}</div>
 <div class="pair">${btn('grip-0','Open gripper','','btn compact',disable('gripper'))}${btn('grip-1','Close gripper','','btn compact',disable('gripper'))}</div>
 <div class="pair">${btn('settings','Laptop tools','Settings','btn compact')}${btn('probe','Probe + retreat','','btn compact',disable('plan'))}</div>
 <div class="pair">${btn('square', square ? 'Plan ' + square.toUpperCase() : 'Plan square', 'LandPlot', 'btn compact', disable('plan'))}${btn('execute', 'Execute', 'Play', 'btn compact primary', !showPlan || disable('execute'))}</div>
 <div class="pair">${btn('testopts', 'Test options', 'Settings2', 'btn compact', !link.caps.includes('plan'))}${btn('joints', 'Joint target', 'Move', 'btn compact', !link.caps.includes('plan_joints'))}</div>
 <div class="grow"></div>${needsSync ? btn('sync', 'Check board', 'RefreshCw', 'btn compact', !link.can('sync')) : `<small>${link.mode === 'demo' ? 'Bench test · No motors' : 'Software stop requires the laptop link.'}</small>`}
 ${btn('stop', 'Stop all', 'CircleStop', 'btn danger', !link.link || !link.mode || p?.req.op === 'stop')}</div></div>`;
}
let confirmation = null;
function confirmControl(op, fields, summary) {
  if (match || !wired() || !readyFor(op)) return;
  confirmation = { op, fields: { arm: arm + 1, ...fields }, sid: link.sid };
  modal(
    'confirmControl',
    'Confirm arm request',
    `<p>Arm ${arm + 1} · ${esc(link.status)}</p><div class="panel legalbox"><strong>${esc(summary)}</strong>
 <p>${op === 'set_home' ? 'This records the current reference and may enable the motors. Verify physical HOME first. J1 125.579 mm · J2 +90° · J3 0°.' : link.mode === 'demo' ? 'The test peer will reply without moving hardware.' : 'Confirm homing has been completed and the path is clear.'}</p></div>` +
      actions(
        btn('close', 'Cancel'),
        btn('sendControl', 'Send request', 'SendHorizontal', 'btn primary'),
      ),
  );
}
const jplanValid = (f) =>
  !!jplan &&
  jplan.arm === arm + 1 &&
  jplan.until > performance.now() &&
  (!f || (f.token === jplan.token && f.j2 === jplan.j2 && f.j3 === jplan.j3));
function testDialog() {
  const seg = (label, key, opts) =>
    `<div class="row"><strong>${label}</strong></div><div class="switch">${opts
      .map(([v, name]) => btn('tset-' + key + '-' + v, name, '', test[key] === v ? 'active' : '', key==='ik' && v==='raw' && link.exec==='hardware'))
      .join('')}</div>`;
  modal(
    'testopts',
    'Test options · Arm ' + (arm + 1),
    `<p>Applied to the next plan. Plan again after changing them.</p>
 <div class="row"><strong>Piece</strong></div><div class="squaregrid piecegrid">${PIECE_CHOICES.map((p) => btn('tset-piece-' + p, p === 'hover' ? 'Hover' : p[0].toUpperCase() + p.slice(1), '', test.piece === p ? 'active' : '')).join('')}</div>
 <div class="testgrid">${seg('Z cycle', 'z', [[false, 'Off'], [true, 'On']])}
   ${seg('Automatic gripper', 'gripper', [[false, 'Off'], [true, 'On']])}
${seg('Inverse kinematics', 'ik', [['raw', 'Raw'], ['cal', 'Calibrated']])}
 ${seg('Motion', 'strict', [[true, 'Strict'], [false, 'Waypoints']])}
 ${seg('Return home after', 'home', [[false, 'No'], [true, 'Yes']])}</div>` +
      actions(btn('close', 'Done', 'Check', 'btn primary')),
  );
}
document.addEventListener('input',e=>{
  const k=e.target.dataset.joint;
  if(dialog!=='joints'||!['j2','j3'].includes(k)) return;
  test[k]=Number(e.target.value);jplan=null;
  $('label'+k).textContent=test[k]+'°';
  document.querySelector('[data-a="jrun"]').disabled=true;
  document.querySelector('.dialog .caption').textContent='Plan again';
});
function jointDialog() {
  const row = (k, name, lim) =>
    `<div class="row jog"><strong>${name}</strong>${[-10, -1].map((d) => btn('jd-' + k + '-m' + -d, '−' + -d + '°', '', 'btn compact')).join('')}<input type="range" aria-label="${name}" data-joint="${k}" min="-${lim}" max="${lim}" value="${test[k]}"><span id="label${k}" class="mono">${test[k]}°</span>${[1, 10].map((d) => btn('jd-' + k + '-p' + d, '+' + d + '°', '', 'btn compact')).join('')}<small>±${lim}°</small></div>`;
  const ready = jplanValid() && jplan.j2 === test.j2 && jplan.j3 === test.j3;
  modal(
    'joints',
    'Joint target · Arm ' + (arm + 1),
    `<p>Simulation only. Plan first, then execute.</p>${row('j2', 'Shoulder (J2)', 145)}${row('j3', 'Elbow (J3)', 155)}
 <div class="small caption ${ready ? 'accent' : ''}">${ready ? 'Plan ready' : 'No valid plan'}</div>` +
      actions(
        btn('jplan', 'Plan target', 'LandPlot', 'btn', !readyFor('plan_joints')),
        btn('jrun', 'Execute', 'Play', 'btn primary', !ready || !readyFor('run_joints')),
      ),true,
  );
}
function chooseSquare() {
  const squares = Array.from({ length: 64 }, (_, i) => 'abcdefgh'[i % 8] + (8 - Math.floor(i / 8)));
  modal(
    'chooseSquare',
    'Plan a route · Arm ' + (arm + 1),
    `<p>Choose one square. Planning does not run the arm.</p><div class="squaregrid">${squares.map((s) => btn('target-' + s, s.toUpperCase(), '', s === square ? 'active' : '')).join('')}</div>`,
  );
}
function serialAction(kind, x, y) {
  if (!wired()) return false;
  if (
    ['home', 'reference', 'jog', 'grip', 'square', 'target', 'execute', 'sendControl', 'testopts', 'joints', 'jplan', 'jrun'].includes(
      kind,
    )
  ) {
    if (match || screen !== 'control') return true;
    if (kind === 'home') confirmControl('return_home', {}, 'Return to the home position');
    if (kind === 'reference') confirmControl('set_home', {}, 'Set the current position as home');
    if (kind === 'jog') {
      const d = y === '1' ? 1 : -1;
      confirmControl(
        'jog',
        { joint: +x + 1, delta: d * (x === '0' ? 0.005 : Math.PI / 36) },
        ['Lift', 'Shoulder', 'Elbow'][+x] + (d === 1 ? ' +' : ' −') + (x === '0' ? '5 mm' : '5°'),
      );
    }
    if (kind === 'grip')
      confirmControl(
        'gripper',
        { action: x === '1' ? 'close' : 'open' },
        x === '1' ? 'Close the gripper' : 'Open the gripper',
      );
    if (kind === 'square') chooseSquare();
    if (kind === 'target') {
      close();
      square = x;
      plan = null;
      job('plan', { arm: arm + 1, square, ...testFields() });
    }
    if (kind === 'execute' && plan && plan.arm === arm + 1 && plan.until > performance.now())
      confirmControl(
        'execute',
        { token: plan.token, square: plan.square },
        'Execute the route to ' + plan.square.toUpperCase()+(test.home?' + HOME':'')+(testFields().z?' · Z cycle':' · Hover'),
      );
    if (kind === 'testopts') testDialog();
    if (kind === 'joints') jointDialog();
    if (kind === 'jplan') {
      jplan = null;
      job('plan_joints', { arm: arm + 1, j2: test.j2, j3: test.j3, ik: test.ik, strict: test.strict });
    }
    if (kind === 'jrun' && jplanValid())
      confirmControl(
        'run_joints',
        { j2: jplan.j2, j3: jplan.j3, token: jplan.token },
        'Move to J2 ' + jplan.j2 + '° · J3 ' + jplan.j3 + '°',
      );
    if (kind === 'sendControl') {
      close();
      const c = confirmation;
      confirmation = null;
      if (!c || c.sid !== link.sid || c.fields.arm !== arm + 1) return true;
      if (
        c.op === 'execute' &&
        (!plan || plan.token !== c.fields.token || plan.until <= performance.now())
      ) {
        toast('Plan expired. Plan again.');
        return true;
      }
      if (c.op === 'run_joints' && !jplanValid(c.fields)) {
        toast('Joint plan expired. Plan again.');
        return true;
      }
      job(c.op, c.fields);
    }
    return true;
  }
  if (kind === 'sync') {
    if (!link.fresh) {toast('Waiting for laptop board');return true;}
    modal('syncCheck','Verify the board',`<p>Restore and check the board first. There is no camera verification. For robot modes both arms must be at HOME.</p><p>${esc(link.board.fen)}</p>`+actions(btn('close','Cancel'),btn('verified','I checked','Check','btn primary')));
    return true;
  }
  if (kind === 'resume') {
    if (match?.paused) job('resume', { fen: match.board.fen() });
    return true;
  }
  if (kind === 'stop') {
    stopAll();
    return true;
  }
  return false;
}
function restartGame() {
  if (!readyFor('restart')) {
    toast('Wait for verified robot readiness.');
    return;
  }

  modal(
    'restartCheck',
    'Restart game?',
    `<p>Both arms will return to HOME using the laptop motion system.</p>
     <p>The chessboard will reset only after the laptop verifies both arms.</p>
     <p>Check that the robot paths are clear.</p>
     ${link.exec === 'hardware' ? `
       <p><strong>Hardware confirmation:</strong></p>
       <p>Confirm both grippers are physically empty,
       both robot paths are clear, and the workcell
       is safe before returning HOME.</p>
       <p>Arrange the chess pieces in their initial
       positions before starting the next match.</p>
       <p>Restart cannot recover an unverified
       physical HOME after a hardware fault.</p>
     ` : ''}` +
    actions(
      btn('close', 'Cancel'),
      btn(
        'restartConfirmed',
        'Return HOME',
        'RefreshCcw',
        'btn primary'
      )
    )
  );
}

function stopAll() {
  if (!wired()) return;
  if (!link.stopAllowed) return;
  deferred = '';
  requested = '';
  startingAfterRviz = startingAfterBridge = false;
  close();
  lock('Stop requested. Check the robot before continuing.');
  if (!job('stop', { arm: 0 })) {
    lock('Stop not delivered. Use the physical stop.');
    refresh();
  }
}
function feedSignature() {
  return [
    link.online,
    link.live,
    link.fresh,
    link.board?.fen,
    link.board?.synced,
    link.board?.blocked,
    link.board?.pending,
    link.board?.stopped,
    link.board?.paused, link.board?.grippers?.join(','), link.lifecycle, link.pending?.phase, deferred,
    link.caps.join(','),
    link.pending?.req?.op,
    requested,
    !!plan,
    needsSync,
  ].join('|');
}
function checkFeed(now) {
  link.tick();
  if (now < nextUpdate) return;
  nextUpdate = now + 120;
  if (plan && plan.until <= now) {
    plan = null;
    latest = 'Plan expired. Plan again.';
    feedKey = '';
  }
  const key = feedSignature();
  if (
    wired() &&
    match &&
    !match.paused &&
    !match.over &&
    !link.pending &&
    link.fresh &&
    link.board?.blocked
  ) {
    lock('The laptop blocked this position. Check the board.');
    refresh();
    return;
  }
  // Let a tap finish before replacing the board on a telemetry refresh.
  if (key !== feedKey && now - lastTouch > 210) {
    feedKey = key;
    refresh();
  } else if (wired()) updateFeed();
}

function size() {
  const scale = Math.min(innerWidth / 1280, innerHeight / 800);
  document.documentElement.style.fontSize = scale * 16 + 'px';
  if (twin) twin.resize();
}
size();
addEventListener('resize', size);
function toast(text) {
  $('toast').textContent = text;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => ($('toast').textContent = ''), 3200);
}
function modal(name, title, body, wide = false) {
  dialog = name;
  $('modal').innerHTML =
    `<section class="overlay"><div class="panel dialog ${wide ? 'wide' : ''}" role="dialog" aria-modal="true" aria-label="${esc(title)}"><div class="row"><h2>${title}</h2>${round('close', 'X', 'Close')}</div>${body}</div></section>`;
}
function close() {
  dialog = '';
  $('modal').innerHTML = '';
}
function top() {
  const mode = wired() ? (link.online ? link.status : 'Serial offline') : 'Game only';
  const main = screen === 'play' || screen === 'setup';
  $('head').innerHTML =
    `<button data-a="brand" class="brand" aria-label="INNOVATRONICS home"><b><img alt="" src="${ART.teamlogo}"></b>INNOVATRONICS</button>
 <nav>${btn('match', 'Match', 'Swords', main ? 'active' : '')}${btn('live', 'Live view', 'Box', screen === 'live' ? 'active' : '')}${btn('control', 'Control', 'SlidersHorizontal', screen === 'control' ? 'active' : '')}</nav>
 <div class="grow"></div>${execSwitch()}${screen !== 'play' && (needsSync || link.can('restart')) ? btn('restart', 'Restart', 'RefreshCcw', 'quicklink', !readyFor('restart')) : ''}${btn('connect',link.online?(restoreSession && link.mode !== 'demo' && link.nodes.ros === 'ready' ? 'Synchronizing' : 'Connected'):tx.retryTimer?'Reconnecting':tx.active?'Connecting':'Connect',link.online?'Check':'Usb','quicklink'+(link.online?' online':''))}
 <button class="theme-button" data-a="themes">${ic('Palette')}<span>${theme}</span>${ic('ChevronDown')}</button>${round('settings', 'Settings', 'Settings')}`;
}
function choice(a) {
  const who = settings.roles[a];
  return `<section class="choose ${a ? 'right' : 'left'}">${badge(a)}<div class="eyebrow">Arm ${a + 1}</div>
 <h2>${nameOf(a)}</h2><div class="switch">${['You', 'AI'].map((role, i) => btn('role-' + a + '-' + role, role, i ? 'Bot' : 'UserRound', role === who ? 'active' : '')).join('')}</div>
 <small>${who === 'AI' ? settings.levels[a] + ' AI' : 'Tablet'}</small></section>`;
}
function setup() {
  if (restartCompleted) {
    return `<div class="setup">
      <div class="halo"></div>

      <div class="intro">
        <h1>Restart completed</h1>
        <p>Both arms returned to HOME successfully.</p>
      </div>

      <section class="panel">
        <h2>HOME verified</h2>
        <p>Robot 1: HOME</p>
        <p>Robot 2: HOME</p>
        <p>Chessboard reset verified.</p>
        <p>Press End Game to start a new match.</p>
      </section>

      <div class="foot">
        ${btn(
          'endRecoveredGame',
          'End Game',
          'SquareStop',
          'btn danger'
        )}
      </div>
    </div>`;
  }

  return `<div class="setup"><div class="halo"></div><div class="intro"><h1>New match</h1><p>${!choiceMode?'Select a mode above':choiceMode==='game'?'Local chess · No laptop or robot required':settings.scenario ? 'Test position · '+esc(SCENARIOS[settings.scenario].name):!link.online?'Connect the tablet to the laptop':requested||link.exec!==choiceMode?'Waiting for mode confirmation':choiceMode==='hardware'&&link.nodes.mega!=='ready'?'Start Game will connect the Arduino bridge':choiceMode!=='game'&&!link.live?'Start game will open RViz':settings.serial ? esc(link.pending ? opNames[link.pending.req.op] : needsSync ? 'Check the board in Settings' : link.online && !link.synchronized ? boardStatus() : !link.can('start') ? 'Start is disabled by the laptop' : 'USB connected · Choose who directs each arm.') : 'Choose who directs each arm.'}</p></div>
 <button class="hero" data-a="live" aria-label="View the SCARA arms in 3D"><div class="viewport" id="viewport"></div><small id="poseSource"></small></button>
 ${choice(0)}${choice(1)}

 <div class="foot"><div class="pair">
 ${settings.roles.includes('AI') ? `<button data-a="level">${ic('Bot')}<span>${settings.levels.join(' / ')}</span>${ic('ChevronDown')}</button>` : ''}</div>

 ${btn('start','Start game','Play','btn primary',!canStart())}<div class="pair entry">${settings.serial && link.pending ? btn('stop', 'Stop all', 'CircleStop', 'bad', !link.stopAllowed) : btn('serialSetup', !settings.serial ? 'Laptop serial' : 'Link settings', 'Usb', 'accent')}<button data-a="live">${ic('Rotate3D')}<span>View in 3D</span>${ic('ChevronRight')}</button></div></div></div>`;
}
function boardView(board, remote = false) {
  let html = '',
    coords = '';
  const lastMove = remote ? null : last(match.history),
    inCheck = board.inCheck(),
    flip = !remote && match.config.roles.join('') === 'AIYou';
  for (let y = 0; y < 8; y++) {
    const rank = flip ? y + 1 : 8 - y,
      file = 'abcdefgh'[flip ? 7 - y : y];
    coords += `<span class="coord rank" style="top:${(y + 0.5) * 12.5}%">${rank}</span><span class="coord file" style="left:${(y + 0.5) * 12.5}%">${file.toUpperCase()}</span>`;
    for (let x = 0; x < 8; x++) {
      const sq = 'abcdefgh'[flip ? 7 - x : x] + rank,
        p = board.get(sq);
      let c = (x + y) % 2 ? 'cell dark' : 'cell';
      if (!remote) {
        if (lastMove && [lastMove.from, lastMove.to].includes(sq)) c += ' last';
        if (sq === selected || sq === match.pending?.m.from) c += ' sel';
        if (sq === bad) c += ' illegal';
        if (sq === (preview || match.pending?.m)?.to) c += ' target';
        else if (!preview && targets.some((m) => m.to === sq))
          c += ' legal' + (p ? ' capture' : '');
      }
      if (p?.type === 'k' && p.color === board.turn() && inCheck) c += ' check';
      html += `<button class="${c}" ${remote ? 'tabindex="-1"' : 'data-a="sq-' + sq + '"'} aria-label="${sq}${p ? ' ' + side(p.color) + ' ' + names[p.type] : ''}">${p ? piece(p) : ''}</button>`;
    }
  }
  return `<div class="boardwrap">${coords}<div class="board">${html}</div></div>`;
}
function player(a) {
  return `<div class="panel player ${match.turn === a ? 'current' : ''}">${badge(a)}<div class="grow"><strong>${nameOf(a)}</strong><small>Arm ${a + 1} &nbsp; / &nbsp; ${match.config.roles[a]}</small></div>
 </div>`;
}
const actions = (...buttons) =>
  '<div class="grow"></div><div class="pair actions">' + buttons.join('') + '</div>';
function playInfo() {
  const m = match,
    a = m.turn,
    turn = nameOf(a),
    log = last(m.history),
    ai = m.actor === 'AI';
  if (m.config.serial) {
    const info = serialInfo();
    if (info) return info;
  }
  if (m.over)
    return (
      `<section class="explain"><div class="eyebrow">Match complete</div><h2>${m.over}</h2><p>${m.history.length} moves played</p></section>` +
      actions(
        btn('history', 'Moves', 'History'),
        btn('end', 'New match', 'RefreshCcw', 'btn primary'),
      )
    );
  if (m.paused)
    return (
      `<section class="explain"><div class="eyebrow">Match paused</div><h2>${turn} to move</h2><p>${esc(notice || 'The match and arms are paused.')}</p>
 <div class="panel legalbox"><div class="inline">${ic('LockKeyhole')}<strong>Manual control locked</strong></div><p>End the match to adjust the arms manually.</p></div></section>` +
      actions(
        btn('end', 'End match', 'SquareStop', 'btn danger'),
        btn('resume', 'Resume', 'Play', 'btn primary', false),
      )
    );
  if (promotions.length)
    return (
      `<section class="explain"><div class="eyebrow">Pawn promotion</div><h2>Choose a piece</h2><div class="pair promote">${promotions.map((t) => `<button data-a="promote-${t.promotion}" aria-label="${names[t.promotion]}">${piece({ type: t.promotion, color: t.color })}</button>`).join('')}</div></section>` +
      actions(btn('cancel', 'Cancel', 'Undo'))
    );
  if (preview || bad) {
    const ok = !!preview;
    const text = ok
      ? `Arm ${a + 1} will move the ${turn.toLowerCase()} ${names[preview.piece]}${preview.promotion ? ' and promote to ' + names[preview.promotion] : ''}.`
      : selected === 'e2' && bad === 'e5' && m.board.get(selected)?.type === 'p'
        ? 'A pawn can only advance one or two squares from its starting square.'
        : 'That move is not legal in this position.';
    return (
      `<section class="explain"><div class="eyebrow ${ok ? '' : 'bad'}">${ok ? 'Move preview' : 'Illegal move'}</div>
  <h2>${selected} &nbsp; → &nbsp; ${ok ? preview.to : bad}</h2><p>${text}</p>
  <div class="panel legalbox"><div class="inline ok">${ic(ok ? 'ShieldCheck' : 'LockKeyhole')}<strong>${ok ? 'Legal move' : 'No command sent'}</strong></div>
  <p>${ok ? (m.config.serial ? 'The laptop checks this move and confirms the resulting position.' : 'Simulation only. No motors will run.') : 'The board is unchanged. It’s still your turn.'}</p></div></section>` +
      (ok
        ? actions(btn('cancel', 'Cancel'), btn('confirm', 'Confirm move', 'Check', 'btn primary'))
        : actions(btn('retry', 'Choose another square', 'Undo2', 'btn primary')))
    );
  }
  const title = m.pending
    ? 'Arm ' + (a + 1) + ' is moving'
    : (m.board.inCheck() ? 'Check · ' : '') +
      (ai
        ? turn + ' is thinking'
        : m.config.roles.every((r) => r === 'You')
          ? turn + ' to move'
          : 'Your move');
  const dest = [...new Set(targets.map((mv) => mv.to))];
  const hint = m.pending
    ? `${m.pending.m.from} → ${m.pending.m.to} · <span id="step">Preparing move</span>`
    : ai
      ? `${settings.levels[a]} AI directs Arm ${a + 1}.`
      : selected
        ? dest.length
          ? dest.length <= 4
            ? 'Legal squares · ' + dest.join('  ·  ')
            : 'Choose one of the highlighted squares.'
          : 'This piece has no legal moves.'
        : 'Select a ' + turn.toLowerCase() + ' piece to see its legal moves.';
  return (
    `<section class="explain"><h2>${title}</h2><p>${hint}</p></section>
 <div class="lastline"><small>${log ? 'Last move &nbsp; ' + log.san : 'Starting position'}</small>${!ai && !m.pending ? btn('uci','UCI','','accent'):''}${btn('history', 'Moves', 'History', '')}</div>
 <div class="panel preview"><div class="row"><strong>Arm position</strong><div class="pair"><small id="feedLabel">${m.config.serial ? 'Joint feed' : 'Simulation'}</small>${ic('Maximize')}</div></div><button aria-label="Expand live view" data-a="live"><div id="viewport" class="viewport"></div></button></div>` +
    actions(
      btn('end', m.config.serial ? 'End match' : 'New match', 'RefreshCcw'),
      btn(
        'stop',
        'Stop game',
        'CircleStop',
        'btn danger',
        m.config.serial && !link.online
      ),
      btn('pause', 'Pause game', 'Pause'),
    )
  );
}
function play() {
  const flip = match.config.roles.join('') === 'AIYou';
  return `<div class="play">${boardView(match.board)}<div class="matchinfo">${player(flip ? 0 : 1)}${player(flip ? 1 : 0)}${playInfo()}</div></div>`;
}
function toolbar() {
  return `<div class="pair toolbar">${round('top', 'Grid2x2', 'Top view')}${round('out', 'Minus', 'Zoom out')}${round('in', 'Plus', 'Zoom in')}${round('reset', 'RotateCcw', 'Reset view')}</div>`;
}
function armHealth(a) {
  const h = link.online ? link.health : null;
  const arm = h?.arms?.[a];
  const hardware = link.exec === 'hardware';

  const flag = (value) =>
    value === true ? 'ready' :
    value === false ? 'fault' : 'unknown';

  const rows = [
    ['Arduino', hardware ?
      (link.online ? link.nodes['uno' + (a + 1)] : 'unknown')
      : 'idle'],
    ['Joint feed', link.live && arm?.feedback ? 'ready' : 'unknown'],
    ['Controllers', h?.controllers || 'unknown'],
    ['Model HOME', arm?.feedback ?
      (arm.model_home ? 'ready' : 'idle') : 'unknown'],
    ['Physical HOME', hardware ? flag(arm?.home) : 'idle'],
    ['Enabled', hardware ? flag(arm?.enabled) : 'idle'],
    ['Motion', arm ?
      (arm.cancelled ? 'fault' :
       arm.active || arm.busy ? 'busy' : 'idle')
      : 'unknown']
  ];

  if (link.fresh && link.board.grippers) {
    rows.push([hardware ? 'Gripper ACK' : 'Virtual gripper', link.board.grippers[a].toLowerCase()]);
  }

  const colors = {
    ready: '#22c55e',
    busy: '#eab308',
    fault: '#ef4444',
    offline: '#ef4444',
    idle: '#929292',
    open: '#22c55e',
    closed: '#eab308',
    unknown: '#929292'
  };

  return `<div class="arm-health">${rows.map(([name,state]) =>
    `<div class="row">
      <span><i style="display:inline-block;width:8px;height:8px;
      border-radius:50%;margin-right:7px;
      background:${colors[state] || colors.unknown}"></i>${name}</span>
      <small>${esc(state || 'unknown')}</small>
    </div>`
  ).join('')}</div>`;
}

function readings(a) {
  return `<div class="armdata"><div class="row"><span class="eyebrow">Arm ${a + 1}</span><strong id="arm${a}"></strong></div>
 <div class="readings">${['J1 · Lift', 'J2 · Base', 'J3 · Elbow'].map((t, i) => `<div><span>${t}</span><b class="mono" id="v${a}${i}">—</b></div>`).join('')}</div></div>`;
}
function live() { return serialLive(); }
function control() { return serialControl(); }
function modelHint() {
  return twin?.renderer
    ? 'Drag to rotate · Use + and − to zoom'
    : '2D joint projection · WebGL unavailable';
}
function updateModel(){updateFeed();}
function draw() {
  feedKey = feedSignature();
  document.body.dataset.theme = theme;
  top();
  $('screen').innerHTML = { play, setup, control, live }[screen]();
  if ($('viewport') && !twin) twin = new Twin();
  if (twin) {
    twin.canvas.style.visibility = 'visible';
    twin.attach($('viewport'));
  }
  updateModel();
}
function go(where) {
  if (where === 'control' && match) {
    toast('End the match before using manual controls.');
    return;
  }
  if (where !== 'control') plan = null;
  if (where === 'control' && link.pending && screen !== 'control') {
    toast('Wait for the current request.');
    return;
  }
  jogMotion = null;
  close();
  screen = where;
  draw();
}

function themesDialog() {
  const colors = [
    ['#ecdabc', '#987055'],
    ['#f6f1d9', '#759984'],
    ['#c6e0e9', '#4a7190'],
  ];
  modal(
    'themes',
    'Choose a theme',
    `<p>Switch colors without changing your match.</p><div class="themegrid">${themes
      .map(
        (t, i) =>
          `<button class="${theme === t ? 'active' : ''}" data-a="theme-${t}"><div class="sample">${Array.from(
            { length: 15 },
            (_, j) =>
              `<b style="background:${colors[i][j % 2]}">${j === 6 || j === 8 ? piece({ type: j === 6 ? 'k' : 'n', color: j === 6 ? 'w' : 'b' }) : ''}</b>`,
          ).join('')}</div><span>${t}${theme === t ? ic('CircleCheck') : ''}</span></button>`,
      )
      .join('')}</div>`,
    true,
  );
}
function scenarioDialog() {
  modal(
    'scenario',
    'Starting position',
    '<div class="options">' +
      SCENARIOS.map((s, i) => {
        const off = link.exec === 'hardware' && i !== 0;
        return `<button data-a="scn-${i}" class="option ${i === settings.scenario ? 'active' : ''}" ${off ? 'disabled' : ''}>${esc(s.name)}${i === settings.scenario ? ic('CircleCheck') : ''}</button>`;
      }).join('') +
      '</div>' +
      (link.exec === 'hardware' ? '<small>Hardware starts from the standard position only.</small>' : ''),
  );
}
function options(kind) {
  if(kind==='level'){
    modal(kind,'AI level',[0,1].map(a=>`<h3>${nameOf(a)} · Arm ${a+1}</h3><div class="switch">${['Easy','Medium','Strong','Max'].map(v=>btn('strength-'+a+'-'+v,v,'',settings.levels[a]===v?'active':'')).join('')}</div>`).join('<hr>')+actions(btn('close','Done','Check','btn primary')));return;
  }

}
function historyDialog() {
  if (!match) return;
  const moves = match.history;
  let html = '';
  for (let i = 0; i < moves.length; i += 2)
    html += `<div class="row"><small>${i / 2 + 1}.</small><span>${moves[i].san}</span><span>${moves[i + 1]?.san || '—'}</span></div>`;
  modal(
    'history',
    'Move history',
    '<div class="moves">' + (html || '<p>No moves yet.</p>') + '</div>',
  );
}
function settingsDialog() {
  const lockMode = !!match || !!link.pending;
  const msg = tx.native
    ? 'Connect USB data cable · Start run_adb.sh on the laptop.'
    : tx.available
      ? 'Select the USB adapter paired with the laptop.'
      : 'Web Serial is unavailable. Use desktop Chrome or Edge, or the Android app.';
  const health = (name, v) =>
    `<div class="node"><span>${name}</span><strong class="${v === 'ready' ? 'ok' : ['fault', 'offline'].includes(v) ? 'bad' : v === 'busy' ? 'accent' : 'muted'}">${v}</strong></div>`;
  modal(
    'settings',
    'System settings',
    `${execSwitch()}
 <div class="pair">${btn('rviz','Start RViz + MoveIt','Play','btn compact',lockMode||!readyFor('start_rviz'))}${btn('bridge','Start bridge','Usb','btn compact',lockMode||!readyFor('start_bridge'))}${!lockMode && choiceMode!=='hardware'?btn('scenario','Test positions','Grid2x2','btn compact'):''}</div>
 <div class="serialrow row"><div class="port"><h3>${esc(link.status)}</h3><small>${tx.native ? 'USB · ADB Reverse · 127.0.0.1:8765' : 'Web Serial · 115200 baud · 8N1'}</small></div>
 ${btn('usb', (tx.wanted || tx.active) ? 'Disconnect' : 'Connect', 'Usb', 'btn compact' + (tx.wanted || tx.active ? '' : ' primary'), !tx.available || !!(match && !match.config.serial))}</div>
 <small>${link.online ? (link.mode === 'demo' ? 'Test peer connected · No motor commands' : link.exec === 'hardware' ? 'Hardware · Commands may move both arms' : EXEC_LABEL[link.exec] || 'Waiting for coordinator') : msg}</small>
 <hr><div class="row"><h3>System monitor</h3><small>${link.online ? esc(boardStatus()) : 'Waiting for laptop status'}</small></div>
 <div class="systems">${health(tx.native?'ADB link':'Serial link', link.online ? 'ready' : link.link ? 'busy' : 'offline')}${NODES.map((k) => health(labels[k], link.online ? link.nodes[k] : 'unknown')).join('')}</div>
 <div class="row sensors"><small>Joints · ${link.live ? 'Receiving' : 'No fresh feed'}</small><small>${link.pending ? '#' + link.pending.req.id + ' · ' + esc(link.pending.stage) : 'INNO Chess v0.8.5'}</small></div>
 ${!match && needsSync && settings.serial ? `<div class="row"><small class="bad">${esc(fault)}</small>${btn('sync', 'Check board', 'RefreshCw', 'btn compact', !link.can('sync'))}</div>` : ''}
 <hr><div class="row"><div class="pair">${btn('traffic', 'Live logs', 'Activity', 'btn compact')}${btn('credits', 'Licenses', 'List', 'btn compact')}</div>
 ${wired() && settings.serial && link.link && link.mode ? btn('stop', 'Stop all', 'CircleStop', 'btn danger compact', !link.stopAllowed) : btn('themes', 'Themes', 'Palette', 'btn compact')}${btn('close', 'Done', 'Check', 'btn primary compact')}</div>`,
    true,
  );
}
function trafficDialog() {
  modal(
    'traffic',
    'Workcell live logs',
    `<h3>ROS / Desktop GUI</h3>
    <p>Latest received workcell messages.</p>
    <pre id="workcellLogs">${esc(link.workcellLogs.join('\n') || 'Waiting for workcell logs...')}</pre>
    <hr><h3>Communication protocol</h3>
    <p>Last 40 command frames.</p><pre>${esc(link.log.join('\n\n') || 'No requests yet.')}</pre>${btn('settings', 'Back to settings', 'ArrowLeft', 'btn compact')}`,
    true,
  );
}

function resetSelection() {
  selected = '';
  targets = [];
  bad = '';
  preview = null;
  promotions = [];
}
function schedule() {
  aiAt = performance.now() + 820;
  lastTick = performance.now();
}
let startingAfterRviz=false;
let startingAfterBridge=false;
function start(
  confirmed=false,
  rvizReady=false,
  bridgeReady=false
) {
  if (match || link.pending) return;
  if (choiceMode === 'game') {
    if (localAvailable()) startMatch(false);
    return;
  }
  if (settings.serial && choiceMode === 'hardware' && settings.scenario !== 0) {
    toast('Hardware starts from the standard position only.');
    return;
  }
  if (settings.serial) {
    if(!choiceMode){toast('Choose Game only, Simulation or Hardware');return;}
    if(!link.online){toast('Tap Connect in the top bar first');return;}
    if (
      requested ||
      choiceMode !== link.exec ||
      confirmedSid !== link.sid
    ) {
      toast('Waiting for mode confirmation');
      return;
    }

    if (needsSync) {
      toast('Check the board before continuing');
      return;
    }

    if (
      choiceMode === 'hardware' &&
      link.nodes.mega !== 'ready'
    ) {
      if (bridgeReady || confirmed) {
        toast('Waiting for verified Arduino status. Retry Start Game.');
        return;
      }

      startingAfterBridge = true;

      if (!job('start_bridge')) {
        startingAfterBridge = false;
      }

      return;
    }

    if (
      link.exec !== 'game' &&
      link.mode !== 'demo' &&
      !rvizReady &&
      !confirmed
    ) {
      startingAfterRviz = true;

      if (!job('start_rviz')) {
        startingAfterRviz = false;
      }

      return;
    }

    if (!readyFor('start')) {
      toast(boardStatus());
      return;
    }

    if (
      link.exec !== 'game' &&
      link.mode !== 'demo' &&
      !link.live
    ) {
      toast('Waiting for fresh ROS joint states');
      return;
    }
    if(link.exec!=='game' && !confirmed){
      modal('homeCheck','Are both arms homed?',`<p>${EXEC_LABEL[link.exec]} · J1 125.579 mm · J2 +90° · J3 0°</p><p>${link.exec==='hardware'?'Verify physical HOME, board and gripper clearance. Both arms must be initialized via Set home. No camera verification.':'Check the board. The laptop verifies HOME before play.'} AI turns start after confirmation.</p>`+actions(btn('review','Review arms'),btn('homed','Yes, start game','Play','btn primary')));return;
    }
    job('start', {
      ...(link.exec === 'hardware' ? {confirmed: confirmed === true} : {}),
      levels:settings.levels.map(v=>v.toLowerCase()),
      roles: settings.roles.map((s) => (s === 'You' ? 'human' : 'ai')),
      level: settings.level.toLowerCase(),
      minutes: 0,
      fen: scenarioFen(),
    });
  } else startMatch(false);
}
function startMatch(serial = true) {
  if (restartCompleted) return;
  match = new Match({...settings, serial}, scenarioFen());
  if (!serial) { joints = [home(), home()]; grips = [false, false]; }
  lastConfirmedBoard = serial ? new Chess(match.board.fen()) : null;
  deferred = '';
  anim = null;
  pose = null;
  notice = '';
  resetSelection();
  schedule();
  go('play');
}
function select(sq) {
  if (wired() && !readyFor('move')) return;
  if (!match || match.actor !== 'You' || match.over || match.paused || match.pending) return;
  const g = match.board,
    token = g.get(sq);
  if (preview || promotions.length) return;
  if (selected === sq) {
    resetSelection();
  } else if (token && token.color === g.turn()) {
    resetSelection();
    selected = sq;
    targets = g.moves({ square: sq, verbose: true });
  } else if (selected) {
    const options = targets.filter((m) => m.to === sq);
    bad = '';
    if (!options.length) bad = sq;
    else if (options.length > 1) promotions = options;
    else preview = options[0];
  } else {
    toast('Select a ' + nameOf(match.turn).toLowerCase() + ' piece first.');
    return;
  }
  draw();
}
function begin(uci, actor) {
  if (!match || !legal(match.board, uci)) return;
  if (wired() && !readyFor('move')) return;
  const p = match.stage(uci, actor, ++moveId, performance.now());
  if (!p) return;
  resetSelection();
  if (wired()) {
    if (!job('move', { arm: match.turn + 1, uci, fen: match.board.fen() })) {
      match.pending = null;
      draw();
    }
    return;
  }
  // Offline chess is committed entirely locally, with no robot command.
  p.finished = true;
  match.commit();
  schedule();
  draw();
}
function clearMotion() {
  // ROS_AUTHORITATIVE_POSE
  // Never reset a connected robot pose locally.
  if (wired() && (link.exec === 'sim' || link.exec === 'hardware')) {
    return;
  }

  if (match) match.pending = null;
  anim = null;
  pose = null;
  grips = [false, false];
  joints = [home(), home()];
}
function pause(message = '') {
  if (!match || match.over) return;
  if (match.config.serial) {
    if (link.pending) {
      if (['move','ai'].includes(link.pending.req.op)) { deferred = 'pause'; notice = 'Pause after the current move'; refresh(); }
      return;
    }
    notice = message || 'Waiting for the laptop to pause.';
    resetSelection();
    close();
    if (!job('pause')) {
      lock('Pause unconfirmed. Check the laptop.');
      draw();
    }
    return;
  }
  match.paused = true;
  notice = message;
  clearMotion();
  resetSelection();
  close();
  draw();
}
function finish() {
  deferred = '';
  clearMotion();
  match = null;
  resetSelection();
  go('setup');
}
function exitQuestion() {
  if (!match) return;
  if (wired()) {
    if (link.pending && !['move','ai'].includes(link.pending.req.op)) {
      toast('Wait for the current request.'); return;
    }
    modal(
      'end',
      'End this match?',
      `<p>${link.online ? 'The current move will finish, then the laptop verifies HOME and closes the owned ROS session. The physical board must be restored manually.' : 'Only this screen will close. Inspect the laptop and both arms before playing again.'}</p>` +
        actions(
          btn('close', 'Cancel'),
          btn(
            'finish',
            link.online ? 'End match' : 'Close locally',
            'SquareStop',
            'btn danger',
            link.online && !link.pending && !link.can('end'),
          ),
        ),
    );
    return;
  }
  if (match.over) {
    finish();
    return;
  }
  if (!match.paused) pause('The match is paused.');
  modal(
    'end',
    'End this match?',
    `<p>The current game will be cleared. Any unfinished preview has been cancelled.</p>${actions(btn('close', 'Keep paused'), btn('finish', 'End match', 'SquareStop', 'btn danger'))}`,
  );
}
function tick() {
  const now = performance.now(),
    dt = now - lastTick;
  lastTick = now;
  checkFeed(now);
  if (startingAfterRviz === 'verified' && !match && !link.pending && link.live && readyFor('start')) {
    startingAfterRviz = false; start(false, true); return;
  }
  if (match?.config.serial && deferred && !link.pending && !needsSync && readyFor(deferred)) {
    const op = deferred; deferred = '';
    if (!job(op)) { deferred = op; }
    return;
  }
  if (!match || match.over || match.paused) return;
  const m = match;
  if (m.config.serial) {
    if (link.pending || deferred || !readyFor(m.actor === 'AI' ? 'ai' : 'move') || dialog === 'end' || screen === 'setup') return;
    if (m.actor === 'AI' && now >= aiAt) {
      job('ai', { arm: m.turn + 1, level: settings.levels[m.turn].toLowerCase(), fen: m.board.fen() });
      return;
    }
  } else if (m.actor === 'AI' && now >= aiAt && dialog !== 'end' && !document.hidden) {
    const uci = choose(m.board.fen(), settings.levels[m.turn]);
    if (uci) begin(uci, 'AI');
  }
  
  if (m.over) {
    resetSelection();
    close();
    if (m.config.serial && link.can('pause')) job('pause');
    draw();
    return;
  }
  
}
function back() {
  if ($('splash')) {
    $('splash').remove();
    return;
  }
  if (dialog) {
    close();
    return;
  }
  if (preview || bad || selected) {
    resetSelection();
    draw();
    return;
  }
  if (screen === 'control' || screen === 'live') {
    go(match ? 'play' : 'setup');
    return;
  }
  if (match) {
    if (match.paused || match.over) exitQuestion();
    else pause();
    return;
  }
  if (wired() && link.pending) {
    stopAll();
    return;
  }
  if (window.Tablet) window.Tablet.leave();
}
window.appBack = back;
function action(cmd) {
  const [kind, x, y] = cmd.split('-');
  if (serialAction(kind, x, y)) return;
  switch (kind) {
    case 'close':
      close();
      break;
    case 'brand':
    case 'match':
      go(match ? 'play' : 'setup');
      break;
    case 'control':
      go('control');
      break;
    case 'live':
      boardOnly = false;
      go('live');
      break;
    case 'inspect':
      if (!match && wired()) {
        boardOnly = !boardOnly;
        draw();
      }
      break;
    case 'settings':
      settingsDialog();
      break;
    case 'serialSetup':
      if (!match && !link.pending) {
        settings.serial = true;
        plan = null;
        jogMotion = null;
        draw();
        settingsDialog();
      }
      break;
    case 'credits':
      modal('credits', 'Open source licenses', '<pre>' + esc(window.LICENSES) + '</pre>', true);
      break;
    case 'themes':
      themesDialog();
      break;
    case 'theme':
      if (themes.includes(x)) {
        theme = x;
        remember('theme', x);
        close();
        draw();
      }
      break;
    case 'scenario':
      if (!match && !link.pending) scenarioDialog();
      break;
    case 'scn': {
      const i = Number(x);
      if (!match && !link.pending && SCENARIOS[i] && !(link.exec === 'hardware' && i !== 0)) {
        settings.scenario = i;
        close();
        draw();
      }
      break;
    }
    case 'tset':
      if (x === 'piece' && PIECE_CHOICES.includes(y)) test.piece = y;
      else if (['z', 'strict', 'home', 'gripper'].includes(x)) test[x] = y === 'true';
      else if (x === 'ik' && ['raw', 'cal'].includes(y)) test.ik = y;
      plan = jplan = null;
      testDialog();
      break;
    case 'jd': {
      const lim = x === 'j2' ? 145 : 155;
      const d = (y[0] === 'p' ? 1 : -1) * Number(y.slice(1));
      if (['j2', 'j3'].includes(x) && Number.isFinite(d)) {
        test[x] = Math.max(-lim, Math.min(lim, test[x] + d));
        jplan = null;
        jointDialog();
      }
      break;
    }
    case 'xmode':
      if (!match && !link.pending && EXEC_LABEL[x] && !restartCompleted && (x !== 'game' || localAvailable())){
        startingAfterRviz=startingAfterBridge=false;
        choiceMode=x;confirmedSid='';plan=jplan=null;
        if(x==='game'){receivedPose=false; lastConfirmedBoard=null;}
        if(x==='hardware'){
          settings.scenario=0;
          armTests.forEach(t => { t.ik='cal'; });
        }
        applyMode();refresh();
      }
      break;
    case 'verified': close();if(link.fresh) job('sync',{fen:match?match.board.fen():link.board.fen});break;
    case 'review': close();go('control');break;
    case 'homed': close();start(true);break;

    case 'restart':
      restartGame();
      break;

    case 'endRecoveredGame':
      if (!restartCompleted) break;

      restartCompleted = false;

      match = null;
      choiceMode = '';
      confirmedSid = '';
      requested = '';
      needsSync = false;

      fault = '';
      notice = '';

      plan = jplan = null;
      anim = pose = null;

      startingAfterRviz = false;
      startingAfterBridge = false;

      resetSelection();
      close();

      screen = 'setup';

      latest = 'Game ended. Select mode for a new game.';

      toast(latest);
      refresh();
      break;

    case 'restartConfirmed':
      close();

      if (readyFor('restart')) {
        job('restart', { confirmed: true });
      } else {
        toast('Restart is no longer available.');
      }

      break;
    case 'probe': test.home=true;plan=null;chooseSquare();break;
    case 'rviz': if(!match)job('start_rviz');break;
    case 'bridge': if(!match)job('start_bridge');break;
    case 'role':
      if (!match && !link.pending) {
        settings.roles[Number(x)] = y;
        draw();
      }
      break;
    case 'level':
      if (!link.pending) options(kind);break;
    case 'strength': settings.levels[+x]=y;settings.level=settings.levels[0];draw();options('level');
      break;
    case 'set':
      if (x === 'level') settings.level = y;
      close();
      draw();
      break;
    case 'start':
      start();
      break;
    case 'sq':
      select(x);
      break;
    case 'retry':
      bad = '';
      draw();
      break;
    case 'cancel':
      resetSelection();
      draw();
      break;
    case 'promote':
      preview = promotions.find((t) => t.promotion === x);
      promotions = [];
      draw();
      break;
    case 'confirm':
      if (preview) begin(preview.lan, 'You');
      break;
    case 'uci':
      if(match?.actor==='You' && (!wired() || readyFor('move'))) modal('uci','Enter a move',`<input id="uciInput" placeholder="e2e4 or a7a8q" maxlength="5" autocomplete="off" spellcheck="false">`+actions(btn('close','Cancel'),btn('parse','Preview','Check','btn primary')));
      break;
    case 'parse':{
      const value=$('uciInput')?.value.trim().toLowerCase();
      const move=match && legal(match.board,value);
      if(!move){toast('Illegal move · Check the turn and squares');break;}
      close();resetSelection();selected=move.from;preview=move;draw();break;
    }
    case 'history':
      historyDialog();
      break;
    case 'pause':
      pause();
      break;
    case 'stop':
      if (wired()) {
        stopAll();
        break;
      }

      if (match) pause('Motion stopped. The unfinished move was discarded.');
      else {
        jogMotion = null;
        toast('Simulation stopped. Joint position held.');
      }
      break;
    case 'resume':
      if (match) {
        match.paused = false;
        notice = '';
        schedule();
        draw();
      }
      break;
    case 'end':
      exitQuestion();
      break;
    case 'finish':
      if (wired() && link.online) {
        close();
        if (link.pending && ['move','ai'].includes(link.pending.req.op)) { deferred='end'; refresh(); }
        else job('end');
      } else {
        if (wired()) lock('Previous match closed offline. Verify the starting board.');
        finish();
      }
      break;
    case 'arm':
      plan = null;
      jplan = null;
      square = '';
      latest = '';
      jogMotion = null;
      if (![0, 1].includes(Number(x))) break;
      arm = Number(x);
      test = armTests[arm];
      draw();
      break;
    case 'top':
    case 'in':
    case 'out':
    case 'reset':
      twin?.view(kind);
      break;
    case 'connect':
      if (match && !match.config.serial) { toast('End the local match before connecting.'); break; }
      if(tx.active || tx.wanted || !tx.available) settingsDialog();
      else tx.connect();
      break;
    case 'usb':
      if (tx.active || tx.wanted) {
        if (wired() && (link.pending || (match && !match.over && !match.paused))) {
          stopAll();
          toast('Check the stop confirmation before disconnecting.');
        } else tx.close();
      } else {
        if (!match) settings.serial = true;
        tx.connect();
      }
      break;
    case 'traffic':
      trafficDialog();
      break;
  }
}
for (const evt of ['pointerdown', 'touchstart']) {
  $('root').addEventListener(
    evt,
    () => {
      lastTouch = performance.now();
    },
    { passive: true, capture: true },
  );
}
$('root').addEventListener('click', (e) => {
  lastTouch = performance.now();
  if (e.target.classList.contains('overlay')) {
    close();
    return;
  }
  const b = e.target.closest('[data-a]');
  if (!b || b.disabled || (dialog && !b.closest('.dialog'))) return;
  tick();
  if (!b.isConnected) return;
  action(b.dataset.a);
});
addEventListener('keydown', (e) => {
  if (e.key === 'Escape') back();
});
window.sleepApp = () => {
  if (wired() && link.pending && !['pause','stop'].includes(link.pending.req.op)) {
    if (link.stopAllowed) stopAll();
  }
  else if (match && !match.paused && !match.over) pause('App moved to the background.');
};
document.addEventListener('visibilitychange', () => {
  if (document.hidden) window.sleepApp();
});
const SPLASH_DURATION_MS = 5000;
const splash = $('splash');
splash.onclick = () => splash.remove();
window.addEventListener(
  'load',
  () => {
    if (splash.isConnected) setTimeout(() => splash.remove(), SPLASH_DURATION_MS);
  },
  { once: true },
);
draw();
setInterval(tick, 32);
