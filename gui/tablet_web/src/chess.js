import { Chess } from 'chess.js';
export const legal = (game, uci) =>
  typeof uci === 'string' && /^[a-h][1-8][a-h][1-8][qrbn]?$/.test(uci)
    ? game.moves({ square: uci.slice(0, 2), verbose: true }).find((m) => m.lan === uci)
    : undefined;
export const side = (c) => (c === 'w' ? 'White' : 'Black');
export const idx = (c) => (c === 'w' ? 0 : 1);
export function result(game) {
  if (game.isCheckmate()) return (game.turn() === 'w' ? 'Black' : 'White') + ' wins by checkmate';
  if (game.isStalemate()) return 'Draw by stalemate';
  if (game.isInsufficientMaterial()) return 'Draw · Insufficient material';
  if (game.isThreefoldRepetition()) return 'Draw · Threefold repetition';
  if (game.isDrawByFiftyMoves()) return 'Draw · Fifty-move rule';
  return '';
}
// Bounded offline engine. Only this disposable search board uses chess.js 1.2's
// low-level move API. The match accepts the result through the public legal list.
const value = { p: 100, n: 320, b: 330, r: 500, q: 920, k: 0 };
function score(g) {
  let s = 0;
  for (let j = 0; j < 120; j++) {
    if ((j & 8) !== 0) {
      j += 7;
      continue;
    }
    const p = g._board[j];
    if (!p) continue;
    const f = j % 16,
      r = Math.floor(j / 16),
      ctr = 7 - Math.abs(3.5 - f) - Math.abs(3.5 - r);
    const gain =
      p.type === 'p'
        ? (p.color === 'w' ? 6 - r : r - 1) * 7 + ctr * 3
        : p.type === 'n'
          ? ctr * 8
          : p.type === 'b'
            ? ctr * 4
            : p.type === 'k'
              ? -ctr * 4
              : ctr;
    s += (p.color === 'w' ? 1 : -1) * (value[p.type] + gain);
  }
  return g.turn() === 'w' ? s : -s;
}
function order(m) {
  return (m.captured ? value[m.captured] * 8 - value[m.piece] : 0) + (value[m.promotion] || 0);
}
export function choose(fen, level = 'Medium', random = Math.random) {
  const g = new Chess(fen),
    moves = g._moves();
  if (!moves.length || g.isGameOver()) return null;
  const deadline = Date.now() + (level === 'Hard' ? 285 : 110);
  let nodes = 0,
    cut = false;
  function search(d, alpha, beta) {
    if ((++nodes & 127) === 0 && Date.now() > deadline) cut = true;
    if (cut) return 0;
    if (d === 0 && !g.inCheck()) return score(g);
    const list = g._moves();
    if (list.length === 0) return g.inCheck() ? -100000 - d : 0;
    if (d === 0) return score(g) - 40;
    list.sort((a, b) => order(b) - order(a));
    let best = -Infinity;
    for (const m of list) {
      g._makeMove(m);
      const s = -search(d - 1, -beta, -alpha);
      g._undoMove();
      if (cut) return 0;
      best = Math.max(best, s);
      alpha = Math.max(alpha, best);
      if (alpha >= beta) break;
    }
    return best;
  }
  const depth = level === 'Easy' ? 1 : level === 'Medium' ? 2 : 3;
  let chosen = moves[0];
  for (let d = 1; d <= depth; d++) {
    let best = -Infinity,
      winner = chosen;
    for (const m of moves) {
      g._makeMove(m);
      const s = -search(d - 1, -Infinity, Infinity) + random() * (d === 1 && depth === 1 ? 90 : 10);
      g._undoMove();
      if (cut) break;
      if (s > best) {
        best = s;
        winner = m;
      }
    }
    if (cut) break;
    chosen = winner;
  }
  const sq = (i) => 'abcdefgh'[i % 16] + (8 - (i >> 4));
  return sq(chosen.from) + sq(chosen.to) + (chosen.promotion || '');
}
export class Match {
  constructor(config, initial) {
    this.config = {
      roles: config.roles.slice(),
      level: config.level,
      minutes: config.minutes,
      serial: !!config.serial,
    };
    this.board = new Chess(initial);
    this.clocks = [0, 0].map(() => this.config.minutes * 60000);
    this.over = result(this.board);
    this.paused = false;
    this.pending = null;
    this.history = [];
  }
  get turn() {
    return idx(this.board.turn());
  }
  get actor() {
    return this.config.roles[this.turn];
  }
  tick(ms) {
    if (this.paused || this.over || this.pending || !this.config.minutes) return;
    this.clocks[this.turn] = Math.max(0, this.clocks[this.turn] - Math.max(0, ms));
    if (!this.clocks[this.turn]) this.over = (this.turn ? 'White' : 'Black') + ' wins on time';
  }
  stage(uci, actor, id, now) {
    if (this.paused || this.over || this.pending || this.actor !== actor) return null;
    const m = legal(this.board, uci);
    if (!m) return null;
    this.pending = { id: String(id), m, started: now, finished: false };
    return this.pending;
  }
  commit() {
    const p = this.pending;
    if (!p || !p.finished || this.paused || this.over) return false;
    if (this.board.fen() !== p.m.before || !legal(this.board, p.m.lan)) return false;
    const applied = this.board.move({ from: p.m.from, to: p.m.to, promotion: p.m.promotion });
    this.history.push(applied);
    this.pending = null;
    this.over = result(this.board);
    return true;
  }
}
