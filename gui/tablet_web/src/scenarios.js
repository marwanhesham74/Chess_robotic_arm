// Same starting positions as legacy_scenarios.py on the laptop (the laptop validates the FEN).
export const SCENARIOS = [
  ['Reset position', 'rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1'],
  ['After c4 e5: g1f3', 'rnbqkbnr/pppp1ppp/8/4p3/2P5/8/PP1PPPPP/RNBQKBNR w KQkq - 0 2'],
  ['Capture e4d5', 'rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2'],
  ['Castling e1g1', 'r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1'],
  ['En passant e5d6', '4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 1'],
  ['Promotion a7a8q', '4k3/P7/8/8/8/8/8/4K3 w - - 0 1'],
].map(([name, fen]) => ({ name, fen }));
export const PIECE_CHOICES = ['hover', 'pawn', 'knight', 'bishop', 'rook', 'queen', 'king'];
