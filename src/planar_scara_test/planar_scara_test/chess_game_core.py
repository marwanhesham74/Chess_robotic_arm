from dataclasses import dataclass

from chess_brain_handover.core import (
    chess,
    StockfishPlayer,
    describe_move
)


@dataclass(frozen=True)
class MotionStep:
    target: str
    piece: str = None
    operation: str = "travel"


class ChessGame:

    def __init__(self):
        self.board = chess.Board()
        self.players = {}
        self.pending = None
        self.history = []
        self.mode = None
        self.failed = False
        self.bin_counts = {"robot1": 0, "robot2": 0}
        self.human_color = chess.WHITE

    def start(self, mode, white="easy", black="easy", human_color=chess.WHITE, fen=None):
        self.close()

        self.board = chess.Board(fen) if fen else chess.Board()
        if not self.board.is_valid():
            raise ValueError("Invalid starting position")
        self.human_color = human_color
        self.bin_counts = {"robot1": 0, "robot2": 0}
        self.pending = None
        self.history = []
        self.failed = False
        self.mode = mode

        try:
            if mode not in (
                "human_vs_human",
                "human_vs_ai",
                "ai_vs_ai"
            ):
                raise ValueError("Invalid game mode")

            if mode != "human_vs_human":

                if mode == "ai_vs_ai" or human_color != chess.WHITE:
                    self.players[chess.WHITE] = StockfishPlayer(white)

                if mode == "ai_vs_ai" or human_color != chess.BLACK:
                    self.players[chess.BLACK] = StockfishPlayer(black)

        except Exception:
            self.close()
            raise

    def robot(self):
        return "robot1" if self.board.turn else "robot2"

    def side(self):
        return "white" if self.board.turn else "black"

    def human_turn(self):
        return (
            self.mode == "human_vs_human"
            or (
                self.mode == "human_vs_ai"
                and self.board.turn == self.human_color
            )
        )

    def legal_moves(self):
        return [move.uci() for move in self.board.legal_moves]

    def prepare(self, uci=None):

        if self.failed:
            raise RuntimeError("Game blocked after motion failure")

        if self.pending is not None:
            raise RuntimeError("Previous move is still pending")

        if self.board.is_game_over(claim_draw=True):
            raise RuntimeError("Game finished")

        if uci is None:
            if self.human_turn():
                raise RuntimeError("Waiting for human move")

            player = self.players[self.board.turn]
            move, score, elapsed = player.choose_move(
                self.board.copy(stack=True)
            )

        else:
            if not self.human_turn():
                raise RuntimeError("Not the human turn")

            move = chess.Move.from_uci(uci)
            score = None
            elapsed = None

        if move not in self.board.legal_moves:
            raise ValueError("Illegal chess move")

        plan = describe_move(
            self.board,
            move,
            score=score,
            think_ms=elapsed
        )

        self.pending = plan
        return plan

    def motion_sequence(self):
        """Translate ordered Brain actions, including en passant and castling."""
        if self.pending is None:
            raise RuntimeError("No pending move")

        sequence = []
        occupants = self.board.piece_map()
        slot = self.bin_counts[self.robot()]

        def remove(square, operation):
            nonlocal slot
            piece = occupants.pop(chess.parse_square(square), None)
            if piece is None:
                raise RuntimeError("Missing piece at " + square)
            sequence.extend([
                MotionStep(square, piece.symbol(), operation),
                MotionStep(f"bin:{slot}", piece.symbol(), "drop")
            ])
            slot += 1

        for action in self.pending.actions:
            if action.kind == "remove":
                remove(action.source, "capture")
            elif action.kind == "move":
                source = chess.parse_square(action.source)
                target = chess.parse_square(action.target)
                piece = occupants.pop(source, None)
                if piece is None or target in occupants:
                    raise RuntimeError("Invalid transfer: " + action.source + " -> " + action.target)
                sequence.extend([
                    MotionStep(action.source, piece.symbol(), "pick"),
                    MotionStep(action.target, piece.symbol(), "place")
                ])
                occupants[target] = piece
            elif action.kind == "promote":
                remove(action.target, "promotion_remove")
                sequence.append(MotionStep(action.target, action.piece, "operator"))
            else:
                raise RuntimeError("Unsupported action: " + action.kind)

        sequence.append(MotionStep("home"))
        return sequence

    def commit(self):

        if self.failed or self.pending is None:
            raise RuntimeError("No valid pending move")

        plan = self.pending

        if self.board.fen() != plan.before_fen:
            raise RuntimeError("Board state mismatch")

        used_slots = sum(step.operation == "drop" for step in self.motion_sequence())
        self.board.push_uci(plan.uci)
        self.bin_counts["robot1" if plan.side == "white" else "robot2"] += used_slots

        record = {
            "robot": "robot1" if plan.side == "white" else "robot2",
            "side": plan.side,
            "piece": plan.piece,
            "uci": plan.uci,
            "san": plan.san,
            "from": plan.from_sq,
            "to": plan.to_sq,
            "verification": "virtual_xy_only"
        }

        self.history.append(record)
        self.pending = None

        return record

    def fail(self):
        self.failed = True

    def close(self):
        for player in self.players.values():
            player.close()

        self.players.clear()
