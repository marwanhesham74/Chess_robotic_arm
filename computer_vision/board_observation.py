"""Inspect a recorded image and optionally estimate the observed placement."""

import argparse
from pathlib import Path

import chess
import cv2
import numpy as np
import supervision as sv

from .model_inference import MODEL_PATH, class_name, filter_detections, load_model, predict

SYM = {"pawn": "p", "rook": "r", "knight": "n", "bishop": "b", "queen": "q", "king": "k"}


def pick_corners(img_bgr):
    win = "click: a1, h1, h8, a8 (q to quit)"
    scale = min(1.0, 1100 / img_bgr.shape[1])
    show = cv2.resize(img_bgr, None, fx=scale, fy=scale)
    pts = []

    def cb(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((x / scale, y / scale))
            cv2.circle(show, (x, y), 6, (0, 0, 255), -1)
            cv2.putText(show, ["a1", "h1", "h8", "a8"][len(pts) - 1], (x + 8, y - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    cv2.namedWindow(win)
    cv2.setMouseCallback(win, cb)
    while len(pts) < 4:
        cv2.imshow(win, show)
        if cv2.waitKey(20) & 0xFF == ord("q"):
            break
    cv2.destroyAllWindows()
    return np.array(pts, dtype=np.float32) if len(pts) == 4 else None


def estimate_board(model, det, corners) -> chess.Board:
    """Project bottom-center anchors from image pixels to board squares.

    The four ordered image corners are a1, h1, h8 and a8. The
    returned board encodes piece placement only.
    """
    dst = np.array([[0, 800], [800, 800], [800, 0], [0, 0]], dtype=np.float32)
    homography = cv2.getPerspectiveTransform(corners, dst)
    best = {}
    for (x1, y1, x2, y2), cid, conf in zip(det.xyxy, det.class_id, det.confidence):
        anchor = np.array([[[(x1 + x2) / 2, y2 - 0.08 * (y2 - y1)]]], dtype=np.float32)
        board_x, board_y = cv2.perspectiveTransform(anchor, homography)[0, 0]
        f, r = int(board_x // 100), 7 - int(board_y // 100)
        if not (0 <= f < 8 and 0 <= r < 8):
            continue
        name = class_name(model, int(cid))
        if "-" not in name:
            continue
        color, kind = name.split("-")
        sq = chess.square(f, r)
        if sq not in best or conf > best[sq][1]:
            best[sq] = (chess.Piece.from_symbol(SYM[kind].upper() if color == "white" else SYM[kind]), conf)
    board = chess.Board(None)
    for sq, (p, _) in best.items():
        board.set_piece_at(sq, p)
    return board


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image", type=Path)
    ap.add_argument("--checkpoint", type=Path, default=MODEL_PATH)
    ap.add_argument("--output", type=Path, default=Path("out.jpg"))
    ap.add_argument("--thr", type=float, default=0.5)
    ap.add_argument("--size", type=int, default=576)
    ap.add_argument("--fen", action="store_true")
    a = ap.parse_args()

    bgr = cv2.imread(str(a.image))
    if bgr is None:
        ap.error(f"Cannot read image: {a.image}")
    model = load_model(a.checkpoint)
    print("classes:", getattr(model, "class_names", "n/a"))
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    det = filter_detections(predict(model, rgb, a.thr, shape=(a.size, a.size)))

    labels = [f"{class_name(model, int(c))} {s:.2f}" for c, s in zip(det.class_id, det.confidence)]
    out = sv.BoxAnnotator().annotate(bgr.copy(), det)
    out = sv.LabelAnnotator(text_scale=0.5).annotate(out, det, labels=labels)
    if not cv2.imwrite(str(a.output), out):
        ap.error(f"Could not write output: {a.output}")
    print(f"{len(det)} detections -> {a.output}")

    if a.fen:
        corners = pick_corners(bgr)
        if corners is not None:
            b = estimate_board(model, det, corners)
            print("FEN:", b.board_fen())
            print(b)


if __name__ == "__main__":
    main()
