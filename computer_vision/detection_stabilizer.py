"""Associate pixel-space detections and stabilize chess piece labels over time."""

from collections import deque, defaultdict
from dataclasses import dataclass, field
import numpy as np

NAMES = [
    "white-pawn", "white-rook",
    "white-knight", "white-bishop",
    "white-queen", "white-king",
    "black-pawn", "black-rook",
    "black-knight", "black-bishop",
    "black-queen", "black-king"
]

HISTORY = 25
MIN_HITS = 8
MAX_MISSES = 8

BOX_ALPHA = 0.12
BOX_DEADBAND = 3.0

MIN_CLASS_VOTE = 0.48
SWITCH_MARGIN = 0.12

LIMITS = {
    "pawn": 8,
    "king": 1,
    "queen": 9,
    "rook": 10,
    "bishop": 10,
    "knight": 10,
}


def iou(a, b):
    x1 = max(a[0], b[0])
    y1 = max(a[1], b[1])
    x2 = min(a[2], b[2])
    y2 = min(a[3], b[3])

    intersection = max(0, x2-x1) * max(0, y2-y1)

    area_a = max(0, a[2]-a[0]) * max(0, a[3]-a[1])
    area_b = max(0, b[2]-b[0]) * max(0, b[3]-b[1])

    return intersection / max(
        area_a + area_b - intersection, 1e-6
    )


def center(box):
    return np.array([
        (box[0] + box[2]) / 2,
        (box[1] + box[3]) / 2
    ])


def match_score(a, b):
    overlap = iou(a, b)
    distance = np.linalg.norm(center(a) - center(b))

    wa = max(1, a[2]-a[0])
    ha = max(1, a[3]-a[1])
    wb = max(1, b[2]-b[0])
    hb = max(1, b[3]-b[1])

    scale = max(wa, ha, wb, hb)

    normalized_distance = distance / scale

    # Reject detections too far from the old position.
    if overlap < 0.08 and normalized_distance > 0.35:
        return -1.0

    return (
        0.65 * overlap
        + 0.35 * max(0, 1-normalized_distance)
    )


@dataclass
class Track:
    id: int
    box: np.ndarray

    history: deque = field(
        default_factory=lambda: deque(maxlen=HISTORY)
    )

    hits: int = 0
    misses: int = 0

    label: str = "unknown"
    confidence: float = 0.0

    last_raw_confidence: float = 0.0

    def update(self, box, label, confidence):
        box = np.asarray(box, dtype=float)

        difference = box - self.box

        # Ignore small bounding-box jitter.
        difference[
            np.abs(difference) < BOX_DEADBAND
        ] = 0

        self.box += BOX_ALPHA * difference

        self.history.append(
            (label, float(confidence))
        )

        self.last_raw_confidence = float(confidence)

        self.hits += 1
        self.misses = 0

    def scores(self):
        scores = defaultdict(float)

        for name, conf in self.history:
            scores[name] += conf

        total = sum(scores.values())

        if total <= 0:
            return {}

        return {
            name: value / total
            for name, value in scores.items()
        }


class ChessStabilizer:
    def __init__(self):
        self.tracks = []
        self.next_id = 1

    def update(self, detections):
        # Remove duplicate raw boxes of the same physical object.
        filtered = []

        for box, name, conf in sorted(
            detections,
            key=lambda d: d[2],
            reverse=True
        ):
            box = np.asarray(box, dtype=float)

            if any(
                iou(box, old_box) > 0.55
                for old_box, _, _ in filtered
            ):
                continue

            filtered.append((box, name, conf))

        candidates = []

        for ti, track in enumerate(self.tracks):
            for di, (box, name, conf) in enumerate(filtered):
                score = match_score(track.box, box)

                if score >= 0.25:
                    candidates.append((score, ti, di))

        candidates.sort(reverse=True)

        used_tracks = set()
        used_detections = set()

        for score, ti, di in candidates:
            if ti in used_tracks or di in used_detections:
                continue

            box, name, conf = filtered[di]

            self.tracks[ti].update(
                box, name, conf
            )

            used_tracks.add(ti)
            used_detections.add(di)

        for ti, track in enumerate(self.tracks):
            if ti not in used_tracks:
                track.misses += 1

        for di, (box, name, conf) in enumerate(filtered):
            if di in used_detections:
                continue

            track = Track(
                id=self.next_id,
                box=box.copy()
            )

            track.update(box, name, conf)

            self.tracks.append(track)
            self.next_id += 1

        self.tracks = [
            t for t in self.tracks
            if t.misses <= MAX_MISSES
        ]

        self.assign_classes()

        return [
            t for t in self.tracks
            if t.hits >= MIN_HITS
            and t.misses == 0
        ]

    def assign_classes(self):
        eligible = [
            t for t in self.tracks
            if t.hits >= MIN_HITS
            and t.misses == 0
        ]

        candidates = []

        for track in eligible:
            for name, score in track.scores().items():
                if name not in NAMES:
                    continue

                adjusted = score

                if name == track.label:
                    adjusted += SWITCH_MARGIN

                candidates.append(
                    (adjusted, track.id, name, score)
                )

        candidates.sort(reverse=True)

        assigned = {}
        counts = defaultdict(int)
        totals = defaultdict(int)

        for adjusted, track_id, name, score in candidates:
            if track_id in assigned:
                continue

            if score < MIN_CLASS_VOTE:
                continue

            color, piece = name.split("-", 1)

            if counts[name] >= LIMITS[piece]:
                continue

            if totals[color] >= 16:
                continue

            assigned[track_id] = (name, score)
            counts[name] += 1
            totals[color] += 1

        for track in eligible:
            if track.id in assigned:
                track.label, track.confidence = assigned[track.id]
            else:
                track.label = "unknown"
                track.confidence = 0.0

    def summary(self):
        counts = defaultdict(int)

        for track in self.tracks:
            if (
                track.hits >= MIN_HITS
                and track.misses == 0
                and track.label != "unknown"
            ):
                counts[track.label] += 1

        return dict(counts)
