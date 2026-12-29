"""Render the detection inspector and manage interactive track selection."""

import cv2
import numpy as np


WINDOW = "Chess Vision Inspector"

CAM_W = 960
CAM_H = 720
PANEL_W = 460

selected_id = None
clickable_boxes = []
last_tracks = []


def mouse_callback(event, x, y, flags, userdata):
    global selected_id

    if event != cv2.EVENT_LBUTTONDOWN:
        return

    # Camera bounding boxes.
    if x < CAM_W:
        matches = []

        for track_id, box in clickable_boxes:
            x1, y1, x2, y2 = box

            if x1 <= x <= x2 and y1 <= y <= y2:
                area = max(1, (x2-x1)*(y2-y1))
                matches.append((area, track_id))

        if matches:
            # Select smallest containing box.
            selected_id = min(matches)[1]
        else:
            selected_id = None

    # Sidebar rows.
    elif 70 <= y:
        index = (y - 70) // 27

        if 0 <= index < len(last_tracks):
            selected_id = last_tracks[index].id


def put_text(img, text, x, y, scale=0.48,
             color=(230, 230, 230), thickness=1):
    cv2.putText(
        img, str(text), (int(x), int(y)),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale, color, thickness, cv2.LINE_AA
    )


def piece_color(name):
    if name == "unknown":
        return (150, 150, 150)

    if name.startswith("white"):
        return (70, 230, 100)

    return (0, 170, 255)


def draw_camera(frame, tracks, fps, inference_ms):
    global clickable_boxes

    h, w = frame.shape[:2]

    output = cv2.resize(frame, (CAM_W, CAM_H))

    sx = CAM_W / w
    sy = CAM_H / h

    clickable_boxes = []

    for track in tracks:
        x1, y1, x2, y2 = track.box

        x1 = int(np.clip(x1 * sx, 0, CAM_W - 1))
        x2 = int(np.clip(x2 * sx, 0, CAM_W - 1))
        y1 = int(np.clip(y1 * sy, 0, CAM_H - 1))
        y2 = int(np.clip(y2 * sy, 0, CAM_H - 1))

        if x2 <= x1 or y2 <= y1:
            continue

        color = piece_color(track.label)

        is_selected = track.id == selected_id

        thickness = 4 if is_selected else 2

        if is_selected:
            cv2.rectangle(
                output,
                (max(0, x1-4), max(0, y1-4)),
                (min(CAM_W-1, x2+4),
                 min(CAM_H-1, y2+4)),
                (255, 255, 255),
                2
            )

        cv2.rectangle(
            output,
            (x1, y1),
            (x2, y2),
            color,
            thickness
        )

        # Only show track ID on the image.
        tag = f"#{track.id}"

        tag_width = max(43, 13 * len(tag))

        cv2.rectangle(
            output,
            (x1, max(0, y1-24)),
            (min(CAM_W-1, x1+tag_width), y1),
            color,
            -1
        )

        put_text(
            output,
            tag,
            x1+4,
            max(15, y1-7),
            0.47,
            (0, 0, 0),
            2
        )

        clickable_boxes.append(
            (track.id, (x1, y1, x2, y2))
        )

    # Top status bar.
    cv2.rectangle(
        output, (0, 0), (CAM_W, 38),
        (22, 25, 30), -1
    )

    put_text(
        output,
        f"CHESS VISION   FPS {fps:.1f}"
        f"   INFERENCE {inference_ms:.0f} ms"
        f"   VISIBLE {len(tracks)}",
        12, 25, 0.57,
        (90, 240, 180), 1
    )

    return output


def draw_panel(tracks, gamma, clahe_enabled):
    panel = np.full(
        (CAM_H, PANEL_W, 3),
        (30, 33, 40),
        dtype=np.uint8
    )

    put_text(
        panel, "PIECE INSPECTOR",
        16, 32, 0.75,
        (90, 240, 180), 2
    )

    put_text(
        panel,
        "ID     CLASS                 VOTE",
        16, 61, 0.48,
        (175, 180, 190)
    )

    # Show tracks in fixed ID order.
    visible = sorted(tracks, key=lambda t: t.id)

    for i, track in enumerate(visible[:21]):
        y = 70 + i * 27

        if track.id == selected_id:
            cv2.rectangle(
                panel,
                (5, y-1),
                (PANEL_W-5, y+25),
                (65, 70, 82),
                -1
            )

        color = piece_color(track.label)

        put_text(
            panel, f"#{track.id}",
            16, y+18, 0.46, color
        )

        put_text(
            panel, track.label[:19],
            85, y+18, 0.46, color
        )

        put_text(
            panel,
            f"{track.confidence:.2f}",
            320, y+18, 0.46,
            (220, 220, 220)
        )

    # Selected piece details at bottom.
    detail_y = CAM_H - 125

    cv2.rectangle(
        panel,
        (8, detail_y),
        (PANEL_W-8, CAM_H-9),
        (43, 47, 57),
        -1
    )

    chosen = next(
        (t for t in tracks if t.id == selected_id),
        None
    )

    if chosen is not None:
        put_text(
            panel,
            f"SELECTED: #{chosen.id}  {chosen.label}",
            18, detail_y+25, 0.51,
            piece_color(chosen.label)
        )

        put_text(
            panel,
            f"Temporal vote: {chosen.confidence:.3f}",
            18, detail_y+51, 0.46
        )

        put_text(
            panel,
            f"Raw confidence: {chosen.last_raw_confidence:.3f} | Hits: {chosen.hits}",
            18, detail_y+75, 0.46
        )
    else:
        put_text(
            panel,
            "Click a box to inspect a piece",
            18, detail_y+30, 0.48
        )

    put_text(
        panel,
        f"Gamma {gamma:.1f} | CLAHE "
        f"{'ON' if clahe_enabled else 'OFF'}",
        18, CAM_H-17, 0.40,
        (180, 190, 200)
    )

    return panel


