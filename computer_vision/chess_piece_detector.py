"""Run the Kinect chess piece inspector without ROS or motor control."""

import argparse
import time
from pathlib import Path

import cv2

from . import visualization
from .detection_stabilizer import ChessStabilizer
from .model_inference import MODEL_PATH, class_name, filter_detections, load_model, predict
from .preprocessing import enhance


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("--checkpoint", type=Path, default=MODEL_PATH)
    parser.add_argument("--thr", type=float, default=0.35)
    parser.add_argument("--size", type=int, default=576)
    parser.add_argument("--gamma", type=float, default=1.0)
    parser.add_argument("--clahe", type=float, default=1.5)

    # Compatibility with old commands.
    parser.add_argument("--boxes", action="store_true")
    parser.add_argument("--debug", action="store_true")

    args = parser.parse_args()

    import torch

    from . import camera_interface as camera

    print("CUDA:", torch.cuda.is_available())
    print("Loading model:", args.checkpoint)

    model = load_model(args.checkpoint)

    print("Model loaded successfully")

    stabilizer = ChessStabilizer()

    gamma = args.gamma
    clahe_enabled = False

    clahe = cv2.createCLAHE(
        clipLimit=max(0.1, args.clahe),
        tileGridSize=(8, 8)
    )

    cv2.namedWindow(
        visualization.WINDOW,
        cv2.WINDOW_NORMAL
    )

    cv2.setMouseCallback(
        visualization.WINDOW,
        visualization.mouse_callback
    )

    print("Q: Quit")
    print("S: Save screenshot")
    print("+/-: Brightness")
    print("C: Toggle CLAHE")
    print("Click a piece to inspect it")

    try:
        while True:
            start = time.perf_counter()

            result = camera.sync_get_video()

            if result is None or result[0] is None:
                print("Cannot read Kinect frame")
                break

            rgb, _timestamp = result

            frame = cv2.cvtColor(
                rgb,
                cv2.COLOR_RGB2BGR
            )

            frame = enhance(
                frame,
                gamma,
                clahe_enabled,
                clahe
            )

            inference_start = time.perf_counter()

            enhanced_rgb = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2RGB
            )

            det = predict(
                model, enhanced_rgb, args.thr,
                shape=(args.size, args.size)
            )

            if torch.cuda.is_available():
                torch.cuda.synchronize()

            inference_ms = (
                time.perf_counter() - inference_start
            ) * 1000

            det = filter_detections(det)

            raw = []

            for box, cid, conf in zip(
                det.xyxy,
                det.class_id,
                det.confidence
            ):
                raw.append((
                    box,
                    class_name(model, int(cid)),
                    float(conf)
                ))

            stabilizer.update(raw)

            # Only draw confirmed tracks that are
            # matched in the CURRENT frame.
            # This avoids displaying old ghost boxes.
            tracks = [
                t for t in stabilizer.tracks
                if t.hits >= 6
                and t.misses == 0
            ]

            tracks.sort(key=lambda t: t.id)
            visualization.last_tracks = tracks

            fps = 1 / max(
                time.perf_counter() - start,
                1e-6
            )

            camera_view = visualization.draw_camera(
                frame,
                tracks,
                fps,
                inference_ms
            )

            panel = visualization.draw_panel(
                tracks,
                gamma,
                clahe_enabled
            )

            display = cv2.hconcat(
                [camera_view, panel]
            )

            cv2.imshow(visualization.WINDOW, display)

            key = cv2.waitKey(1) & 0xFF

            if key == ord("q"):
                break

            elif key == ord("s"):
                filename = (
                    f"chess_inspector_{int(time.time())}.jpg"
                )
                cv2.imwrite(filename, display)
                print("Saved:", filename)

            elif key in (ord("+"), ord("=")):
                gamma = min(3.0, gamma + 0.1)
                print("Gamma:", round(gamma, 2))

            elif key in (ord("-"), ord("_")):
                gamma = max(0.5, gamma - 0.1)
                print("Gamma:", round(gamma, 2))

            elif key == ord("c"):
                clahe_enabled = not clahe_enabled
                print("CLAHE:", clahe_enabled)

    finally:
        camera.sync_stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
