# Computer vision

This standalone subsystem classifies the twelve color and piece combinations
using the existing RF-DETR Small checkpoint. It contains two workflows.

- The Kinect inspector stabilizes the live detections in image coordinates.
- The still-image tool annotates a recorded frame and can estimate piece
  placement after the operator selects four board corners.

Neither workflow publishes ROS messages or authorizes robot motion. An eventual
ROS interface should publish timestamped square observations with confidence and
calibration identity. Game coordination would reconcile those observations with
legal moves before any separate execution request.

## Setup and usage

Run these commands from the repository root with Python 3.10. The requirements
record the working library versions. CPU inference needs no CUDA driver. For
CUDA, install the matching PyTorch and torchvision builds suitable for the GPU
and its driver before installing the remaining requirements. The inspector needs
a graphical session and an OpenCV build with GUI support.

```bash
git lfs pull
python3 -m venv .venv-vision
source .venv-vision/bin/activate
python -m pip install -r computer_vision/requirements.txt
python -m computer_vision.board_observation /path/to/board.jpg --output /tmp/board-detections.jpg
python -m computer_vision.chess_piece_detector
```

The Kinect adapter uses the first Kinect v1 RGB stream, 640 × 480 pixels, through
the system `libfreenect_sync.so`. On Ubuntu, the `libfreenect-dev` package
provides the linker name. Use `ldconfig -p | rg libfreenect` to check the
library and `lsusb` to check enumeration. If capture fails, check the Kinect
power adapter, USB cable and device permissions, and close any other program
using the camera. Frame acquisition does not consume depth data.

Use `+` and `-` to adjust gamma, `C` to toggle CLAHE, `S` to save the
current inspector view and `Q` to quit. Override model location with
`--checkpoint`. The live threshold is 0.35 and the still-image threshold is
0.5. Both commands use square 576-pixel inference by default. The live
application already used 576. Current RF-DETR rejects the checkpoint's implicit
560-pixel resolution because this model requires dimensions divisible by 32.

## Inference and stabilization

```mermaid
flowchart LR
    Camera[Kinect v1 RGB] --> Enhance[Gamma and optional luminance CLAHE]
    Enhance --> Predict[RF-DETR Small]
    Image[Still image] --> Predict
    Predict --> NMS[Class-agnostic NMS]
    NMS --> Track[Temporal association and class voting]
    Track --> Inspector[Live inspector]
    NMS --> Placement[Optional manual board homography]
```

- `camera_interface.py` copies native RGB frames before the driver reuses the buffer.
- `preprocessing.py` applies a gamma lookup table and optionally equalizes
  luminance in LAB color space.
- `model_inference.py` loads a local checkpoint and applies class-agnostic
  suppression at IoU 0.5.
- `detection_stabilizer.py` uses overlap and scaled center distance to associate
  boxes, smooths coordinates and votes over 25 confidence-weighted observations.
  Piece-count caps bound classification assignments. The display can show
  provisional tracks after six hits. Class assignment starts after eight hits
  and missed tracks are hidden until a detection matches again.
- `visualization.py` and `chess_piece_detector.py` render and operate the live inspector.
- `board_observation.py` optionally accepts `--fen`. Click a1, h1, h8 and a8
  in sequence. The projected lower-center piece anchor selects a square. The
  highest-confidence piece wins conflicts. The output encodes placement only.

## Checkpoint and validation

The local copy of `models/checkpoint_best_ema.pth` matches the original byte
for byte. SHA-256 is
`5309d7233a9da7375d21546273edb8952e50ae24592ca91dda52e9a46d3546ad`.
The earlier still-image implementation identifies the upstream model as
`ehcalabres/chess-pieces-rfdetr-small` on Hugging Face. Confirm the checkpoint's
redistribution rights before public publication.

CPU inference on the existing local `rfdtr_test.jpeg` returned 31 detections
and produced an annotated JPEG. This is a smoke test. Kinect acquisition,
interactive corner selection and CUDA execution remain to be verified.
Run preprocessing and temporal tracking checks with
`python -m unittest discover -s computer_vision/tests`.

The local Let It Chessify and Chessnut YOLO experiments are separate model
pipelines. This subsystem uses the authoritative RF-DETR weights and source.
