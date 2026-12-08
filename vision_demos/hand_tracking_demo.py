#!/usr/bin/env python3
"""Track hands in live video and record MediaPipe Tasks landmarks to CSV."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys
import threading
import time
from typing import Any, NamedTuple
from urllib.request import urlopen
import math

EMA_ALPHA = 0.8  # exponential moving average for smoothing landmark positions
# basically, constant is how much of the current frame's position is used,
# and 1-constant is how much of the previous frame's position is used
filtered_landmarks = {}
# this is a dictionary that will hold the filtered landmark positions for each hand index

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
    "hand_landmarker/float16/latest/hand_landmarker.task"
)
DEFAULT_MODEL = Path.home() / ".cache" / "mediapipe" / "hand_landmarker.task"
DEFAULT_OUTPUT = Path("hand_landmarks.csv")

DEFAULT_PALM_OUTPUT = Path("palm_center.csv")

# Camera is fixed, so these are hard coded.
# All three palm coordinates (center_x, center_y, center_z) are in CENTIMETRES.
# DEPTH_CONSTANT: depth_estimate = DEPTH_CONSTANT / palm_width_px, the hand's
#   distance from the camera in cm. It equals focal_length_px * PALM_WIDTH_CM,
#   so 4613 / 8.5 implies a focal length of about 543 px.
# PALM_WIDTH_CM: real index-to-pinky knuckle width, used as the scale reference
#   for x/y so no focal length is needed. Set to 1.0 to get x/y in "palm widths".
DEPTH_CONSTANT = 4613.0
PALM_WIDTH_CM = 8.5

# one hand only (num_hands=1), so the CSVs have no hand_index column
PALM_CSV_FIELDS = ("timestamp_ms", "center_x", "center_y", "center_z")

# tripwire: tracking only starts once a palm center enters a circle in the middle
# of the frame, so a hand just wandering into view doesn't start driving the robot
TRIPWIRE_RADIUS = 0.15  # fraction of the shorter frame side
LOST_TIMEOUT_S = 5.0  # seconds with no hand before going back to waiting

# center of palm: average of the wrist and the finger base landmarks
PALM_INDICES = (0, 1, 5, 9, 13, 17)

CSV_FIELDS = (
    "frame_index",
    "timestamp_ms",
    "tracked",
    "handedness",
    "handedness_score",
    "landmark_index",
    "normalized_x",
    "normalized_y",
    "normalized_z",
    "pixel_x",
    "pixel_y",
    "world_x_m",
    "world_y_m",
    "world_z_m",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source",
        default="0",
        help="Camera index, video path, or phone-camera stream URL (default: 0).",
    )
    parser.add_argument(
        "--stream-url",
        help="Force the webcam to come from this stream URL (default: "
        f"{STREAM_URL} automatically when running inside a container, "
        "otherwise the local camera is opened directly).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT,
        help=f"CSV destination (default: {DEFAULT_OUTPUT}).",
    )
    parser.add_argument(
        "--palm-output",
        type=Path,
        default=DEFAULT_PALM_OUTPUT,
        help=f"Palm center CSV destination (default: {DEFAULT_PALM_OUTPUT}).",
    )
    parser.add_argument(
        "--tripwire-radius",
        type=float,
        default=TRIPWIRE_RADIUS,
        help="Radius of the center activation zone as a fraction of the "
        f"shorter frame side (default: {TRIPWIRE_RADIUS}).",
    )
    parser.add_argument(
        "--lost-timeout",
        type=float,
        default=LOST_TIMEOUT_S,
        help="Seconds without a detected hand before tracking resets and "
        f"waits for the tripwire again (default: {LOST_TIMEOUT_S}).",
    )
    parser.add_argument(
        "--no-output",
        action="store_true",
        help="Run without recording a CSV file.",
    )
    parser.add_argument(
        "--model",
        type=Path,
        default=DEFAULT_MODEL,
        help="Path to the MediaPipe Hand Landmarker task model.",
    )
    parser.add_argument(
        "--no-download",
        action="store_true",
        help="Fail instead of downloading the pinned model when it is missing.",
    )
    parser.add_argument(
        "--no-display",
        action="store_true",
        help="Process without opening a window; useful for prerecorded tests.",
    )
    parser.add_argument(
        "--no-mirror",
        action="store_true",
        help="Do not mirror frames from a local camera.",
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        help="Stop after this many frames; useful for a quick smoke test.",
    )
    return parser.parse_args()


def resolve_source(value: str) -> int | str:
    """Treat an all-digit source as a local camera index."""
    return int(value) if value.isdigit() else value


def ensure_model(model_path: Path, allow_download: bool) -> None:
    """Download the same Hand Landmarker model used by the notebook."""
    if model_path.is_file():
        return
    if not allow_download:
        raise FileNotFoundError(
            f"MediaPipe model not found at {model_path}. Remove --no-download "
            "or place the model there."
        )

    model_path.parent.mkdir(parents=True, exist_ok=True)
    partial_path = model_path.with_suffix(model_path.suffix + ".part")
    print(f"Downloading MediaPipe model to {model_path} ...")
    try:
        with urlopen(MODEL_URL, timeout=60) as response, partial_path.open("wb") as file:
            while chunk := response.read(1024 * 1024):
                file.write(chunk)
        partial_path.replace(model_path)
    finally:
        if partial_path.exists():
            partial_path.unlink()

STREAM_URL = "http://host.docker.internal:5000/video"


def running_in_container() -> bool:
    """True inside Docker/devcontainer, where the host webcam isn't reachable directly."""
    return Path("/.dockerenv").exists()


def open_capture(source: int | str, cv2: Any, stream_url: str | None = None) -> Any:
    """Open a video source.

    - Explicit URL/video path: used as is.
    - Camera index inside a container (e.g. Windows + WSL/Docker): the host's
      cam_stream server, since the webcam can't be passed through.
    - Camera index on a native machine (e.g. macOS): the webcam directly,
      using AVFoundation on macOS.
    """
    if not isinstance(source, int):
        return cv2.VideoCapture(source)
    if stream_url or running_in_container():
        return cv2.VideoCapture(stream_url or STREAM_URL)
    if sys.platform == "darwin":
        return cv2.VideoCapture(source, cv2.CAP_AVFOUNDATION)
    return cv2.VideoCapture(source)


def warm_up_camera(capture: Any) -> bool:
    """Discard initial webcam frames while exposure and focus settle."""
    time.sleep(1)
    received_image = False
    for _ in range(30):
        ok, frame = capture.read()
        if ok and frame is not None and frame.size > 0 and frame.max() > 0:
            received_image = True
        time.sleep(0.03)
    return received_image


# cv2.VideoCapture buffers stream frames, so a loop slower than the camera reads
# older and older frames and the delay keeps growing. This reads in a background
# thread and keeps only the newest frame, dropping the ones we were too slow for.
# (CAP_PROP_BUFFERSIZE would do this, but the HTTP stream backend ignores it.)
class Frame(NamedTuple):
    image: Any
    time: float  # time.monotonic() when the read returned
    dropped: int  # newer frames skipped since the last one handed out


class LatestFrameReader:
    """Read a capture in a background thread and hand out only the newest frame.

    Once started, only the reader thread touches the capture.
    """

    def __init__(self, capture: Any) -> None:
        self._capture = capture
        self._cond = threading.Condition()
        self._frame = None
        self._frame_time = 0.0
        self._grabbed = 0  # frames read so far
        self._taken = 0  # value of _grabbed when a frame was last handed out
        self._ended = False
        self._stopping = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stopping:
            ok, image = self._capture.read()
            now = time.monotonic()
            with self._cond:
                if not ok or image is None:
                    self._ended = True
                    self._cond.notify_all()
                    return
                self._frame = image
                self._frame_time = now
                self._grabbed += 1
                self._cond.notify_all()

    @property
    def ended(self) -> bool:
        with self._cond:
            return self._ended

    def latest(self, timeout: float | None = None) -> Frame | None:
        """Newest frame not handed out yet; None on timeout or end of stream."""
        with self._cond:
            self._cond.wait_for(
                lambda: self._grabbed > self._taken or self._ended or self._stopping,
                timeout,
            )
            if self._grabbed == self._taken:
                return None
            dropped = self._grabbed - self._taken - 1
            self._taken = self._grabbed
            return Frame(self._frame, self._frame_time, dropped)

    def stop(self) -> None:
        with self._cond:
            self._stopping = True
            self._cond.notify_all()
        self._thread.join(timeout=1.0)
        # don't release under a read that is stuck on a stalled stream
        if not self._thread.is_alive():
            self._capture.release()


def palm_center(landmarks: Any, width: int, height: int) -> tuple[int, int]:
    """Average the palm landmarks into one pixel point (raw, not smoothed)."""
    return (
        int(sum(landmarks[i].x for i in PALM_INDICES) / len(PALM_INDICES) * width),
        int(sum(landmarks[i].y for i in PALM_INDICES) / len(PALM_INDICES) * height),
    )


class TripwireGate:
    """Wait for a palm to enter the center zone, then stay active until no
    hand has been seen for lost_timeout_s seconds."""

    def __init__(self, radius_fraction: float, lost_timeout_s: float) -> None:
        self.radius_fraction = radius_fraction
        self.lost_timeout_s = lost_timeout_s
        self.active = False
        self.last_seen: float | None = None

    def zone(self, width: int, height: int) -> tuple[tuple[int, int], int]:
        """Return the zone's center pixel and radius in pixels."""
        return (width // 2, height // 2), int(min(width, height) * self.radius_fraction)

    def in_zone(self, point: tuple[int, int], width: int, height: int) -> bool:
        (zone_x, zone_y), radius = self.zone(width, height)
        return (point[0] - zone_x) ** 2 + (point[1] - zone_y) ** 2 <= radius**2

    def update(self, result: Any, width: int, height: int, now: float) -> bool:
        """Advance the state machine for one frame and return whether active."""
        if self.active:
            # once active, a hand anywhere in frame keeps tracking alive
            if result.hand_landmarks:
                self.last_seen = now
            elif now - self.last_seen >= self.lost_timeout_s:
                self.active = False
                self.last_seen = None
            return self.active

        for landmarks in result.hand_landmarks:
            if self.in_zone(palm_center(landmarks, width, height), width, height):
                self.active = True
                self.last_seen = now
                break
        return self.active

    def seconds_lost(self, now: float) -> float:
        """How long the hand has been missing while active (0 if visible)."""
        if not self.active or self.last_seen is None:
            return 0.0
        return now - self.last_seen


# tripwire zone colors (BGR)
ZONE_WAITING = (0, 165, 255)  # orange
ZONE_ACTIVE = (80, 220, 120)  # green
ZONE_LOST = (40, 80, 255)  # red
PULSE_HZ = 0.8  # how fast the waiting zone breathes


def tint_circle(
    frame: Any, center: tuple[int, int], radius: int, color: tuple, alpha: float, cv2: Any
) -> None:
    """Semi-transparent filled circle. Only the circle's bounding box is blended,
    not the whole frame, so it costs next to nothing."""
    height, width = frame.shape[:2]
    x0, y0 = max(center[0] - radius, 0), max(center[1] - radius, 0)
    x1, y1 = min(center[0] + radius + 1, width), min(center[1] + radius + 1, height)
    roi = frame[y0:y1, x0:x1]
    overlay = roi.copy()
    cv2.circle(overlay, (center[0] - x0, center[1] - y0), radius, color, -1, cv2.LINE_AA)
    cv2.addWeighted(overlay, alpha, roi, 1 - alpha, 0, dst=roi)


def put_label(frame: Any, text: str, center_x: int, y: int, color: tuple, cv2: Any) -> None:
    """Text centered on center_x, with a dark outline so it reads on any background."""
    font, scale = cv2.FONT_HERSHEY_SIMPLEX, 0.6
    (text_width, _), _ = cv2.getTextSize(text, font, scale, 2)
    origin = (center_x - text_width // 2, y)
    cv2.putText(frame, text, origin, font, scale, (20, 20, 20), 4, cv2.LINE_AA)
    cv2.putText(frame, text, origin, font, scale, color, 2, cv2.LINE_AA)


def draw_tripwire(
    frame: Any, result: Any, gate: TripwireGate, now: float, cv2: Any
) -> None:
    """Draw the activation zone: a pulsing target while waiting, a thin ring while
    tracking, and a countdown arc while the hand is lost."""
    height, width = frame.shape[:2]
    center, radius = gate.zone(width, height)
    label_y = min(center[1] + radius + 26, height - 10)

    if gate.active:
        lost = gate.seconds_lost(now)
        if lost <= 0.0:
            cv2.circle(frame, center, radius, ZONE_ACTIVE, 1, cv2.LINE_AA)
            return
        # hand lost: the arc shrinks as the reset timer runs out
        remaining = max(0.0, 1.0 - lost / gate.lost_timeout_s)
        cv2.circle(frame, center, radius, ZONE_LOST, 1, cv2.LINE_AA)
        cv2.ellipse(frame, center, (radius, radius), -90, 0, 360 * remaining,
                    ZONE_LOST, 4, cv2.LINE_AA)
        put_label(frame, f"Resetting in {gate.lost_timeout_s - lost:.1f}s",
                  center[0], label_y, ZONE_LOST, cv2)
        return

    # waiting: soft fill and a ring that gently breathes, so the target is easy to find
    pulse = 0.5 + 0.5 * math.sin(2 * math.pi * PULSE_HZ * now)
    tint_circle(frame, center, radius, ZONE_WAITING, 0.10 + 0.10 * pulse, cv2)
    cv2.circle(frame, center, radius, ZONE_WAITING, 2, cv2.LINE_AA)
    cv2.circle(frame, center, radius + 4 + int(6 * pulse), ZONE_WAITING, 1, cv2.LINE_AA)
    cv2.drawMarker(frame, center, ZONE_WAITING, cv2.MARKER_CROSS, 16, 1, cv2.LINE_AA)
    put_label(frame, "Place hand here", center[0], label_y, ZONE_WAITING, cv2)
    # palm dot with a guide line to the zone, to show which way to move
    for landmarks in result.hand_landmarks:
        palm = palm_center(landmarks, width, height)
        cv2.line(frame, palm, center, (200, 200, 200), 1, cv2.LINE_AA)
        cv2.circle(frame, palm, 8, (200, 200, 200), -1, cv2.LINE_AA)

# this is where i started messing with shit
# 90% of what i wrote is comments tbh
# holy yap

def track_palms(result: Any, width: int, height: int) -> dict[int, dict[str, float]]:
    """EMA-smooth landmarks and compute palm center plus depth-scaled position."""
    palms = {}
    for hand_index, landmarks in enumerate(result.hand_landmarks):
        points = [
            (int(landmark.x * width), int(landmark.y * height))
            for landmark in landmarks
        ]
        # filtered_landmarks is the EMA smoothed version of the landmarks.
        # current frame is weighted EMA_ALPHA, previous frame is 1-EMA_ALPHA
        if hand_index not in filtered_landmarks:
            filtered_landmarks[hand_index] = points.copy()
        else:
            filtered_landmarks[hand_index] = [
                (
                    int(EMA_ALPHA * current[0] + (1 - EMA_ALPHA) * previous[0]),
                    int(EMA_ALPHA * current[1] + (1 - EMA_ALPHA) * previous[1]),
                )
                for current, previous in zip(points, filtered_landmarks[hand_index])
            ]
        smoothed = filtered_landmarks[hand_index]

        center_x = int(sum(smoothed[i][0] for i in PALM_INDICES) / len(PALM_INDICES))
        center_y = int(sum(smoothed[i][1] for i in PALM_INDICES) / len(PALM_INDICES))

        # palm width in pixels (distance between the index and pinky knuckles)
        index_mcp = smoothed[5]
        pinky_mcp = smoothed[17]
        palm_width = math.hypot(
            index_mcp[0] - pinky_mcp[0], index_mcp[1] - pinky_mcp[1]
        )
        # larger palm width -> hand is closer to the camera
        depth_estimate = DEPTH_CONSTANT / max(palm_width, 1)

        # palm width is the ruler: cm per pixel = PALM_WIDTH_CM / palm_width.
        # (equal to the pinhole X = (u - cx) * Z / f with the focal length cancelled)
        cm_per_pixel = PALM_WIDTH_CM / max(palm_width, 1)
        palms[hand_index] = {
            "pixel_x": center_x,
            "pixel_y": center_y,
            "palm_width": palm_width,
            "depth_estimate": depth_estimate,
            "center_x": (center_x - width / 2) * cm_per_pixel,
            "center_y": (center_y - height / 2) * cm_per_pixel,
            "center_z": depth_estimate,
        }
    return palms


def write_palm_result(
    writer: csv.DictWriter[str] | None,
    palms: dict[int, dict[str, float]],
    timestamp_ms: int,
) -> None:
    """Write one row per tracked hand with the depth-scaled palm center."""
    if writer is None:
        return
    for palm in palms.values():
        writer.writerow(
            {
                "timestamp_ms": timestamp_ms,
                "center_x": f"{palm['center_x']:.4f}",
                "center_y": f"{palm['center_y']:.4f}",
                "center_z": f"{palm['center_z']:.4f}",
            }
        )


def draw_result(
    frame: Any, result: Any, palms: dict[int, dict[str, float]], vision: Any, cv2: Any
) -> None:
    """Draw the Tasks API landmarks and connections on one video frame."""
    height, width = frame.shape[:2]
    for hand_index, landmarks in enumerate(result.hand_landmarks):
        points = [
            (int(landmark.x * width), int(landmark.y * height))
            for landmark in landmarks
        ]
        # filtered_landmarks / palm info are updated by track_palms() before drawing
        palm = palms[hand_index]
        center_x = palm["pixel_x"]
        center_y = palm["pixel_y"]
        depth_estimate = palm["depth_estimate"]
        # draw a circle at the palm center (green because green is good)
        cv2.circle(
            frame,
            (center_x, center_y),
            10,
            (0, 255, 0),
            -1,
        )
        cv2.putText(
            frame,
            f"Depth: {depth_estimate:.1f} cm",
            (center_x + 20, center_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255,255,0),
            2,
        )
        cv2.putText(
            frame,
            f"X:{palm['center_x']:.1f} Y:{palm['center_y']:.1f} Z:{palm['center_z']:.1f}",
            (center_x + 20, center_y + 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255,255,0),
            2,
        )
        # edited this to use filtered_landmarks instead of points, reduce jitter and such
        for connection in vision.HandLandmarksConnections.HAND_CONNECTIONS:
            cv2.line(
                frame,
                filtered_landmarks[hand_index][connection.start],
                filtered_landmarks[hand_index][connection.end],
                (80, 220, 80),
                2,
            )
        # side note fuck java this is so much better oml
        for landmark_index, point in enumerate(
            filtered_landmarks[hand_index]
        ):
            cv2.circle(frame, point, 4, (30, 30, 255), -1)
            if landmark_index in (0, 4, 8, 12, 16, 20):
                cv2.putText(
                    frame,
                    str(landmark_index),
                    (point[0] + 5, point[1] - 5),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )

        handedness = result.handedness[hand_index][0]
        label = f"{handedness.category_name} {handedness.score:.2f}"
        anchor = filtered_landmarks[hand_index][0]
        cv2.putText(
            frame,
            label,
            (anchor[0], max(20, anchor[1] - 18)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (80, 220, 120),
            2,
            cv2.LINE_AA,
        )
    # didn't really mess with anything after this

def write_result(
    writer: csv.DictWriter[str] | None,
    result: Any,
    frame_index: int,
    timestamp_ms: int,
    frame_width: int,
    frame_height: int,
) -> int:
    """Write one row per landmark and return the number of rows written.

    A result of None (tripwire not active) is recorded as untracked."""
    if writer is None:
        return 0
    if result is None or not result.hand_landmarks:
        writer.writerow(
            {
                "frame_index": frame_index,
                "timestamp_ms": timestamp_ms,
                "tracked": "false",
            }
        )
        return 1

    rows_written = 0
    for hand_index, landmarks in enumerate(result.hand_landmarks):
        handedness = result.handedness[hand_index][0]
        world_landmarks = result.hand_world_landmarks[hand_index]
        for landmark_index, (landmark, world_landmark) in enumerate(
            zip(landmarks, world_landmarks)
        ):
            writer.writerow(
                {
                    "frame_index": frame_index,
                    "timestamp_ms": timestamp_ms,
                    "tracked": "true",
                    "handedness": handedness.category_name,
                    "handedness_score": f"{handedness.score:.6f}",
                    "landmark_index": landmark_index,
                    "normalized_x": f"{landmark.x:.8f}",
                    "normalized_y": f"{landmark.y:.8f}",
                    "normalized_z": f"{landmark.z:.8f}",
                    "pixel_x": int(landmark.x * frame_width),
                    "pixel_y": int(landmark.y * frame_height),
                    "world_x_m": f"{world_landmark.x:.8f}",
                    "world_y_m": f"{world_landmark.y:.8f}",
                    "world_z_m": f"{world_landmark.z:.8f}",
                }
            )
            rows_written += 1

    return rows_written


def first_index_tip_text(result: Any) -> str:
    """Summarize landmark 8 so data collection is visible while running."""
    if result is None or not result.hand_landmarks:
        return "Index tip: --"
    tip = result.hand_landmarks[0][8]
    return f"Index tip: x={tip.x:.3f} y={tip.y:.3f} z={tip.z:.3f}"


def draw_status(
    frame: Any,
    result: Any,
    gate: TripwireGate,
    now: float,
    fps: float,
    csv_rows: int,
    recording: bool,
    cv2: Any,
) -> None:
    """Show tripwire, tracking and recording state in the live preview."""
    if not gate.active:
        status = f"WAITING FOR TRIPWIRE | {fps:.1f} FPS"
        color = (0, 165, 255)
    elif result.hand_landmarks:
        status = f"TRACKING | {fps:.1f} FPS"
        color = (80, 220, 120)
    else:
        status = (
            f"HAND LOST {gate.seconds_lost(now):.1f}s / "
            f"{gate.lost_timeout_s:.0f}s | {fps:.1f} FPS"
        )
        color = (40, 80, 255)
    tracking_result = result if gate.active else None
    recording_text = f"CSV rows: {csv_rows}" if recording else "CSV recording: off"

    lines = (
        (status, color),
        (first_index_tip_text(tracking_result), (255, 255, 255)),
        (recording_text, (255, 255, 255)),
        ("Press q or Esc to stop", (200, 200, 200)),
    )
    for line_index, (text, text_color) in enumerate(lines):
        cv2.putText(
            frame,
            text,
            (16, 32 + line_index * 27),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            text_color,
            2,
            cv2.LINE_AA,
        )


def run(args: argparse.Namespace) -> int:
    try:
        import cv2
        import mediapipe as mp
        from mediapipe.tasks import python
        from mediapipe.tasks.python import vision
    except ImportError as error:
        print(
            "Missing dependency. Activate the hand-tracking .venv and run "
            "`python -m pip install -r requirements.txt`.\n" + str(error),
            file=sys.stderr,
        )
        return 2

    ensure_model(args.model, allow_download=not args.no_download)
    source = resolve_source(args.source)
    is_local_camera = isinstance(source, int)
    capture = open_capture(source, cv2, args.stream_url)
    if not capture.isOpened():
        print(f"Could not open video source: {args.source}", file=sys.stderr)
        return 2

    if is_local_camera and not warm_up_camera(capture):
        capture.release()
        print(
            "The webcam opened but returned only empty or black frames. "
            "Check camera permissions and close other camera apps.",
            file=sys.stderr,
        )
        return 2

    output_path = None if args.no_output else args.output
    output_file = None
    writer = None
    if output_path is not None:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_file = output_path.open("w", newline="", encoding="utf-8")
        writer = csv.DictWriter(output_file, fieldnames=CSV_FIELDS)
        writer.writeheader()
        output_file.flush()

    palm_file = None
    palm_writer = None
    if output_path is not None:
        args.palm_output.parent.mkdir(parents=True, exist_ok=True)
        palm_file = args.palm_output.open("w", newline="", encoding="utf-8")
        palm_writer = csv.DictWriter(palm_file, fieldnames=PALM_CSV_FIELDS)
        palm_writer.writeheader()
        palm_file.flush()

    options = vision.HandLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path=str(args.model)),
        running_mode=vision.RunningMode.VIDEO,
        # one hand only: the robot follows one hand, and detecting a second one
        # costs extra time every frame
        num_hands=1,
        min_hand_detection_confidence=0.5,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )

    frame_index = 0
    csv_rows = 0
    last_timestamp_ms = -1
    previous_frame_time = time.perf_counter()
    smoothed_fps = 0.0
    gate = TripwireGate(args.tripwire_radius, args.lost_timeout)

    print(f"MediaPipe {mp.__version__}; model: {args.model}")
    print("Waiting for a hand to enter the center tripwire zone ...")
    if output_path is not None:
        print(f"Recording live landmark rows to: {output_path.resolve()}")
    print("Press q or Esc in the video window to stop.")

    # how old frames are by the time they're processed, for the console log
    frame_age_sum = 0.0
    frames_dropped = 0

    # warm-up above read the capture directly; from here on only the reader does
    reader = LatestFrameReader(capture)
    try:
        with vision.HandLandmarker.create_from_options(options) as landmarker:
            while True:
                grabbed = reader.latest(timeout=1.0)
                if grabbed is None:
                    if reader.ended:
                        break
                    continue  # stream stalled; keep waiting
                frame = grabbed.image
                frames_dropped += grabbed.dropped
                if is_local_camera and not args.no_mirror:
                    frame = cv2.flip(frame, 1)

                timestamp_ms = max(
                    last_timestamp_ms + 1,
                    time.monotonic_ns() // 1_000_000,
                )
                last_timestamp_ms = timestamp_ms
                rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                mp_image = mp.Image(
                    image_format=mp.ImageFormat.SRGB,
                    data=rgb_frame,
                )
                result = landmarker.detect_for_video(mp_image, timestamp_ms)

                height, width = frame.shape[:2]
                now = time.perf_counter()
                was_active = gate.active
                active = gate.update(result, width, height, now)
                if active and not was_active:
                    print("Tripwire triggered: hand tracking started.")
                elif was_active and not active:
                    print(
                        f"No hand for {gate.lost_timeout_s:.0f}s: tracking "
                        "stopped, waiting for tripwire."
                    )
                    # drop stale smoothing so the next session starts fresh
                    filtered_landmarks.clear()
                # only hand the landmarks downstream once the tripwire is active
                tracking_result = result if active else None

                csv_rows += write_result(
                    writer,
                    tracking_result,
                    frame_index,
                    timestamp_ms,
                    width,
                    height,
                )
                palms = track_palms(result, width, height) if active else {}
                write_palm_result(palm_writer, palms, timestamp_ms)
                if output_file is not None:
                    # Let another program inspect the CSV while capture continues.
                    output_file.flush()
                if palm_file is not None:
                    palm_file.flush()

                instantaneous_fps = 1.0 / max(now - previous_frame_time, 1e-9)
                previous_frame_time = now
                smoothed_fps = (
                    instantaneous_fps
                    if smoothed_fps == 0.0
                    else 0.9 * smoothed_fps + 0.1 * instantaneous_fps
                )

                if not args.no_display:
                    draw_tripwire(frame, result, gate, now, cv2)
                    if active:
                        draw_result(frame, result, palms, vision, cv2)
                    draw_status(
                        frame,
                        result,
                        gate,
                        now,
                        smoothed_fps,
                        csv_rows,
                        output_path is not None,
                        cv2,
                    )
                    cv2.imshow("HAND MediaPipe Tasks live tracking", frame)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        break

                frame_age_sum += time.monotonic() - grabbed.time
                if frame_index % 30 == 29:
                    print(
                        f"frame={frame_index:<6} "
                        f"state={'ACTIVE' if active else 'WAITING'} "
                        f"hands={len(result.hand_landmarks)} "
                        f"csv_rows={csv_rows:<8} "
                        f"age={1000 * frame_age_sum / 30:.0f}ms "
                        f"dropped={frames_dropped} "
                        f"{first_index_tip_text(tracking_result)}"
                    )
                    frame_age_sum = 0.0
                    frames_dropped = 0

                frame_index += 1
                if args.max_frames is not None and frame_index >= args.max_frames:
                    break
    finally:
        reader.stop()
        if output_file is not None:
            output_file.close()
        if palm_file is not None:
            palm_file.close()
        if not args.no_display:
            cv2.destroyAllWindows()

    print(f"Processed {frame_index} frames.")
    if output_path is not None:
        print(f"Wrote {csv_rows} CSV rows to {output_path.resolve()}.")
    return 0


def main() -> int:
    return run(parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
