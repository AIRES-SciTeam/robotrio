#!/usr/bin/env python3
"""Show the runner's MJPEG stream in a tmux pane using ANSI true color."""

import os
import queue
import shutil
import subprocess
import sys
import threading
import time
from urllib.request import ProxyHandler, build_opener


RETRY_SECONDS = 2
FRAME_INTERVAL = 0.05 if os.environ.get("ROBOT_CAMERA_RENDERER") == "kitty" else 0.4
MAX_JPEG_BYTES = 8 * 1024 * 1024
_last_fit = None
_kitty_geometry = None
_kitty_frame = 0
_kitty_recent_ids = []


def screen(message):
    columns, rows = shutil.get_terminal_size((80, 24))
    lines = ["Dog camera", "", message]
    return "\x1b[H\x1b[2J" + "\n".join(line[:columns] for line in lines[:rows]) + "\x1b[0m"


def render(jpeg, cv2, np):
    frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        return None
    fit_pane(frame.shape[1], frame.shape[0])
    if os.environ.get("ROBOT_CAMERA_RENDERER") == "kitty":
        return render_kitty(jpeg)
    columns, rows = shutil.get_terminal_size((80, 24))
    width = max(1, columns)
    height = max(1, rows - 1)
    scale = min(width / frame.shape[1], (height * 2) / frame.shape[0])
    image_width = max(1, round(frame.shape[1] * scale))
    image_height = max(2, round(frame.shape[0] * scale / 2) * 2)
    image = cv2.cvtColor(
        cv2.resize(frame, (image_width, image_height), interpolation=cv2.INTER_AREA),
        cv2.COLOR_BGR2RGB,
    )
    lines = ["\x1b[H\x1b[2JDog camera\n"]
    for y in range(0, image_height, 2):
        parts = []
        for top, bottom in zip(image[y], image[y + 1]):
            parts.append(
                f"\x1b[38;2;{top[0]};{top[1]};{top[2]}m"
                f"\x1b[48;2;{bottom[0]};{bottom[1]};{bottom[2]}m▀"
            )
        lines.append("".join(parts) + "\x1b[0m\n")
    return "".join(lines)


def delete_kitty_image(image_id):
    command = f"\x1b_Ga=d,d=I,i={image_id},q=2\x1b\\".encode()
    passthrough = b"\x1bPtmux;" + command.replace(b"\x1b", b"\x1b\x1b") + b"\x1b\\"
    sys.stdout.buffer.write(passthrough)
    sys.stdout.buffer.flush()


def render_kitty(jpeg):
    global _kitty_geometry, _kitty_frame
    columns, rows = shutil.get_terminal_size((80, 24))
    if columns < 3 or rows < 3:
        return screen("Camera pane is too small")
    # Kitty places pixels over the cell rectangle; tmux keeps the Unicode
    # placeholders attached to this pane when the layout changes. Reserve one
    # column and one row: a full-width placeholder wraps and splits the image
    # into horizontal strips in tmux.
    geometry = (columns, rows)
    if geometry != _kitty_geometry:
        show("\x1b[H\x1b[2J")
        _kitty_geometry = geometry
    show("\x1b[H\x1b[2KDog camera")
    # Re-transmitting an existing Kitty image ID removes its placement first.
    # Give each frame a fresh ID, then retire older images after newer ones
    # have been placed on the screen.
    image_id = (os.getpid() * 4096 + _kitty_frame) % 4_294_967_295 or 1
    command = [
        "kitty", "+kitten", "icat",
        "--stdin=yes", "--engine=builtin", "--transfer-mode=stream",
        "--passthrough=tmux", "--unicode-placeholder",
        "--align=left", f"--place={columns - 1}x{rows - 2}@0x1",
        f"--use-window-size={columns},{rows},{columns * 8},{rows * 16}",
        f"--image-id={image_id}",
    ]
    result = subprocess.run(
        command, input=jpeg, stdout=sys.stdout.buffer, stderr=subprocess.PIPE,
        timeout=5, check=False,
    )
    if result.returncode:
        error = result.stderr.decode(errors="replace").strip()
        raise OSError(error or f"kitty icat exited with status {result.returncode}")
    _kitty_frame += 1
    _kitty_recent_ids.append(image_id)
    if len(_kitty_recent_ids) > 3:
        old_image_id = _kitty_recent_ids.pop(0)
        try:
            delete_kitty_image(old_image_id)
        except OSError:
            pass
    return ""


def fit_pane(frame_width, frame_height):
    global _last_fit
    pane = os.environ.get("TMUX_PANE")
    if not pane:
        return
    size = shutil.get_terminal_size((80, 24))
    geometry = (size.columns, size.lines, frame_width, frame_height)
    if geometry == _last_fit:
        return
    _last_fit = geometry
    try:
        result = subprocess.run(
            ["tmux", "display-message", "-p", "-t", pane, "#{window_width} #{pane_width}"],
            capture_output=True, text=True, check=True,
        )
        window_width, pane_width = map(int, result.stdout.split())
        desired = min(window_width // 2, round(2 * max(1, size.lines - 1) * frame_width / frame_height))
        if desired > 0 and desired != pane_width:
            subprocess.run(["tmux", "resize-pane", "-t", pane, "-x", str(desired)],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    except (OSError, ValueError, subprocess.CalledProcessError):
        pass


def frames(response):
    buffer = bytearray()
    while True:
        chunk = response.read1(16384)
        if not chunk:
            raise ConnectionError("stream closed")
        buffer.extend(chunk)
        while True:
            start = buffer.find(b"\xff\xd8")
            if start < 0:
                # The JPEG start marker may be split between HTTP reads.
                buffer[:] = buffer[-1:] if buffer.endswith(b"\xff") else b""
                break
            if start:
                del buffer[:start]
            end = buffer.find(b"\xff\xd9", 2)
            if end < 0:
                if len(buffer) > MAX_JPEG_BYTES:
                    raise ValueError("JPEG frame is too large")
                break
            jpeg = bytes(buffer[:end + 2])
            del buffer[:end + 2]
            yield jpeg


def show(text):
    sys.stdout.write(text)
    sys.stdout.flush()


def unavailable(error):
    status = f"Camera unavailable: {error}"
    if os.environ.get("ROBOT_CAMERA_RENDERER") == "kitty":
        columns = shutil.get_terminal_size((80, 24)).columns
        return "\x1b[H\x1b[2K" + status[:max(0, columns - 1)]
    return screen(status)


def stream_updates(url, updates):
    opener = build_opener(ProxyHandler({}))
    while True:
        try:
            with opener.open(url, timeout=3) as response:
                if not response.headers.get("Content-Type", "").lower().startswith("multipart/"):
                    raise ValueError("response is not an MJPEG stream")
                for jpeg in frames(response):
                    publish_latest(updates, jpeg)
        except (OSError, ValueError) as error:
            publish_latest(updates, error)
            time.sleep(RETRY_SECONDS)


def publish_latest(updates, item):
    try:
        updates.put_nowait(item)
    except queue.Full:
        try:
            updates.get_nowait()
        except queue.Empty:
            pass
        updates.put_nowait(item)


def main():
    port = os.environ.get("ROBOT_CAMERA_PORT", "1265")
    url = os.environ.get(
        "ROBOT_CAMERA_URL", f"http://{os.environ.get('ROBOT_IP', '127.0.0.1')}:{port}/stream.mjpg"
    )
    show("\x1b[?25l\x1b[?1049h")
    try:
        try:
            import cv2
            import numpy as np
        except ImportError:
            show(screen("Preview needs OpenCV: install python3-opencv on the computer."))
            return 1

        updates = queue.Queue(maxsize=1)
        threading.Thread(target=stream_updates, args=(url, updates), daemon=True).start()
        last_draw = 0
        while True:
            try:
                item = updates.get()
                if isinstance(item, Exception):
                    raise item
                now = time.monotonic()
                if now - last_draw < FRAME_INTERVAL:
                    continue
                picture = render(item, cv2, np)
                if picture is not None:
                    show(picture)
                    last_draw = time.monotonic()
            except (OSError, ValueError, subprocess.TimeoutExpired) as error:
                show(unavailable(error))
    except KeyboardInterrupt:
        return 0
    finally:
        show("\x1b[0m\x1b[?1049l\x1b[?25h")


if __name__ == "__main__":
    sys.exit(main())
