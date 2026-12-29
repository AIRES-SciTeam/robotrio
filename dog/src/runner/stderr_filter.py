"""Filter a noisy native-library diagnostic from the interactive terminal."""

from contextlib import contextmanager
import os
import sys
import threading


_APRILTAG_NOISE = b"Error, more than one new minima found."


@contextmanager
def filter_apriltag_stderr(output):
    """Route native stderr through prompt_toolkit, omitting one known diagnostic.

    Native code writes to file descriptor 2, so replacing sys.stderr or a Python
    logging handler cannot intercept it. The descriptor is restored on exit.
    """
    sys.stderr.flush()
    saved_stderr = os.dup(2)
    read_fd, write_fd = os.pipe()
    try:
        os.dup2(write_fd, 2)
    except BaseException:
        os.close(read_fd)
        os.close(write_fd)
        os.close(saved_stderr)
        raise
    os.close(write_fd)

    def forward():
        pending = b""
        try:
            while chunk := os.read(read_fd, 4096):
                pending += chunk
                *lines, pending = pending.split(b"\n")
                for line in lines:
                    if line.rstrip(b"\r") != _APRILTAG_NOISE:
                        output.write((line + b"\n").decode("utf-8", errors="replace"))
            if pending and pending.rstrip(b"\r") != _APRILTAG_NOISE:
                output.write(pending.decode("utf-8", errors="replace"))
            output.flush()
        finally:
            os.close(read_fd)

    reader = threading.Thread(target=forward, name="native-stderr-filter", daemon=True)
    try:
        reader.start()
    except BaseException:
        os.dup2(saved_stderr, 2)
        os.close(saved_stderr)
        os.close(read_fd)
        raise
    try:
        yield
    finally:
        try:
            sys.stderr.flush()
        finally:
            os.dup2(saved_stderr, 2)
            os.close(saved_stderr)
            reader.join()
