"""On-demand JPEG frame source for the MV-H7 / OpenMV snapshot protocol."""

import struct
import time

import cv2
import numpy as np


class CameraError(RuntimeError):
    pass


class OpenMVCamera(object):
    SNAP_COMMAND = b"SNAP"
    SYNC_COMMAND = b"PING"
    SYNC_REPLY = b"PONG"

    def __init__(
        self,
        port="/dev/ttyACM0",
        baudrate=115200,
        timeout=2.0,
        max_frame_bytes=2 * 1024 * 1024,
        dtr=False,
        startup_delay=0.2,
        bootstrap_main=True,
        bootstrap_delay=6.0,
    ):
        self.port = str(port)
        self.baudrate = int(baudrate)
        self.timeout = float(timeout)
        self.max_frame_bytes = int(max_frame_bytes)
        self.dtr = bool(dtr)
        self.startup_delay = max(0.0, float(startup_delay))
        self.bootstrap_main = bool(bootstrap_main)
        self.bootstrap_delay = max(0.5, float(bootstrap_delay))
        self._serial = None

    @property
    def connected(self):
        return self._serial is not None and self._serial.is_open

    def _open(self):
        import serial

        self._serial = serial.Serial(
            self.port,
            self.baudrate,
            timeout=self.timeout,
            write_timeout=self.timeout,
            dsrdtr=False,
            rtscts=False,
        )
        try:
            self._serial.dtr = self.dtr
        except Exception:
            pass
        if self.startup_delay > 0.0:
            time.sleep(self.startup_delay)
        try:
            self._sync()
        except CameraError:
            if not self.bootstrap_main:
                raise
            self._bootstrap_main()

    def _bootstrap_main(self):
        """Start the board ``main.py`` when auto-run did not take effect.

        Some MV-H7/OpenMV firmware images return to the REPL after a soft
        reset instead of automatically running main.py.  Wait for the REPL
        prompt, execute main.py, then retry PING until the snapshot server is
        ready.  This avoids losing the command while MicroPython is still
        printing its startup banner.
        """
        try:
            self._serial.dtr = True
        except Exception:
            pass
        time.sleep(0.4)
        self._serial.reset_input_buffer()
        self._serial.write(b"\x03\x03")
        self._serial.flush()

        prompt_deadline = time.monotonic() + 3.0
        prompt_tail = b""
        while time.monotonic() < prompt_deadline:
            chunk = self._serial.read(256)
            if chunk:
                prompt_tail = (prompt_tail + chunk)[-128:]
                if b">>>" in prompt_tail:
                    break

        self._serial.reset_input_buffer()
        self._serial.write(b"exec(open('main.py').read())\r\n")
        self._serial.flush()

        started = time.monotonic()
        ready_deadline = started + self.bootstrap_delay + 8.0
        next_ping = started + min(3.0, self.bootstrap_delay)
        tail = b""
        while time.monotonic() < ready_deadline:
            now = time.monotonic()
            if now >= next_ping:
                self._serial.write(self.SYNC_COMMAND)
                self._serial.flush()
                next_ping = now + 1.0
            chunk = self._serial.read(128)
            if chunk:
                tail = (tail + chunk)[-len(self.SYNC_REPLY):]
                if tail == self.SYNC_REPLY:
                    self._serial.reset_input_buffer()
                    return
            else:
                time.sleep(0.05)
        raise CameraError(
            "Camera bootstrap ran main.py but the snapshot server did not "
            "answer PING"
        )

    def _sync(self):
        """Drain old data and verify the camera PING/PONG protocol."""
        self._serial.reset_input_buffer()
        self._serial.write(self.SYNC_COMMAND)
        self._serial.flush()

        old_timeout = self._serial.timeout
        self._serial.timeout = min(0.1, self.timeout)
        deadline = time.monotonic() + max(0.8, self.timeout)
        tail = b""
        try:
            while time.monotonic() < deadline:
                chunk = self._serial.read(256)
                if not chunk:
                    continue
                tail = (tail + chunk)[-len(self.SYNC_REPLY):]
                if tail == self.SYNC_REPLY:
                    time.sleep(0.02)
                    self._serial.reset_input_buffer()
                    return
        finally:
            self._serial.timeout = old_timeout
        raise CameraError(
            "MV-H7 did not answer PING; close OpenMV IDE/other serial users "
            "and reset the camera"
        )

    def close(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
        self._serial = None

    def _read_exact(self, size):
        chunks = []
        remaining = int(size)
        while remaining > 0:
            chunk = self._serial.read(remaining)
            if not chunk:
                raise CameraError(
                    "Timed out while reading from %s" % self.port)
            chunks.append(chunk)
            remaining -= len(chunk)
        return b"".join(chunks)

    def capture(self):
        """Request one JPEG and return ``(BGR image, wall-clock stamp)``."""
        try:
            if self._serial is None:
                self._open()
            self._serial.reset_input_buffer()
            self._serial.write(self.SNAP_COMMAND)
            self._serial.flush()

            header = self._read_exact(4)
            size = struct.unpack("<I", header)[0]
            if size < 1000 or size > self.max_frame_bytes:
                raise CameraError(
                    "Invalid JPEG size from camera: %d" % size)
            payload = self._read_exact(size)
            if payload[:2] != b"\xff\xd8" or payload[-2:] != b"\xff\xd9":
                raise CameraError("Frame is not a complete JPEG")

            image = cv2.imdecode(
                np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise CameraError(
                    "OpenCV could not decode the camera JPEG")
            return image, time.time()
        except CameraError:
            self.close()
            raise
        except Exception as exc:
            self.close()
            raise CameraError("Camera I/O failed: %s" % exc)
