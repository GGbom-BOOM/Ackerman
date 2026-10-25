"""
WT OpenMV / OpenMV4 H7 USB snapshot server.

Save this file as main.py on the camera's USB drive, reset the camera, then
run the Raspberry Pi node.  Do NOT click "Run" in OpenMV IDE while using the
Pi: both the IDE and the Pi need the USB virtual serial port.

Protocol (all integers little-endian):
    Pi  -> camera: b"SNAP"
    camera -> Pi:  uint32 jpeg_size + jpeg_size bytes of JPEG

The request/response design is intentional.  It prevents the camera from
filling the Pi's serial buffer and keeps the frame in the Pi's ROS loop
synchronised with inference.
"""

import struct

import sensor
from pyb import USB_VCP


# ----------------------------- user settings -----------------------------
# QVGA (320x240) is the safe default for the 1 MB-RAM H7 and matches the
# 320x320 YOLO input closely.  Try VGA only after checking memory/FPS.
FRAMESIZE = sensor.QVGA
JPEG_QUALITY = 80

# Set True if the camera is mounted upside down.  The supplied WT manual uses
# both flips when the image is mirrored; verify on your actual mount.
VFLIP = False
HMIRROR = False
# The installed camera is mounted sideways. Transpose on the board so the Pi
# detector receives an upright portrait image rather than a 90-degree rotated
# mannequin.
TRANSPOSE = True

# Freeze exposure, gain, and white balance after a short auto-exposure warm-up.
# The original version accidentally left auto exposure enabled, so large bright
# windows could push the floor and pedestrians to pure white.
LOCK_EXPOSURE_AWB = True

# Expose for the lower ground region instead of letting windows dominate the
# whole-frame metering loop. Coordinates are fractions of the QVGA frame.
EXPOSURE_ROI = (0.12, 0.55, 0.88, 0.96)
# OpenMV statistics.l_mean() is in the 0..100 range.
TARGET_LUMA = 52
LUMA_LOW = 46
LUMA_HIGH = 60
MIN_EXPOSURE_US = 800
MAX_EXPOSURE_US = 30000
MAX_GAIN_DB = 6.0
EXPOSURE_UPDATE_INTERVAL = 6
# -------------------------------------------------------------------------


usb = USB_VCP()
frame_count = 0
exposure_us = MAX_EXPOSURE_US
gain_db = 0.0


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def exposure_roi():
    width = sensor.width()
    height = sensor.height()
    x = int(width * EXPOSURE_ROI[0]) & ~1
    y = int(height * EXPOSURE_ROI[1]) & ~1
    right = int(width * EXPOSURE_ROI[2]) & ~1
    bottom = int(height * EXPOSURE_ROI[3]) & ~1
    return (x, y, right - x, bottom - y)


def set_exposure(value):
    global exposure_us
    exposure_us = int(clamp(value, MIN_EXPOSURE_US, MAX_EXPOSURE_US))
    try:
        sensor.set_auto_exposure(False, exposure_us=exposure_us)
    except TypeError:
        # Compatibility with older vendor builds that only accept the enable
        # argument. At least freeze the current exposure instead of leaving AE
        # free to chase bright windows.
        sensor.set_auto_exposure(False)


def set_gain(value):
    global gain_db
    gain_db = float(clamp(value, 0.0, MAX_GAIN_DB))
    sensor.set_auto_gain(False, gain_db=gain_db)


def init_camera():
    global exposure_us
    global gain_db
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(FRAMESIZE)
    sensor.set_transpose(TRANSPOSE)
    sensor.set_vflip(VFLIP)
    sensor.set_hmirror(HMIRROR)
    sensor.skip_frames(time=2000)
    if LOCK_EXPOSURE_AWB:
        try:
            exposure_us = int(sensor.get_exposure_us())
        except AttributeError:
            exposure_us = MAX_EXPOSURE_US
        try:
            gain_db = float(sensor.get_gain_db())
        except AttributeError:
            gain_db = 0.0
        set_exposure(exposure_us)
        set_gain(gain_db)
        sensor.set_auto_whitebal(False)
        sensor.skip_frames(time=150)


def adapt_exposure(img):
    global frame_count
    if not LOCK_EXPOSURE_AWB:
        return

    frame_count += 1
    if frame_count % EXPOSURE_UPDATE_INTERVAL != 0:
        return

    stats = img.get_statistics(roi=exposure_roi())
    luma = stats.l_mean()

    if luma > LUMA_HIGH:
        # Reduce exposure proportionally but avoid large single-step jumps that
        # make the downstream detector oscillate between bright and dark frames.
        factor = clamp(TARGET_LUMA / max(luma, 1.0), 0.65, 0.95)
        set_exposure(exposure_us * factor)
    elif luma < LUMA_LOW:
        factor = clamp(TARGET_LUMA / max(luma, 1.0), 1.05, 1.30)
        if exposure_us < MAX_EXPOSURE_US:
            set_exposure(exposure_us * factor)
        elif gain_db < MAX_GAIN_DB:
            set_gain(gain_db + 1.0)


def send_snapshot():
    img = sensor.snapshot()
    # to_jpeg() converts the image buffer in place on this firmware, so measure
    # and adjust from the mutable RGB565 frame before compression.
    adapt_exposure(img)
    # Firmware v4.7+ accepts quality.  Some older/vendor builds only expose
    # the no-argument form, so fall back instead of failing the whole server.
    try:
        jpeg = img.to_jpeg(quality=JPEG_QUALITY)
    except TypeError:
        jpeg = img.to_jpeg()
    usb.send(struct.pack("<I", jpeg.size()))
    usb.send(jpeg)


def main():
    init_camera()
    while True:
        # A short timeout lets the loop notice a disconnected host without
        # blocking forever.  Unknown commands are ignored safely.
        cmd = usb.recv(4, timeout=1000)
        if cmd == b"SNAP":
            send_snapshot()
        elif cmd == b"PING":
            usb.send(b"PONG")


if __name__ == "__main__":
    main()
