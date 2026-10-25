# MV-H7 board files

Copy both files to the root of the camera's `OPENMV` USB drive:

- `boot.py`: forces `main.py` to start on a normal hard boot.
- `main.py`: PING/PONG + SNAP JPEG server with locked exposure and portrait output.

If this board still falls back to the MicroPython REPL after a reconnect, the
Raspberry Pi `serial_camera.py` client automatically interrupts the REPL and
executes `main.py`. Manual recovery command in a serial terminal:

```python
exec(open('main.py').read())
```
