# Model file

`yolov8n_320.onnx` in this directory is an Ultralytics YOLOv8n COCO model
exported with a fixed 320x320 input.  Only the `person` class (0) is used by this ROS package; other COCO classes
are ignored.

To regenerate it on a PC (not on the Pi):

```bash
python3 -m pip install "ultralytics==8.3.203" "onnx>=1.16"
python3 tools/export_yolov8n_320.py
```

The model is distributed under the Ultralytics AGPL-3.0 license.  Check the
license before redistributing it in a commercial or closed-source product.
