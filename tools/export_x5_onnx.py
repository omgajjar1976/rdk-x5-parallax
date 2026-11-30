#!/usr/bin/env python3
"""Export a YOLO11 detection model to ONNX for the RDK X5 at a non-square input, with D-Robotics' output changes.

    python3 tools/export_x5_onnx.py yolo11m.pt <folder with export_monkey_patch.py> [height width]

export_monkey_patch.py comes from github.com/D-Robotics/rdk_model_zoo, branch rdk_x5,
samples/vision/ultralytics_yolo/conversion. Needs ultralytics and onnx. Build steps: docs/benchmarks.md."""
import sys

weights, vendor = sys.argv[1], sys.argv[2]
size = [int(v) for v in sys.argv[3:5]] or [384, 640]
sys.path.insert(0, vendor)
from export_monkey_patch import modelZooOptimizer  # noqa: E402
from ultralytics import YOLO  # noqa: E402

model = YOLO(weights)
modelZooOptimizer(model.model.model)
path = model.export(format='onnx', simplify=False, opset=11, imgsz=size)
import onnx  # noqa: E402

graph = onnx.load(path)
if graph.ir_version > 9:                        # the X5 compiler ships onnx 1.15, which reads up to IR 9
    graph.ir_version = 9
    onnx.save(graph, path)
for out in graph.graph.output:
    print(out.name, [d.dim_value for d in out.type.tensor_type.shape.dim])
