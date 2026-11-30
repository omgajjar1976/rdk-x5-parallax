"""stereo_yolo_node must import without the board's libraries, so a laptop backend can reuse everything except the model.
Needs ROS 2 + ai_msgs sourced; skips otherwise.   python3 tests/test_node_portable.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
try:
    import rclpy                      # noqa: F401
    from ai_msgs.msg import Roi       # noqa: F401
except ImportError:
    print('skipped: ROS 2 / ai_msgs not available')
    raise SystemExit(0)
sys.modules['hbm_runtime'] = None     # importing it now raises, even on the board
import stereo_yolo_node as n          # noqa: E402

assert len(n.COCO) == 80 and n.COCO[0] == 'person'
assert callable(n.StereoYolo.load_model) and callable(n.StereoYolo.detect)
print('node portability check passed')
