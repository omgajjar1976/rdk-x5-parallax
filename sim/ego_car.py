"""The car both worlds drive: Webots' BMW X5 with the same sensors. The world builders take them from here.

top    GS130W-like stereo pair (80 mm baseline) + ground-truth depth for scoring only
front  LiDAR at bumper height
centre gyro (and GPS); the rear wheel sensors are part of the car model
"""

import math

# GS130W datasheet: 80 mm baseline, 96.8 deg horizontal FOV; 640x352 = StereoNet's input size
BASELINE, HFOV_DEG, WIDTH, HEIGHT = 0.08, 96.8, 640, 352
DEPTH_MAX_M = 80.0


def _camera(name, y):
    recognition = 'Recognition { maxRange 80 frameThickness 0 segmentation TRUE }' if name == 'left_camera' else 'NULL'
    return f'''    Camera {{
      translation 0.72 {y:.3f} -0.05
      name "{name}"
      fieldOfView {math.radians(HFOV_DEG):.4f}
      width {WIDTH}
      height {HEIGHT}
      recognition {recognition}
    }}
'''


def _depth_truth():
    """Same pose, field of view and size as the left camera, so pixel (u, v) matches the left image."""
    return f"""    RangeFinder {{
      translation 0.72 {BASELINE / 2:.3f} -0.05
      name "depth_gt"
      fieldOfView {math.radians(HFOV_DEG):.4f}
      width {WIDTH}
      height {HEIGHT}
      near 0.05
      minRange 0.1
      maxRange {DEPTH_MAX_M}
    }}
"""


# The blind spot: a LiDAR on the roof looking all round, 6 layers within +-14 degrees (the layers that point down meet a car beside us at
# its side, the road beyond), 40 m. The car reads it only for lane changes: is the next lane free beside and behind?
SIDE_LIDAR = """    Lidar {
      translation 0 0 0.05
      name "side_lidar"
      horizontalResolution 720
      fieldOfView 6.28318
      verticalFieldOfView 0.49
      numberOfLayers 6
      minRange 1.0
      maxRange 40
      noise 0.0005
    }
"""
SIDE_LIDAR_X_M, SIDE_LIDAR_Z_M = 1.0, 1.8  # where it is, in the car frame (x forward from the rear axle, up from the road)


def top_slot():
    """The inside of sensorsSlotTop."""
    return _camera('left_camera', BASELINE / 2) + _camera('right_camera', -BASELINE / 2) + _depth_truth() + SIDE_LIDAR


# Not on the roof, where a bin or a box on the road passes under its view: 180 degrees, 8 layers within +-10 degrees,
# 40 m, 2 cm noise. The front slot sits 3.85 m ahead of the car origin, 0.75 m above the road.
FRONT_LIDAR = """    Lidar {
      translation 0.1 0 -0.2
      name "front_lidar"
      horizontalResolution 360
      fieldOfView 3.14159
      verticalFieldOfView 0.35
      numberOfLayers 8
      minRange 0.2
      maxRange 40
      noise 0.0005
    }
"""

# what the city example car already carries in its centre slot, for worlds that add the car themselves
CENTRE_SLOT = """    GPS {
    }
    Gyro {
    }
"""


def node(x, y, yaw, controller, name='ego'):
    """The whole car as a world node, registered with SUMO as WEBOTS_VEHICLE0."""
    return f"""DEF WEBOTS_VEHICLE0 BmwX5 {{
  translation {x:.2f} {y:.2f} 0.4
  rotation 0 0 1 {yaw:.4f}
  name "{name}"
  controller "{controller}"
  supervisor TRUE
  sensorsSlotFront [
{FRONT_LIDAR}  ]
  sensorsSlotTop [
{top_slot()}  ]
  sensorsSlotCenter [
{CENTRE_SLOT}  ]
}}
"""
