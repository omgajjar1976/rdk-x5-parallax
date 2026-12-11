# Copyright 1996-2024 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Pedestrian class container."""

from controller import Supervisor

import optparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ped_path import walk_clock  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
from road_frame import along, to_world  # noqa: E402

# Closed-loop crossing test, env HIL_CROSS_TRIGGER_M=<m>: "pedestrian_b" waits beside the ego lane and, once
# the ego's front end is that close to the crossing line, walks across ONCE and stands. Other pedestrians stay at their start.
# Unset: the original looping walk.
# Random tests (all optional, defaults = the fixed test): HIL_PED_SPEED m/s; HIL_PED_DIR=-1 starts on the other side (default: the driver's right);
# HIL_PED_PAUSE=<metres walked>,<seconds> stands still on the way; HIL_PED_TURN=<metres> walks that far, then goes back.
# the scripted crossing, in metres left of the car's starting line (road_frame): from its right side to its left
CROSS_FROM_D, CROSS_TO_D, EGO_FRONT_M = -3.76, 4.74, 3.85


class Pedestrian(Supervisor):
    """Control a Pedestrian PROTO."""

    def __init__(self):
        """Constructor: initialize constants."""
        self.BODY_PARTS_NUMBER = 13
        self.WALK_SEQUENCES_NUMBER = 8
        self.ROOT_HEIGHT = 1.27
        self.CYCLE_TO_DISTANCE_RATIO = 0.22
        self.speed = 1.15
        self.current_height_offset = 0
        self.joints_position_field = []
        self.joint_names = [
            'leftArmAngle',
            'leftLowerArmAngle',
            'leftHandAngle',
            'rightArmAngle',
            'rightLowerArmAngle',
            'rightHandAngle',
            'leftLegAngle',
            'leftLowerLegAngle',
            'leftFootAngle',
            'rightLegAngle',
            'rightLowerLegAngle',
            'rightFootAngle',
            'headAngle',
        ]
        self.height_offsets = [  # those coefficients are empirical coefficients which result in a realistic walking gait
            -0.02,
            0.04,
            0.08,
            -0.03,
            -0.02,
            0.04,
            0.08,
            -0.03,
        ]
        self.angles = [  # those coefficients are empirical coefficients which result in a realistic walking gait
            [-0.52, -0.15, 0.58, 0.7, 0.52, 0.17, -0.36, -0.74],  # left arm
            [0.0, -0.16, -0.7, -0.38, -0.47, -0.3, -0.58, -0.21],  # left lower arm
            [0.12, 0.0, 0.12, 0.2, 0.0, -0.17, -0.25, 0.0],  # left hand
            [0.52, 0.17, -0.36, -0.74, -0.52, -0.15, 0.58, 0.7],  # right arm
            [-0.47, -0.3, -0.58, -0.21, 0.0, -0.16, -0.7, -0.38],  # right lower arm
            [0.0, -0.17, -0.25, 0.0, 0.12, 0.0, 0.12, 0.2],  # right hand
            [-0.55, -0.85, -1.14, -0.7, -0.56, 0.12, 0.24, 0.4],  # left leg
            [1.4, 1.58, 1.71, 0.49, 0.84, 0.0, 0.14, 0.26],  # left lower leg
            [0.07, 0.07, -0.07, -0.36, 0.0, 0.0, 0.32, -0.07],  # left foot
            [-0.56, 0.12, 0.24, 0.4, -0.55, -0.85, -1.14, -0.7],  # right leg
            [0.84, 0.0, 0.14, 0.26, 1.4, 1.58, 1.71, 0.49],  # right lower leg
            [0.0, 0.0, 0.42, -0.07, 0.07, 0.07, -0.07, -0.36],  # right foot
            [0.18, 0.09, 0.0, 0.09, 0.18, 0.09, 0.0, 0.09],  # head
        ]
        Supervisor.__init__(self)

    def run(self):
        """Set the Pedestrian pose and position."""
        opt_parser = optparse.OptionParser()
        opt_parser.add_option(
            '--trajectory', default='', help='Specify the trajectory in the format [x1 y1, x2 y2, ...]'
        )
        opt_parser.add_option('--speed', type=float, default=0.5, help='Specify walking speed in [m/s]')
        opt_parser.add_option('--step', type=int, help='Specify time step (otherwise world time step is used)')
        options, args = opt_parser.parse_args()
        if not options.trajectory or len(options.trajectory.split(',')) < 2:
            print("You should specify the trajectory using the '--trajectory' option.")
            print('The trajectory should have at least 2 points.')
            return
        if options.speed and options.speed > 0:
            self.speed = options.speed
        if options.step and options.step > 0:
            self.time_step = options.step
        else:
            self.time_step = int(self.getBasicTimeStep())
        point_list = options.trajectory.split(',')
        self.number_of_waypoints = len(point_list)
        self.waypoints = []
        for i in range(0, self.number_of_waypoints):
            self.waypoints.append([])
            self.waypoints[i].append(float(point_list[i].split()[0]))
            self.waypoints[i].append(float(point_list[i].split()[1]))
        self.root_node_ref = self.getSelf()
        self.root_translation_field = self.root_node_ref.getField('translation')
        self.root_rotation_field = self.root_node_ref.getField('rotation')
        for i in range(0, self.BODY_PARTS_NUMBER):
            self.joints_position_field.append(self.root_node_ref.getField(self.joint_names[i]))

        # compute waypoints distance
        self.waypoints_distance = []
        for i in range(0, self.number_of_waypoints):
            x = self.waypoints[i][0] - self.waypoints[(i + 1) % self.number_of_waypoints][0]
            y = self.waypoints[i][1] - self.waypoints[(i + 1) % self.number_of_waypoints][1]
            if i == 0:
                self.waypoints_distance.append(math.sqrt(x * x + y * y))
            else:
                self.waypoints_distance.append(self.waypoints_distance[i - 1] + math.sqrt(x * x + y * y))
        trigger = float(os.environ.get('HIL_CROSS_TRIGGER_M', '0'))
        crosser = self.root_node_ref.getField('name').getSFString() == 'pedestrian_b'
        pause, walk_m = (None, 0.0), CROSS_TO_D - CROSS_FROM_D
        ego, frame, crossing_s = None, None, 0.0
        if trigger and crosser:
            ego = self.getFromDef('WEBOTS_VEHICLE0')
            position, turn_matrix = ego.getPosition(), ego.getOrientation()  # before it has moved
            frame = (position[0], position[1], math.atan2(turn_matrix[3], turn_matrix[0]))
            crossing_s = along(frame, *self.waypoints[0])  # where on the road this person crosses
            from_d, to_d = CROSS_FROM_D, CROSS_TO_D
            if os.environ.get('HIL_PED_DIR') == '-1':
                from_d, to_d = CROSS_TO_D, CROSS_FROM_D
            self.speed = float(os.environ.get('HIL_PED_SPEED') or self.speed)
            if os.environ.get('HIL_PED_PAUSE'):
                pause = tuple(float(v) for v in os.environ['HIL_PED_PAUSE'].split(','))
            if os.environ.get('HIL_PED_TURN'):  # out that far and back: the two-point loop does it
                turn = float(os.environ['HIL_PED_TURN'])
                to_d = from_d + (turn if to_d > from_d else -turn)
                walk_m = 2 * turn
            else:
                walk_m = abs(to_d - from_d)
            self.waypoints = [list(to_world(frame, crossing_s, from_d)), list(to_world(frame, crossing_s, to_d))]
            self.waypoints_distance = [abs(to_d - from_d), 2 * abs(to_d - from_d)]
        t0 = None
        zebra, zebra_ego, zebra_centre = None, None, None
        if (
            self.root_node_ref.getField('name').getSFString() == 'zebra_ped'
        ):  # the town's crossing: waits at the kerb, crosses once when the car is near
            if not os.environ.get('HIL_ZEBRA'):
                return  # not asked for: stays where the world put it, under the ground
            zebra, trigger = (
                float(os.environ['HIL_ZEBRA']),
                0.0,
            )  # the car's front this close (m) to the crossing's middle: walks (the city's trigger is not used)
            zebra_ego = self.getFromDef('WEBOTS_VEHICLE0')
            (ax, ay), (bx, by) = self.waypoints[0], self.waypoints[1]
            zebra_centre, walk_m = ((ax + bx) / 2, (ay + by) / 2), math.hypot(bx - ax, by - ay)
        while not self.step(self.time_step) == -1:
            time = self.getTime()
            if zebra is not None:
                if zebra_ego is not None and t0 is None:
                    position, turn_matrix = zebra_ego.getPosition(), zebra_ego.getOrientation()
                    yaw = math.atan2(turn_matrix[3], turn_matrix[0])
                    fx, fy = position[0] + EGO_FRONT_M * math.cos(yaw), position[1] + EGO_FRONT_M * math.sin(yaw)
                    gap = math.hypot(zebra_centre[0] - fx, zebra_centre[1] - fy)
                    if (
                        gap <= zebra
                        and (zebra_centre[0] - fx) * math.cos(yaw) + (zebra_centre[1] - fy) * math.sin(yaw) > 0
                    ):  # near, and ahead
                        t0 = time
                        print(f'zebra crossing triggered at sim {time:.2f} s', flush=True)
                time = 0.0 if t0 is None else min(time - t0, (walk_m - 0.01) / self.speed)
            if trigger:  # walking clock: 0 until triggered, stops at the far side
                if (
                    ego is not None
                    and t0 is None
                    and crossing_s - along(frame, *ego.getPosition()[:2]) - EGO_FRONT_M <= trigger
                ):
                    t0 = time
                    print(f'crossing triggered at sim {time:.2f} s', flush=True)
                time = (
                    0.0 if t0 is None else min(walk_clock(time - t0, self.speed, *pause), (walk_m - 0.01) / self.speed)
                )

            current_sequence = int(((time * self.speed) / self.CYCLE_TO_DISTANCE_RATIO) % self.WALK_SEQUENCES_NUMBER)
            # compute the ratio 'distance already covered between way-point(X) and way-point(X+1)'
            # / 'total distance between way-point(X) and way-point(X+1)'
            ratio = (time * self.speed) / self.CYCLE_TO_DISTANCE_RATIO - int(
                ((time * self.speed) / self.CYCLE_TO_DISTANCE_RATIO)
            )

            for i in range(0, self.BODY_PARTS_NUMBER):
                current_angle = (
                    self.angles[i][current_sequence] * (1 - ratio)
                    + self.angles[i][(current_sequence + 1) % self.WALK_SEQUENCES_NUMBER] * ratio
                )
                self.joints_position_field[i].setSFFloat(current_angle)

            # adjust height
            self.current_height_offset = (
                self.height_offsets[current_sequence] * (1 - ratio)
                + self.height_offsets[(current_sequence + 1) % self.WALK_SEQUENCES_NUMBER] * ratio
            )

            # move everything
            distance = time * self.speed
            relative_distance = (
                distance
                - int(distance / self.waypoints_distance[self.number_of_waypoints - 1])
                * self.waypoints_distance[self.number_of_waypoints - 1]
            )

            for i in range(0, self.number_of_waypoints):
                if self.waypoints_distance[i] > relative_distance:
                    break

            distance_ratio = 0
            if i == 0:
                distance_ratio = relative_distance / self.waypoints_distance[0]
            else:
                distance_ratio = (relative_distance - self.waypoints_distance[i - 1]) / (
                    self.waypoints_distance[i] - self.waypoints_distance[i - 1]
                )
            x = (
                distance_ratio * self.waypoints[(i + 1) % self.number_of_waypoints][0]
                + (1 - distance_ratio) * self.waypoints[i][0]
            )
            y = (
                distance_ratio * self.waypoints[(i + 1) % self.number_of_waypoints][1]
                + (1 - distance_ratio) * self.waypoints[i][1]
            )
            root_translation = [x, y, self.ROOT_HEIGHT + self.current_height_offset]
            angle = math.atan2(
                self.waypoints[(i + 1) % self.number_of_waypoints][1] - self.waypoints[i][1],
                self.waypoints[(i + 1) % self.number_of_waypoints][0] - self.waypoints[i][0],
            )
            rotation = [0, 0, 1, angle]

            self.root_translation_field.setSFVec3f(root_translation)
            self.root_rotation_field.setSFRotation(rotation)


controller = Pedestrian()
controller.run()
