"""The board's start-up file builds well-formed commands: every ROS parameter after --ros-args has its -p. (A missing one
kills the node at start; the laptop stand-in starts its nodes another way, so only the board would notice.)
Needs the ROS launch package; skips without it. python3 tests/test_launch.py"""

import importlib.util
import os
import sys

try:
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, ExecuteProcess
    from launch.utilities import perform_substitutions
except ImportError:
    print('skipped: ROS launch not available')
    raise SystemExit(0)

path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'launch', 'hil.launch.py')
spec = importlib.util.spec_from_file_location('hil_launch', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
context = LaunchContext()
entities = module.generate_launch_description().entities
for entity in entities:
    if isinstance(entity, DeclareLaunchArgument):
        context.launch_configurations[entity.name] = perform_substitutions(context, entity.default_value)
nodes = 0
for entity in entities:
    if not isinstance(entity, ExecuteProcess):
        continue
    command = [perform_substitutions(context, part) for part in entity.process_description.cmd]
    tail = command[command.index('--ros-args') + 1 :]
    assert len(tail) % 2 == 0 and tail[0::2] == ['-p'] * (len(tail) // 2), command
    assert all(':=' in value for value in tail[1::2]), command
    nodes += 1
assert nodes >= 5, nodes
print('launch checks passed')
sys.exit(0)
