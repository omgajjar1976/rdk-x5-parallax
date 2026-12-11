"""The simulator's controllers import files from src/ inside Webots, which brings its own Python packages (vehicle,
controller): a file of ours with the same name is hidden by Webots' one and the controller dies at start.
Skips without Webots. python3 tests/test_sim_imports.py"""

import os
import pkgutil
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
WEBOTS = os.path.join(os.environ.get('WEBOTS_HOME', '/usr/local/webots'), 'lib', 'controller', 'python')
if not os.path.isdir(WEBOTS):
    print('skipped: Webots not found')
    raise SystemExit(0)

ours = {m.name for m in pkgutil.iter_modules([os.path.join(ROOT, 'src')])}
theirs = {m.name for m in pkgutil.iter_modules([WEBOTS])}
assert not ours & theirs, f'src/ files hidden by Webots packages of the same name: {sorted(ours & theirs)}'
assert not ours & set(sys.stdlib_module_names), 'src/ file names that hide the standard library'
print('simulator import checks passed')
