#!/bin/sh
# Run any test with its windows on a virtual X display: nothing can appear on the real desktop.
# scenarios/hidden.sh scenarios/random_batch.py my_label --seeds 1-60
exec xvfb-run -a -s '-screen 0 1920x1080x24 +extension GLX -nolisten tcp' env -u WAYLAND_DISPLAY XDG_SESSION_TYPE=x11 QT_QPA_PLATFORM=xcb "$@"
