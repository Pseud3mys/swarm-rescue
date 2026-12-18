#!/bin/bash
# hb.sh <tag> <args hand_bench> -> /tmp/pb/hb_<tag>.txt
tag=$1; shift
cd /home/user/swarm-rescue
SWARM_RESCUE_USE_SHADERS=false xvfb-run -a /tmp/venv_sr/bin/python perf/slam/hand_bench.py "$@" 2>&1 | grep -v -E "ALSA|antialias" > /tmp/pb/hb_$tag.txt
