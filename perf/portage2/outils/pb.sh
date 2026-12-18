#!/bin/bash
# pb.sh <args pilot_bench> : ligne résumé courte
cd /home/user/swarm-rescue
export SWARM_RESCUE_USE_SHADERS=false
xvfb-run -a /tmp/venv_sr/bin/python perf/slam/pilot_bench.py "$@" 2>&1 | grep -E "_carry|Traceback|Error" | python3 -c "
import sys,re
for l in sys.stdin:
    parts=l.split('|')
    keep=[parts[0],parts[1],parts[3]]+[p for p in parts if 'côté' in p or 'passages' in p]
    print(' |'.join(x.strip() for x in keep))
"
