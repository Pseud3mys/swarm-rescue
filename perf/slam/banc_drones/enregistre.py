"""Banc hors ligne du suivi des drones, étape 1 : une partie swarm_bench.py qui enregistre les entrées brutes du suivi
(pose prévue, lidar, sémantique, impacts déjà mur dans la carte) de chaque drone, pour les rejouer (rejoue.py).

    RAW_LOG=brut.jsonl.gz SLAM_CIBLES=2 xvfb-run -a python perf/slam/banc_drones/enregistre.py \
        --map MapMedium02 --steps 2500 --seed 11 --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --bb verite
(mêmes options que swarm_bench.py ; la boîte noire --bb donne la vérité)."""
import base64, gzip, json, math, os, sys
ROOT = os.environ.get("REPO", os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf"), os.path.join(ROOT, "perf", "slam")]
import numpy as np
from swarm_rescue.solutions.agent_slam import tracks as T

LOG = gzip.open(os.environ["RAW_LOG"], "wt", compresslevel=3)
_orig = T.Tracker.update
_angles_done = set()

def update(self, t, pose, lidar, angles, sem, wall, carrying=False):
    r = np.asarray(lidar, float); hit = np.isfinite(r) & (r < 292.0); r0 = np.where(hit, r, 1e4)
    a = angles + pose[2]
    P = np.column_stack((float(pose[0]) + r0 * np.cos(a), float(pose[1]) + r0 * np.sin(a)))
    wl = np.zeros(len(r), bool)
    if hit.any():
        wl[hit] = np.asarray(wall(P[hit]), bool)
    rec = dict(t=t, me=id(self), g=[float(x) for x in pose], car=bool(carrying),
               r=np.round(np.where(np.isfinite(r), r, -1.0), 2).astype(np.float32).tobytes().hex(),
               w=np.packbits(wl).tobytes().hex(),
               s=[[int(x[0]), round(float(x[1]), 2), round(float(x[2]), 4), float(x[3])] for x in (sem if sem is not None else []) if x[1] > 0])
    if id(self) not in _angles_done:
        rec["ang"] = [float(x) for x in angles]; _angles_done.add(id(self))
    out = _orig(self, t, pose, lidar, angles, sem, wall, carrying)
    rec["q"] = [[q.id, round(float(q.pos[0]), 1), round(float(q.pos[1]), 1), int(q.t == t), q.cat, int(q.lost)]
                for q in self.tracks if q.kind == T.DRONE]
    LOG.write(json.dumps(rec) + "\n")
    return out

T.Tracker.update = update
import swarm_bench
sys.argv = ["swarm_bench.py"] + sys.argv[1:]
try:
    swarm_bench.main()
finally:
    LOG.close()
