"""Boîte noire : instantané de l'état interne à chaque pas (perf/record_debug.py --bb).

Méthodes de Brain (brain.py), déplacées telles quelles : elles utilisent l'état du drone (self)."""
from __future__ import annotations
import numpy as np
from .schema import ObjKind, ObjState


class DebugMixin:

    def _bb_row(self, t, pose, f, cmd, reason, dts) -> None:
        # boîte noire (perf/record_debug.py --bb) : état interne à ce pas ; nombres et courtes chaînes seulement
        m, r = self.mission, self.route
        lid = np.asarray(f.lidar, float) if f.lidar is not None else None
        sect = [float("nan")] * 8
        if lid is not None and lid.size:
            for k, part in enumerate(np.array_split(lid, 8)):      # secteurs de 45 degrés, depuis l'arrière (repère drone)
                sect[k] = float(np.nanmin(part)) if part.size else float("nan")
        w = self.world
        self.bb = dict(
            est_x=float(pose.x), est_y=float(pose.y), est_th=float(pose.theta), sig=float(pose.sigma),
            vx=float(pose.vel[0]), vy=float(pose.vel[1]), gps=f.gps is not None, comm=bool(f.comm_ok),
            carry=bool(f.carrying), kind=m.kind.name, tgt_x=float(m.target[0]) if m.target is not None else float("nan"),
            tgt_y=float(m.target[1]) if m.target is not None else float("nan"), src=str(self.mission_src),
            task=str(self._task) if self._task else "", bid=float(self._bid(pose)) if self._task else float("nan"),
            route_rem=float(self.follower.remaining(pose.pos)) if r is not None else float("nan"),
            ctl=str(getattr(self, "ctl_mode", "?")), replan=str(reason or ""),
            fwd=float(cmd.forward), lat=float(cmd.lateral), rot=float(cmd.rotation), grasp=int(cmd.grasper),
            lid_min=float(np.nanmin(lid)) if lid is not None and lid.size else float("nan"),
            **{f"lid{k}": v for k, v in enumerate(sect)},
            heard=len(self.gossip.heard), fresh=sum(1 for a in w.others() if t - a.t <= 10),
            wounded_seen=sum(1 for o in w.objects_view(ObjKind.WOUNDED) if o.state == ObjState.SEEN),
            unshared=int(getattr(self, "unshared", 0)),
            ms_est=1e3 * dts[0], ms_map=1e3 * dts[1], ms_plan=1e3 * dts[2], ms_ctl=1e3 * dts[3],
            **{"tm_" + k: v for k, v in getattr(self, "tm", {}).items()})
