"""perf/slam/bb.py : l'erreur de position compare la pose estimée et la vraie au même instant, y compris sur une
boîte noire d'avant le champ `vrai` (sans simulation)."""
import json
import os
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "perf", "slam"))
import bb  # noqa: E402

SPEED = 8.0


def _drone():
    d = NS(identifier=0, x=0.0, is_dead=False, drone_health=5, ms=[1.0])
    d.true_position, d.true_angle = lambda: (d.x, 0.0), lambda: 0.0
    d.grasped_wounded_persons = lambda: []
    d._brain = NS(nav=NS(pose=None, tr_dbg=None), brain=None, kind="explore", goal=None, hand=NS(state="idle"),
                  events=[], zones=NS(_prev=dict(radio=True, gps=True), log=[], watch=None, discs=[]),
                  world=NS(wounded=lambda tracks: [], wrecks=lambda: []), slam=NS(tracker=NS(tracks=[])))
    return d


@pytest.fixture
def partie(tmp_path):
    """Un drone à 8 px/pas, dont la pose estimée est fausse de 2 px exactement."""
    d, path = _drone(), str(tmp_path / "p.bb.jsonl")
    box = bb.BlackBox(path, NS(_size_area=(100, 100), playground=NS(elements=[]), _wounded_persons=[]))
    box.start([d])
    for t in range(1, 6):
        d._brain.nav.pose = NS(x=d.x + 2.0, y=0.0, theta=0.0)   # capteurs, puis commande
        d.x += SPEED                                            # puis déplacement
        box.step(t, [d])
    box.close()
    return path


def test_error_has_no_speed_in_it(partie):
    _, steps, _ = bb.read(partie)
    assert [q[2] for q in bb.pose_errors(steps)] == [2.0] * 5
    assert steps[0]["dr"][0][1] == SPEED                        # dr n'a pas changé de sens : après le déplacement


def test_old_black_box(partie, tmp_path):
    old = tmp_path / "ancienne.bb.jsonl"
    with open(partie, encoding="utf-8") as f, open(old, "w", encoding="utf-8") as g:
        for line in f:
            r = json.loads(line)
            for a in r.get("ag", {}).values():
                del a["vrai"]
            g.write(json.dumps(r) + "\n")
    new, got = bb.read(partie)[1], bb.read(str(old))[1]
    assert got[0]["ag"][0]["vrai"] is None                      # rien avant la première ligne
    assert got[1:] == new[1:]
