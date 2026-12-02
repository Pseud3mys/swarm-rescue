"""Pourquoi l'évitement n'a pas réagi avant un choc entre drones ? Depuis la boîte noire et le journal d'une partie.

    python perf/collision_why.py debug_export/<dossier>/log_<tag>.json [--detail]

Pour chaque choc contre un drone (autre drone à moins de 35 px), on prend le partenaire (le plus proche) et on regarde
les 40 pas d'avant : qui a réagi (mode du contrôleur autre que « route »), et la situation 20 et 10 pas avant :
distance, vitesses, rapprochement, même sens ou non, rôles (priorité : porteur > explorateur > va-chercher > relais),
radio de chacun, nombre de drones autour au moment du choc (< 60 px, < 100 px).
Résumé séparé AVEC radio / SANS radio (radio du drone touché au moment du choc).
Causes probables quand personne n'a réagi (règles de brain_avoid._conflicts) :
  - « autre lent »   : le partenaire allait à moins de 0,5 px/pas (yield_min_speed : pris pour un obstacle) ;
  - « même sens »    : vitesses dans le même sens (file d'attente ou rien) ;
  - « pas de rapprochement prévu » : la distance ne baissait pas nettement (yield_closing) ;
  - « sans radio, pas de porteur » : moi sans radio, lui sans blessé, deux explorateurs (pas de cession) ;
  - « contact frontal rapide » : rapprochement de plus de 2 px/pas, repéré trop tard ;
  - « autre ».
"""
import collections
import json
import sys

import numpy as np

PRIO = {"CARRY": 5, "EXPLORE": 3, "GOTO_WOUNDED": 2, "RELAY": 1, "VERIFY": 1, "IDLE": 1}


def main():
    lp = sys.argv[1]
    detail = "--detail" in sys.argv
    d = json.load(open(lp))
    b = np.load(lp.replace("log_", "bb_").replace(".json", ".npz"), allow_pickle=True)
    dr, t = b["drone"].astype(int), b["t"].astype(int)
    X, Y, VX, VY = b["true_x"], b["true_y"], b["vx"], b["vy"]
    ctlv = [str(v) for v in b["ctl__vocab"]]
    kindv = [str(v) for v in b["kind__vocab"]]
    idx = {(int(tt), int(dd)): i for i, (tt, dd) in enumerate(zip(t, dr))}

    def at(tt, k):
        return idx.get((tt, k))

    def mode(i):
        return ctlv[b["ctl"][i]] if i is not None and b["ctl"][i] >= 0 else "route"

    def role(i):
        if i is None:
            return "?"
        if b["carry"][i] > 0:
            return "CARRY"
        return kindv[b["kind"][i]] if b["kind"][i] >= 0 else "?"

    def reacted(k, tt):
        """Pas depuis lesquels k est dans un mode d'évitement avant tt (0 = aucune réaction)."""
        n = 0
        while n < 40:
            i = at(tt - n - 1, k)
            if i is None or mode(i) in ("route",):
                break
            n += 1
        return n

    res = {True: collections.Counter(), False: collections.Counter()}
    crowd = {True: collections.Counter(), False: collections.Counter()}
    rows = []
    for h in d["hits"]:
        tt, me = h[0], h[1]
        i = at(tt, me)
        if i is None:
            continue
        same = [j for j in np.where(t == tt)[0] if dr[j] != me and not b["dead"][j]]
        if not same:
            continue
        dist = {int(dr[j]): float(np.hypot(X[j] - X[i], Y[j] - Y[i])) for j in same}
        o = min(dist, key=dist.get)
        if dist[o] >= 35:
            continue
        radio = bool(b["comm"][i] > 0.5)
        n60 = sum(1 for v in dist.values() if v < 60)
        n100 = sum(1 for v in dist.values() if v < 100)
        crowd[radio]["2 drones" if n60 <= 1 else ("3 drones" if n60 == 2 else "4 et plus")] += 1
        r_me, r_o = reacted(me, tt), reacted(o, tt)
        i20, j20 = at(tt - 20, me), at(tt - 20, o)
        i10, j10 = at(tt - 10, me), at(tt - 10, o)
        cause = "a réagi"
        info = ""
        if r_me == 0 and r_o == 0 and None not in (i20, j20, i10, j10):
            d20 = float(np.hypot(X[j20] - X[i20], Y[j20] - Y[i20]))
            d10 = float(np.hypot(X[j10] - X[i10], Y[j10] - Y[i10]))
            vm = np.array([VX[i10], VY[i10]])
            vo = np.array([VX[j10], VY[j10]])
            sm, so = float(np.linalg.norm(vm)), float(np.linalg.norm(vo))
            cosv = float(vm @ vo / (sm * so)) if sm > 0.3 and so > 0.3 else 0.0
            rate = (d20 - d10) / 10.0
            rm, ro = role(i10), role(j10)
            ro_radio = bool(b["comm"][j10] > 0.5)
            if min(sm, so) < 0.5:
                cause = "autre lent"
            elif cosv > 0.5:
                cause = "même sens"
            elif rate < 1.0:
                cause = "pas de rapprochement prévu"
            elif not radio and rm != "CARRY" and ro != "CARRY":
                cause = "sans radio, pas de porteur"
            elif rate > 2.0:
                cause = "contact frontal rapide"
            else:
                cause = "autre"
            info = (f"d20 {d20:.0f} d10 {d10:.0f} rapproch {rate:.1f}px/pas v {sm:.1f}/{so:.1f} cos {cosv:.2f} "
                    f"rôles {rm}/{ro} radio {int(radio)}/{int(ro_radio)}")
        elif r_me == 0 and r_o > 0:
            cause = "seul l'autre a réagi"
        elif r_me > 0 and r_o == 0:
            cause = "seul moi ai réagi"
        else:
            cause = "les deux ont réagi"
        res[radio][cause] += 1
        rows.append((tt, me, o, radio, n60, n100, cause, info, mode(i)))
    for radio in (True, False):
        n = sum(res[radio].values())
        print(f"{'AVEC' if radio else 'SANS'} radio : {n} chocs contre un drone")
        for c, k in res[radio].most_common():
            print(f"   {c:28s} {k:4d}")
        print(f"   autour (< 60 px, moi compris) : {dict(crowd[radio])}")
    if detail:
        for r in rows:
            print(r)


if __name__ == "__main__":
    main()
