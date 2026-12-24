"""Fiche de chaque autre drone : VIVANT, SOUPCONNE ou MORT. Une seule réponse, lue par les zones (rouge et orange), les
enchères (offres d'un perdu) et la fin de partie (drones encore dehors).

Rien n'est stocké ici : l'état se déduit des faits datés que chacun a déjà, par une seule règle, « le fait le plus récent
gagne ». Deux drones qui ont reçu les mêmes faits ont donc la même fiche.
  - signe de vie : dernière balise (Zones.neigh) ou dernière nouvelle relayée (World.drones) ;
  - soupçon : il s'est tu alors qu'on devait l'entendre (Zones.live_suspects, les miens et ceux reçus) ;
  - mort : une épave confirmée porte son numéro (Wreck.who, World.wrecks_rx).
S'il reparle, le soupçon et l'épave à son nom tombent. Une épave sans numéro (trouvée sans avoir entendu la coupure, ou
plusieurs muets possibles) ne dit rien d'aucune fiche.
"""
from __future__ import annotations

ALIVE, SUSPECT, DEAD = "vivant", "soupconne", "mort"
LOST_T = 30             # pas de silence d'un soupçonné avant de ne plus compter sur lui. Les soupçons sur un vivant durent
                        # au plus 18 pas (29 parties du 20 et du 24/12), sauf 2 sur M02 (plus de 500)


class Fleet:
    def __init__(self, zones):
        self.z = zones

    def last_alive(self, o) -> int:
        """Pas du dernier signe de vie de `o` (-1 : aucun)."""
        n = self.z.neigh.get(o)
        t = n[0] if n is not None else -1
        return max(t, self.z.news(o)) if self.z.news is not None else t

    def death(self, o):
        """Pas de la mort de `o` (sa coupure radio) s'il a une épave confirmée à son nom et n'a pas reparlé, sinon None."""
        ts = [w.t_dead for w in self.z.wrecks if w.confirmed and w.who == o]
        if self.z.remote is not None:
            ts += [t for t, who in self.z.remote.deaths() if who == o]
        t = max(ts, default=None)
        return t if t is not None and self.last_alive(o) <= t else None

    def state(self, o) -> str:
        if self.death(o) is not None:
            return DEAD
        return SUSPECT if o in self.z.live_suspects else ALIVE

    def lost_at(self, o, t):
        """Pas depuis lequel on ne compte plus sur `o` : mort, ou soupçonné depuis LOST_T pas. None : on compte sur lui."""
        d = self.death(o)
        if d is not None:
            return d
        s = self.z.live_suspects.get(o)
        return s.t if s is not None and t - s.t >= LOST_T else None
