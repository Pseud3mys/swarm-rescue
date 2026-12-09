"""Squelettes (vue locale) et état des classes, sur un petit dépôt écrit pour le test."""
from __future__ import annotations

from codegraph.extract import extract

SRC = {
    "pkg/__init__.py": "",
    "pkg/outils.py": "def aide(x):\n    return x\n",
    "pkg/moteur.py": '''from pkg.outils import aide


class Outil:
    def servir(self, x):
        return x


class Mixin:
    def tourner(self):
        self.outil.servir(1)


class Moteur(Mixin):
    def __init__(self):
        self.outil = Outil()
        self.n = 0

    def marche(self, xs):
        for x in xs:
            if x > 0:
                self.outil.servir(x)
            else:
                aide(x)
        self.n += 1
        while self.n < 3:
            pass
        return self.fin()

    def fin(self):
        return aide(self.n)


if __name__ == "__main__":
    Moteur().marche([1])
''',
}


def _g():
    return extract(sources=SRC)


def test_squelette_dans_l_ordre_avec_conditions():
    S = _g()["symbols"]
    sk = S["pkg/moteur.py::Moteur.marche"]["sk"]
    got = [(d, k, t.split("::")[-1] if t else None) for d, k, _, _, tg in sk for t in (tg or [None])]
    assert got == [
        (0, "boucle", None),
        (1, "si", None),
        (2, "appel", "Outil.servir"),           # self.outil typé par __init__ : self.outil = Outil()
        (1, "sinon", None),
        (2, "appel", "aide"),                   # importé d'un autre fichier
        (0, "renvoie", "Moteur.fin"),           # le « tant que » sans appel du dépôt est omis
    ]
    lines = [x[3] for x in sk]
    assert lines == sorted(lines)


def test_mixin_voit_les_attributs_de_la_classe_qui_l_assemble():
    S = _g()["symbols"]
    sk = S["pkg/moteur.py::Mixin.tourner"]["sk"]
    assert sk and sk[0][4] == ["pkg/moteur.py::Outil.servir"]


def test_etat_de_la_classe():
    st = _g()["symbols"]["pkg/moteur.py::Moteur"]["st"]
    assert st["outil"][0] == ["__init__"]
    assert set(st["n"][0]) == {"__init__", "marche"}         # écrit (n += 1 compte aussi comme lu)
    assert {"marche", "fin"} <= set(st["n"][1])


def test_code_du_module():
    F = _g()["files"]
    sk = F["pkg/moteur.py"]["sk"]
    assert sk[0][1] == "si" and sk[1][4][:1] == ["pkg/moteur.py::Moteur"]


TYPES = {
    "pkg/__init__.py": "",
    "pkg/grille.py": "class Grille:\n    def frontieres(self):\n        return []\n\n    def get(self):\n        return 0\n",
    "pkg/usage.py": '''import numpy as np
from typing import Optional
from pkg.grille import Grille


def annote(g: Grille):
    return g.get()


def optionnel(g: Optional[Grille] = None):
    return g.get()


def construit():
    g = Grille()
    return g.get()


def inconnu(x):
    x.frontieres()
    x.get()
    np.frontieres()
''',
}


def test_objets_locaux_types_et_methode_unique():
    """grid: Grille, Optional[Grille], g = Grille() relient g.get() ; un nom de méthode unique (frontieres) est relié
    même sur un objet inconnu, sauf sur un module importé (np) ; un nom courant (get) ne l'est jamais par devinette."""
    uses = {(e["src"], e["dst"]) for e in extract(sources=TYPES)["edges"] if e["kind"] == "uses"}
    for fn in ("annote", "optionnel", "construit"):
        assert (f"pkg/usage.py::{fn}", "pkg/grille.py::Grille.get") in uses
    assert ("pkg/usage.py::inconnu", "pkg/grille.py::Grille.frontieres") in uses
    assert ("pkg/usage.py::inconnu", "pkg/grille.py::Grille.get") not in uses
