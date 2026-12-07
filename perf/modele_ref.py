"""Porte d'entrée du MODÈLE RÉEL (ancien nom : modèle de référence) (le code est dans perf/modele/, voir perf/modele/__init__.py).

    python perf/modele_ref.py compare | cherche | video | log ...   (aide : python perf/modele_ref.py -h)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from modele import P0  # noqa: E402,F401  (compatibilité)
from modele.cli import main  # noqa: E402
from modele.monde import arena  # noqa: E402,F401
from modele.partie import run  # noqa: E402,F401

if __name__ == "__main__":
    main()
