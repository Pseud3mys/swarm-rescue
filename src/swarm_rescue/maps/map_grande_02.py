"""MapGrande01 avec des tas de blessés (demande de l'utilisateur, 2026-12-10) : mêmes murs, 31 blessés, mais quatre
pièces du fond en ont 3 ou 4 au même endroit. But : voir si l'essaim ramène tout un tas ou n'en prend qu'un et oublie
les autres. Un drone ne porte qu'un blessé."""
from swarm_rescue.maps.map_grande_01 import MapGrande01

# retirés (isolés) pour garder 31 blessés
SEULS_RETIRES = [(-700, 1040), (-540, 560), (380, 600), (-600, -100), (-150, -700), (-840, -1040), (1000, -600),
                 (1300, 820), (760, 1020), (1100, 1040)]
TAS = [(1000, 1040), (1060, 1040), (1120, 1040), (1090, 990),     # fond de l'allée en cul-de-sac
       (-1580, 870), (-1640, 930),                                # pièce cachée du nord-ouest (avec (-1640, 870))
       (-1570, -1040), (-1500, -1040),                            # pièce B1 (avec (-1640, -1040))
       (1580, -1040), (1640, -980)]                               # coin sud-est (avec (1640, -1040))


class MapGrande02(MapGrande01):

    def _blesses(self, pos):
        # remplacés à leur place dans la liste : les trajets des blessés mobiles sont donnés par indice
        remplace = dict(zip(SEULS_RETIRES, TAS))
        return [remplace.get(p, p) for p in pos]
