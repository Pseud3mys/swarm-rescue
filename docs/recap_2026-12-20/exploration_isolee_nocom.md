# Exploration en essaim avec coupures radio ponctuelles (`NoComZone` / portée limitée)

*Fiche issue du sous-agent recherche exploration isolée du 2026-12-20. Retour au [récapitulatif général](README.md).*

> Question traitée : comment gérer un essaim de 10 drones quand un ou plusieurs drones basculent ponctuellement en exploration isolée (`NoComZone` ou hors portée radio 250 px), entre petite salle (`M02`) et grandes cartes (`F01`, `MapGrande01`) ?

---

## 1. Taxonomie des approches

D'après la synthèse de référence d'**Amigoni, Banfi & Basilico (2017)** et les travaux récents (DARPA SubT / NeBula, MOCHA 2023, SCOUTS 2026), cinq familles existent :

1. **Exploration locale bornée + sortie périodique (*Bounded Solo + Data Ferrying*)** :
   - Dès la perte radio, le drone suit un budget borné et force un bref retour au dernier point radio valide (`_leave_nocom` existe déjà pour `IDLE` dans `body.py`) sur l'un de trois critères : temps/distance depuis la dernière synchro (`Δt_iso > T_max`), **non-progrès** (peu de nouvelles cases `COV_SEM` sur `N` pas), ou « buffer plein » de découvertes (mode *Return to Mesh Network* de **Team CoSTAR / NeBula**, DARPA SubT 2021).
2. **Engagement avant coupure (*Pre-entry commitment*, baux longs et quota d'entrants)** :
   - La coordination se fait *avant* de franchir la frontière `NoComModel` : réservation à **bail long** (400–600 pas) de la branche/entrée et **quota d'entrants** (1 drone sur une petite salle ou entrée unique inconnue, plusieurs uniquement si grande zone ou plusieurs entrées). Un guetteur permanent immobilise 10 % de l'essaim et n'est rentable qu'en surplus de drones.
3. **Rendez-vous événementiels ou relais mobiles** (**de Hoog et al., 2009–2011** ; **MOCHA 2023** ; **SCOUTS 2026**) :
   - Sortie express au bord radio (1 pas dehors suffit pour tout synchroniser dans le simulateur !) déclenchée par événement critique : amas de blessés, fin de branche locale, découverte d'une `KillZone`. En revanche, les relais mobiles dédiés (*Role-Based Exploration*) sont plus lents que le glouton sur le makespan global hors couloirs très longs.
4. **Coordination implicite & stigmergie sans radio** :
   - **Dispersion déterministe par ID** (biais gauche/droite ou secteur angulaire selon `drone_id` en mode isolé) : coût nul, casse la duplication si 2–3 drones entrent ensemble.
   - **Observation passive des pairs (M5 dans `docs/com_sans_radio.md`)** : `DroneTracker` lit position, sens de marche et `grasped` sans radio → pénaliser temporairement les frontières dans le cône *d'où vient* un pair croisé.
   - **Inférence légère** : tenir compte des dernières positions/missions `world.drones` et `cov_t` connus juste avant la coupure.
   - **Stigmergie active (M3 blessé posé au mur)** : utile uniquement couplée à un relais déjà justifié sur grande carte ; M1 (pince) et M2 (danse) sont trop lents (confirmé par `bout_en_bout.py`).
5. **Graphes de connectivité intermittente** (**Hollinger & Singh, *T-RO* 2012** ; **Banfi et al., *ICRA* 2016 / *AR* 2018** ; **MoRoCo 2025–2026**) :
   - Planification conjointe avec reconnexions périodiques ou asynchrones par sous-groupes (ILP / horizon fini). Trop lourde en CPU et fragile face aux imprévus (`NoGPS`, `KillZone`, mobiles).

---

## 2. Tableau comparatif

| Approche | Complexité | Risque ré-exploration | Latence découverte / sauvetage | Petite `NoComZone` (`M02`) | Grande zone / grande carte (`F01`, `MapGrande01`) |
|---|---|---|---|---|---|
| **1. Explo locale bornée + sortie non-progrès / budget** | Faible | Faible à moyen | Faible | **Très robuste** (règle D0/D3 de `M02`) | Bon si `T_max` s'adapte à la profondeur |
| **2. Bail long + quota d'entrants avant coupure** | Faible à moyenne | **Très faible** | Faible | **Très robuste** (1 entrant suffit) | Bon si quota adaptatif (taille / nb d'entrées) |
| **3. RDV événementiel (bord radio)** | Faible à moyenne | Faible | **Très faible** | **Très bon** (sortie < 50–100 pas) | Moyen si bord loin (> 800 px) |
| **4. Coordination implicite (biais ID + M5 passif + `cov_t`)** | Faible | Faible | Neutre à bonne (0 arrêt) | Bon complément | **Très robuste** (passe à l'échelle sans aller-retour) |
| **4 bis. Stigmergie active (M3 mur / M1 pince)** | Moyenne à élevée | Faible (M3) | Négative sur petite carte | Contre-productif | Utile en niche (M3 sur relais grande carte) |
| **5. Connectivité périodique / Relais dédiés (ILP)** | Élevée | Très faible | Dégrade le makespan | Sur-dimensionné | Fragile face aux zones / mobiles |

---

## 3. Recommandations concrètes pour Swarm Rescue

### À implémenter en priorité (simple, fort levier, faible risque)
1. **Étendre `Body._leave_nocom` à l'exploration isolée sans progrès ou hors budget** : hors radio et à vide, revenir brièvement au bord radio (2–3 pas suffisent grâce au débit infini de `net.py`) si (a) moins de `S_min` nouvelles cases `COV_SEM` sur les `120–150` derniers pas, ou (b) budget hors radio dépassé (`T_iso` adaptatif selon la distance au bord radio).
2. **Bail long + quota souple sur les passages `NoComModel`** : avant d'entrer, publier un bail long (450–500 pas) sur l'entrée/région ; pénaliser un 2e entrant tant qu'il reste des frontières en zone radio (sauf zone grande ou multi-entrées).
3. **Dispersion déterministe par ID + pénalité M5 derrière un pair vu** : si plusieurs drones se retrouvent isolés ensemble, biaiser gauche/droite par `drone_id` et pénaliser 150–200 pas le sillage d'un pair croisé.
4. **Sortie événementielle légère** : un porteur joue naturellement le rôle de *data ferry* ; pour un explorateur découvrant une `KillZone` ou finissant une branche près du bord radio (< 200 px), un bref crochet au bord diffuse l'info à coût minime.

### À éviter
- **Guetteur / relais radio permanent** (immobilise 10 % de la flotte pour un gain faible puisque 1 pas hors zone synchronise tout).
- **Planification ILP à connectivité périodique** (coût CPU + fragilité aux retards).
- **Signaux actifs M1/M2** (déjà invalidés sur petite carte dans `docs/com_sans_radio.md`).
