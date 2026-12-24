# État de l'art & fondements théoriques : Exploration et Sauvetage par essaim de drones (jusqu'en 2026)

*Fiche issue du sous-agent recherche état de l'art du 2026-12-20. Retour au [récapitulatif général](README.md).*

> Synthèse reliant **couverture optimale sur carte connue (mCPP / VRP)** et **exploration + sauvetage sur carte inconnue**, avec transposition au cadre **Swarm Rescue** (10 drones, grandes cartes inconnues, portes dynamiques, portée radio 250 px, score dominé par le makespan du dernier blessé ramené + 97 % d'exploration).

---

## 1. Optimalité sur carte déjà connue (mCPP, Search & VRP)

Sur une carte connue modélisée en graphe pondéré $G=(V,E,w)$ avec $k$ drones et blessés $W \subset V$, la métrique temps-critique est le **makespan (min-max)** :

$$\min_{\{\pi_1,\dots,\pi_k\}} \max_{i=1..k} \operatorname{cost}(\pi_i)$$

### Formulations canoniques et complexité

| Problème | Complexité | Meilleur résultat / Ratio | Références clés |
|---|---|---|---|
| **STC** ($k=1$, grille sans trous partiels) | Polynomial $O(\lvert V \rvert)$ | Exact (optimal) | Gabriely & Rimon (2001) |
| **Chinese Postman** ($k=1$, non orienté) | Polynomial $O(\lvert V \rvert^3)$ | Exact | Edmonds & Johnson (1973) |
| **mCPP / Min-Max $k$-Tree Cover** ($k \ge 2$) | **NP-difficile** (APX-difficile) | **4-approx** multi-dépôts ; $(3 - \frac{2}{k+1})$-approx dépôt unique | Even et al. (*ORL* 2004) ; Nagamochi (2005) ; STACS (2025) |
| **MFC** (Multi-Robot Forest Coverage) | **NP-difficile** | **8-approx** du temps de couverture optimal | Zheng et al. (*T-RO* 2010) |
| **Min-Max $k$-CPP / $k$-RPP** | **NP-difficile** | **5-approx** (RPWC) ; $(3+\varepsilon)$ à $k$ fixé | Frederickson (1979) ; Gutin et al. (2014) ; Yu et al. (*MMOR* 2022) |
| **Min-Max mTSP / $N$-Path Cover** | **NP-difficile** | **4-approx** (1 dépôt) ; **7-approx** (multi-dépôts) | Arkin et al. (2006) ; Xu et al. (*IEEE TC* 2015) |
| **PDVRP / CVRP min-max** (sauvetage $C=1$) | **Fortement NP-difficile** | Recherche locale / MIP / ALNS en pratique | Toth & Vigo ; Tang & Ma (*RA-L* 2023, *T-RO* 2025) |

### Bornes inférieures utiles comme étalons sur nos benchmarks

1. **Couverture** : $T^*_{\text{expl}} \ge \max\!\left(\dfrac{\operatorname{Aire}(\mathcal{F})}{2 R_s k v},\; \max_{p \in \mathcal{F}} \dfrac{d_{\text{géod}}(r_0, p)}{v}\right)$.
2. **Blessé le plus éloigné** : $T^*_{\text{rescue}} \ge \max_{w \in W} \left(t_{\text{déc}}(w) + \dfrac{d_{\text{géod}}(w, r_0)}{v}\right)$.
3. **Charge de transport ($C=1$)** : $T^*_{\text{rescue}} \ge \dfrac{1}{k v}\left(2 \sum_{w \in W} d_{\text{géod}}(r_0, w) - \sum_{\text{top } k} d_{\text{géod}}(r_0, w)\right)$.

**Enseignement clé (carte connue)** : les partitions statiques (DARP, Voronoi) et les arbres couvrants simples (MSTC/MFC) restent sous-optimaux de 10–30 % ; l'état de l'art pratique est la **recherche locale directe sur tournées avec déconfliction** (**LS-MCPP**, Tang & Ma, *AAAI* 2024 / *IEEE T-RO* 2025) et la priorisation lexicographique des zones urgentes (**PA-MCPP**, 2026).

---

## 2. Les cinq grands courants de pensée (carte connue & inconnue)

1. **Géométrique, topologique & hiérarchique (DARPA SubT → 2026)** :
   - **GBPlanner** (Dang et al., *JFR* 2020) & **DSVP** (Zhu et al., *IROS* 2021) : planification bifocale locale + graphe topologique global.
   - **TARE / M-TARE** (Cao et al., *RSS* 2021 ; *Science Robotics* 2023) : double granularité (fin local + grille grossière globale résolue par mTSP) + stratégie *Pursuit* pour synchroniser sous comm limitée.
   - **RACER** (Zhou, Xu & Shen, *IEEE T-RO* 2023, *Best Paper*) : grille hiérarchique (*hgrid*) + **négociation asynchrone par paires (CVRP)** lors des rencontres radio.
   - **C²-Explorer** (Boyu Zhou / STAR Lab, *IROS* 2026) : successeur de RACER, ajoute la **contiguïté spatio-temporelle** dans l'allocation pour supprimer la fragmentation et le ping-pong inter-zones.
2. **Frontières + utilité & théorie de l'information** :
   - **Yamauchi (1997)** (plus proche frontière) → **Burgard et al. (*T-RO* 2005)** (décote d'utilité près des cibles des pairs) → **FUEL** (Zhou et al., *RA-L* 2021 : frontières incrémentales + ATSP global anti-oscillation) → **DP-GMM / Concave-Hull gain (2025–2026)** évitant les faux gains derrière des obstacles fins ou portes fermées.
3. **Marchés, enchères & consensus distribué** :
   - **SSI Auctions** (Koenig et al., 2006) : coût marginal d'insertion dans la tournée.
   - **CBAA / CBBA** (Choi et al., *T-RO* 2009) → **ACBBA** (Johnson et al., 2011) → **PI / HIPC / CF-CBBA (2024–2025)** : résistent à l'asynchronisme et aux partitions radio par horodatages et rebroadcast sélectif, complétés en comm courte portée par négociation par paires + CRDT/gossip.
4. **Planification conjointe Exploration + Transport (Search & Rescue)** :
   - **Arbitrage makespan** : si un drone libre tombe sur un blessé loin de la base, le ramener immédiatement économise un trajet aller complet ($d$ au lieu de $2d$). Sur un **cluster de plusieurs blessés**, diffuser vite les positions pour paralléliser les allers-retours.
   - **Chaînes de relais (*Bucket Brigade*)** (Pini et al., 2013/2014 ; Pitonakova et al., 2017) : rentables surtout en congestion extrême, dérive forte ou flotte hétérogène ; sur drones homogènes rapides, une chaîne rigide immobilise des drones et dégrade le makespan — privilégier le **transport direct + relais uniquement opportuniste** (et les porteurs comme **mules de données** gratuites).
   - **Taille de carte inconnue** : interdit les découpages fixes a priori ; impose un graphe/grille extensible + équilibrage dynamique des frontières actives.
5. **Apprentissage (MARL, GNN, Attention/Transformers, Diffusion — 2023–2026)** :
   - **ARiADNE** (Cao et al., 2023–2024), **IR²** (Tan et al., *IROS* 2024 : rendez-vous implicite par DRL+Attention, −6,6 % à −34,1 % de distance vs Pursuit), **MARVEL** (*ICRA* 2025), **DARE** (*ICRA* 2025, Diffusion Policy), **CogniPlan** (*CoRL* 2025, inpainting génératif de l'inconnu), **GRATE** (*ICRA* 2026) / **ORION** (*RA-L* 2026).
   - **Bilan lucide** : prometteur au niveau décision haut niveau sur graphe creux, mais fragile en généralisation OOD (grandes cartes cachées, portes dynamiques, crédit retardé sur 5000 pas, garantie stricte des 97 % et budget CPU sans GPU).

---

## 3. Ce qui gagne en pratique aujourd'hui et transposition directe à Swarm Rescue

L'état de l'art pratique (2024–2026) repose sur une **architecture hybride hiérarchique en 3 couches** : (1) double granularité (local fin + graphe topologique/régions compact), (2) allocation min-max par enchères/VRP par paires avec **contiguïté** (C²-Explorer / ACBBA), (3) gossip horodaté CRDT + synchronisation opportuniste par les mules de données.

### 7 principes directement transposables à `agent_slam` (grandes cartes + portes + radio 250 px)

1. **Exploiter le graphe des régions partagé (`semantic_regions.py`) comme couche globale (type RACER / C²-Explorer)** : allouer des **régions / grappes contiguës** plutôt que des frontières isolées (réduit le ping-pong inter-ailes et la ré-exploration sur `MapGrande01`).
2. **Allocation conjointe min-max + contiguïté sur `AuctionBase`** : intégrer dans une même enchère (type SSI/CBBA sur tournée courte) le coût de tournée vers plusieurs cibles + bonus de contiguïté (finir une pièce/branche avant d'en sortir) + priorité blessés.
3. **Éliminer le « syndrome des derniers 5 % » (seuil 97 %)** : pénaliser la sortie d'une région contenant encore une micro-frontière accessible localement, et planifier les frontières résiduelles par un **ATSP / 2-opt léger** (type FUEL) plutôt qu'un glouton 1-pas.
4. **Portes dynamiques = arêtes temporisées avec TTL de ré-inspection** : exploiter `cov_t` et `wall_seen` dans le graphe topologique pour replanifier une ré-visite des murs/passages anciens (sans jamais geler définitivement une frontière potentielle jusqu'au pas de la dernière porte).
5. **Mules de données gratuites + alerte cluster** : les porteurs traversant vers la base synchronisent naturellement carte et blessés grâce au bus `net.py` ; si un drone libre n'a plus de frontière locale, un *Pursuit* court vers un carrefour/pair non synchronisé peut récupérer les découvertes lointaines.
6. **Transport direct par défaut, relais opportuniste seulement** : ne pas immobiliser de drones en chaîne rigide ; évaluer les poses/signes uniquement quand ils économisent réellement de la ré-exploration sur grande carte.
7. **Pas de MARL end-to-end pour la soumission** : garder une base algorithmique déterministe, complète (garantit > 97 %) et rapide sur CPU ; réserver l'apprentissage/optimisation boîte noire (CMA-ES / bayésien) au calibrage des poids de coût si besoin.
