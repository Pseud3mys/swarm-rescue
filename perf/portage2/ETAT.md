# Portage à plusieurs : état (tenu à jour à chaque pause bilan)

But : 2 drones (ou plus) tirent le même blessé, surtout en fin de partie quand beaucoup de drones sont libres.
Méthode demandée : fusion de saisie efficace, qui passe partout (couloirs étroits, rotations, lâcher / reprise,
collisions). Pas de méthode retenue avant de l'avoir vue passer sur toutes les cartes de test.

## Faits établis (lus dans le code, 2026-12-10)
- Le simulateur **autorise** plusieurs saisies du même blessé : `Grasper.max_grasped=1` limite un drone à 1 blessé,
  pas un blessé à 1 drone ; `wounded.grasped_by` est une liste. `rescue_center.activate` répartit la récompense
  (1 / nb de porteurs) et libère tous les porteurs. Une saisie à deux est déjà arrivée par accident (F02,
  `MECANISMES.md`, « Même blessé, deux pistes »).
- Liaison : un `PivotJoint` par drone, au point 0,3 x drone + 0,7 x blessé à l'instant de la saisie. Lâcher = ne
  retire que sa liaison, l'autre continue de tenir.
- Le sémantique donne `grasped` (blessé tenu par quelqu'un) : un second drone peut le voir.
- Physique : drone 50 kg, blessé 100 kg, force par drone 0,55 x 50. Accélération par commande : 1 porteur 0,183
  (masse 150) -> vitesse max 3,6 px/pas ; **2 porteurs 0,275 (masse 200) -> 5,5 px/pas (+53 %)** ; 3 : 6,6 ;
  4 : 7,3 ; à vide 11. Donc 2 porteurs ne vont pas 2 fois plus vite : environ 1,5 fois.
- Score vitesse = 10 x (limite - dernier pas) / limite, seulement si tout est sauvé et exploration > 97 %. Gagner
  100 pas sur une limite de 7200 = 0,14 point. Le gain réel dépend de la durée du dernier trajet.
- `true_position()` etc. sont interdits dans `control()` : l'agent réel doit rester sur GPS / boussole / odomètre.
  Le banc lit le corps physique hors de `control()` (mesure seulement).

## Banc : `perf/portage2/lab.py`
Cartes : libre, droit (88 px), zig (créneaux), épingle (demi-tour), coude, porte (mur mince). Largeur réglable.
Politiques : `perf/portage2/policies.py` (`tandem` = la méthode retenue, `pair` et `multi` = essais écartés).

## Approches à comparer (liste vivante)
A. **Tandem sur le chemin** : meneur devant, suiveur derrière le blessé, tous deux sur la même ligne de chemin
   (suiveur à s_blessé - d). Tient dans un couloir d'un drone de large.
B. **Côte à côte** : deux drones devant, le blessé derrière. Gagne en stabilité en ligne droite, ne passe pas les
   couloirs étroits.
C. **Meneur + suiveur esclave** : le suiveur recopie la vitesse du meneur + rappel de formation (pas de
   planification propre).
D. **Dégradation** : le suiveur lâche avant un passage trop étroit ou un virage serré, rejoint en tête, reprend
   après. Toujours possible car lâcher ne casse pas la prise du meneur.
E. **Poussée** : le suiveur pousse par derrière (même liaison, juste position inverse).

## Géométrie de la liaison (mesurée avec `lab.py`, TRACE=n)
- `PivotJoint` posé à 0,3 x (drone) + 0,7 x (blessé) : **à 8 px du centre du blessé**, et **à 19 px du centre du drone,
  devant lui dans son axe** (le drone saisit en regardant le blessé). Le drone est donc un **levier rigide de 19 px**
  autour de son attache : sa position par rapport au blessé est fixée par son **cap**. Le centre du drone est à
  `attache - 19 x u(cap)`.
- Coque de collision d'un drone : polygone d'environ 25 px de côté (diagonale 35). Deux drones à moins de ~35 px se
  touchent selon leur orientation. Dégât : 1 point de vie par contact, au plus un tous les 30 pas par drone
  (`COLLISION_DAMAGE_COOLDOWN_STEPS`). Un contact permanent coûte donc 1 point par 30 pas et par drone.
- La rotation est une consigne de vitesse angulaire écrasée à chaque pas, mais la liaison la contrarie : un cap
  incompatible avec la géométrie de saisie ne se tient pas (±22° d'écart permanent observé).
- **Valeur d'un contact** : 1 point de vie = 20 / (10 x 40) = 0,05 point de score ; 100 pas gagnés sur une limite de
  7200 = 0,14 point. Il faut **zéro contact récurrent** : sinon le gain disparaît.

## Méthode retenue pour l'instant : « train articulé » (politique `tandem`, `perf/portage2/policies.py`)
Deux drones en file, le blessé au milieu (meneur 27 px devant, suiveur 27 px derrière, liaisons alignées).
1. **Cap** : chaque drone regarde toujours le blessé (le levier de 19 px reste aligné sur l'attache).
2. **Meneur** : suit le chemin depuis SA position (écart latéral seulement, jamais « reste à 30 px devant le blessé
   le long du chemin » : cela annule sa vitesse dans un virage et bloque la chaîne).
3. **Suiveur** : pousse **seulement le long de son levier** (composante radiale vers le blessé), donc sans couple
   parasite ; il reste utile dans les virages.
4. **Détachement** (idée de l'utilisateur : se déconnecter pour les manœuvres difficiles et se reconnecter après) :
   le suiveur **lâche** si le blessé n'avance plus (moins de 6 px en 30 pas), s'il y a un choc, ou si le chemin fait
   un demi-tour net (>= 140° sur 190 px, `TDET=2.4`) ; il suit à 90 px et **reprend par l'arrière en mouvement** quand
   la route est redevenue droite (virage cumulé < 0,6 rad sur 240 px). Le meneur continue seul.
5. **Fin** : le meneur arrive au centre avant le blessé et le bloque : il **lâche à 75 px de la fin** et se range sur
   le côté, le suiveur finit de pousser.
6. Approche en deux temps pour saisir (point d'attente à 70 px sur le rayon voulu, puis glissement radial à 25 px).

## Mesures avec les VRAIS capteurs du simulateur (2026-12-10)
Les lois de commande ne lisent plus que `measured_gps_position`, `measured_compass_angle`, `measured_velocity`, le
sémantique et l'état publié par les porteurs (radio) ; la vérité ne sert qu'aux mesures. Point appris : le sémantique
**cache le blessé que l'on tient** (`invisible_grasped`) : un porteur déduit sa position de sa pose et de son cap
(blessé à 27,7 px dans l'axe) ; avant la saisie il le voit (distance à la surface + 12 - 2,5 px, angle à 10° près).
« arrivée » = pas entre le départ du portage et le blessé à moins de 45 px de la fin du chemin.
| carte | 1 drone | 2 drones | gain | vie perdue à 1 / 2 |
|---|---|---|---|---|
| couloir droit 88 px | 239 | 170 | -29 % | 0 / 0 |
| pièce ouverte, 2 virages de 35° | 265 | 201 | -24 % | 0 / 0 |
| coude 90° | 351 | 273 | -22 % | 0 / 0 |
| créneaux (virage tous les 110 px) | 558 | 521 | -7 % | 0 / 0 |
| épingle (demi-tour, murs de 42 px) | 417 | 354 | -15 % | **11** (835 chocs) / 0 |
| rejoindre en mouvement (assistant parti 200 px derrière) | 224 | 201 | -10 % | 0 / 0 |
Zéro choc entre drones partout. (Seed 0.) Avec la pose vraie (sans bruit) les gains étaient de 22 à 24 % partout sauf l'épingle.

### Vidéos : une partie à 2 drones par situation, chacune sur un autre seed (2026-12-10)
`python perf/portage2/make_videos.py` -> `debug_export/portage2/videos/*.mp4` (hors git).
| vidéo | seed | arrivée (seed 0) | vie minimale (40) | chocs mur | détachements |
|---|---|---|---|---|---|
| 1_straight | 1 | 168 (170) | 40 | 0 | 0 |
| 2_soft_bends | 2 | 195 (201) | 40 | 0 | 0 |
| 3_corner | 3 | 273 (273) | 40 | 0 | 0 |
| 4_zigzag | 4 | 529 (521) | 40 | 0 | 1 |
| 5_u_turn | 5 | 359 (354) | 40 | 0 | 1 |
| 6_join | 6 | 206 (201) | 40 | 0 | 0 |
| 7_narrow_straight (48 px) | 7 | 220 (pas de référence) | **39** | **23** | 1 |
Les résultats tiennent d'un seed à l'autre. Le couloir droit de 48 px passe mais **pas proprement** : 1 pv perdu, un
détachement, 220 pas contre 170 en 88 px. Aucune mesure à 1 drone en 48 px : le gain y est inconnu.

## Ce qui a été essayé et abandonné ou réglé en route
- Deux drones côte à côte (V) : contacts permanents (les attaches imposent 30 px d'écart, les coques en font 25 de
  côté en diagonale 35).
- Filtre « le suiveur ne pousse que si son levier est aligné » : pire (1222 chocs dans l'épingle).
- Détachement réactif sur choc seul : perd presque tout le gain (créneaux -5 %) ; reprise rapide dans un virage
  étroit : plus de chocs que de pas gagnés. Règle retenue : **en couloir étroit avec virages, ne pas porter à deux**
  (64 px, créneaux : 130 pas gagnés = 0,18 pt, 4 pv perdus = 0,2 pt) : le suiveur reste détaché et ne reprend que sur
  une ligne droite (virage cumulé < 0,6 rad sur 240 px).
- Détachement prévu pour virage net >= 140° sur 190 px (`TDET=2.4`) : avec les vrais capteurs, la chaîne se replie
  dans les demi-tours (écart 55 -> 28 px, 98 contacts) ; détacher avant évite tout contact pour un gain déjà nul là.
- Le suiveur détaché doit suivre le CHEMIN depuis sa position (sinon il coupe les coins) ; le chemin est prolongé
  vers l'arrière (un assistant en retard est « avant le début »).

## 3 et 4 drones : pas de gain (calcul puis banc)
Vitesse max = (force utile) / (masse totale) / 0,05. Seuls 2 drones peuvent être dans l'axe (devant, derrière) ; un
drone ne peut saisir que le blessé, jamais un autre drone. Les autres doivent s'écarter d'au moins 42° (sinon leurs
coques de 25 px se touchent), et leur poussée est réduite du cosinus.
| configuration | force utile | masse (kg) | vitesse max (px/pas) | gain |
|---|---|---|---|---|
| 1 drone | 1,00 F | 150 | 3,67 | x1,00 |
| **2 en file** | 2,00 F | 200 | **5,50** | **x1,50** |
| 3 (1 devant + V derrière) | 2,49 F | 250 | 5,47 | x1,49 |
| 4 (V devant + V derrière) | 2,97 F | 300 | 5,45 | x1,49 |
| 3 ou 4 en vraie file (impossible) | 3 F / 4 F | 250 / 300 | 6,60 / 7,33 | x1,8 / x2,0 |
Banc, pièce ouverte (politique `multi`) : 3 drones 202 pas (contre 191 à 2) avec **698 contacts et 6 pv perdus** ;
4 drones 240 pas, **7292 contacts, 22 pv perdus**, blessé non sauvé. **Conclusion : s'arrêter à 2 porteurs.** Un 3e
drone ne servirait qu'à remplacer un porteur (relais), pas à aller plus vite.

## Estimation du gain réel (étape 0 du plan)
Aide au repos et au courant par radio (250 px) : environ **128 pas, 0,2 point** sur les 8 parties de l'agent actuel
(sans relais), optimiste. Détail et limites : `PLAN_AGENT.md`, « Résultat de l'étape 0 ».

## À faire
1. Intégration dans l'agent réel : plan dans `PLAN_AGENT.md`, **à valider par l'utilisateur avant de coder** (c'est un
   changement de comportement collectif).
2. Banc, restent : couloirs étroits (48-70 px) avec référence à 1 drone, blessé près d'un mur, zones sans GPS,
   pertes de radio.

## Journal
- 2026-12-10 : lecture des docs et du code, relance horaire installée. Banc `lab.py` + `policies.py` écrits.
  Découverte de la géométrie du levier (cap = position). File + poussée radiale + détachement : passe droit, porte,
  coude, créneaux, épingle sans choc entre drones.
- 2026-12-10 (suite) : tableau complet du banc ; détachement prédictif remplacé par détachement sur constat
  d'échec ; 3 et 4 drones étudiés (calcul et banc) : aucun gain, des chocs ; décision : 2 porteurs au plus.
- 2026-12-10 (suite 2) : rejoindre en mouvement validé ; couloirs étroits (règle : pas de portage à deux avec virages
  < 75 px) ; politique réécrite sur les vrais capteurs du simulateur ; tableau à jour ci-dessus. Vidéos demandées en
  fin de travail : `perf/portage2/make_videos.py` (cartes de test du banc).
- 2026-12-10 (suite 3) : 7 vidéos sur 7 seeds, plan d'intégration écrit, commit.
