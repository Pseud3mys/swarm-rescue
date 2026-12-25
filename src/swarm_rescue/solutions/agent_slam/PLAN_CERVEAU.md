# agent_slam : premier cerveau d'essaim

> **Archive (2026-12-18).** Plan du 11/12, réalisé : il reste deux cerveaux, `enchere` (production) et `solo` (bancs). Les fichiers
> `brains/essai.py` et `brains/essaim.py` cités plus bas ont été supprimés ; `comm_map.py` est remplacé par `net.py`. Point d'entrée : `docs/README.md`.

Plan écrit le 2026-12-11, décisions prises le même jour (fin du document).

## Ce que tu as demandé

1. Une base qui ne décide rien, et un cerveau qu'on peut changer.
2. Un premier cerveau : une exploration en essaim très bonne.
3. Il gère les zones sans radio et les zones mortelles, avec une radio limitée à 250 px.
4. Des frontières bien détectées et bien réparties entre drones.
   On s'inspire de l'ancien agent et du modèle, en corrigeant les défauts de chacun.
5. Une com de bas niveau propre : partage et fusion de la carte, blessés, le reste.
   La com actuelle de la carte est vieille et a des bugs.
6. Le cerveau a son propre canal de com, en plus.
7. La base sait faire « va explorer telle frontière ». Le cerveau gère le reste.
8. Un blessé posé sert de message : posé à l'entrée d'une salle ou au bord d'une zone, il dit « derrière, c'est
   fini ». Il n'y a pas besoin de se croiser.
9. Le capteur sémantique dit si un blessé est déjà porté. Un drone qui voit un blessé porté sait qu'un autre drone est
   dans les parages. Il cherche à le rejoindre plutôt que de réexplorer ce que l'autre a vu.

## Cadre

- Un essaim, c'est 10 drones en général. Bancs et budget se mesurent à 10.
- Budget : 0,2 s par pas pour le simulateur et les 10 drones, soit moins de 20 ms par drone pour tout.

## Ce que j'ai trouvé en lisant

- `drone.py` n'envoie rien : `define_message_for_all` renvoie `None`. La com de carte ne tourne que dans le banc
  `perf/slam/multi_bench.py`.
- Le SLAM tourne dans `control`. Un paquet fabriqué là part avec un pas de retard (`docs/radio.md`, § 2).
- Ni les blessés, ni l'état des drones, ni le centre de secours ne circulent.
- `brain.py` mêle mission, zones, sémantique et lecteur de signes dans un seul objet.
- `tracks.py` jette toute détection de blessé porté (`grasped > 0.5`).
- Les frontières de `route.py` comptent la largeur de la frontière (6 cases au moins), pas ce qu'il y a derrière.
  L'entrée d'une salle vue en biais est ignorée. Une ombre de quelques cases compte.

### Défauts de la com de carte relevés à la lecture

| Où | Défaut | État |
|---|---|---|
| `comm_map.Comm.publish` | un seul compteur de révisions pour les deux flux, d'où des trous dans chaque flux | corrigé (`net.py`) |
| `comm_map` | résumé limité à 16 drones (`MAX_ORIGINS`) | corrigé (`net.py`) |
| `comm_map` | relais : tous renvoient la même donnée à un voisin en retard (38 000 doublons sur un banc en clique) | corrigé : relais désigné, 0 doublon |
| `slam.take_dirty` | une seule liste de cases changées pour la route et la sémantique : la sémantique recalculait tout | corrigé : une liste par lecteur |
| `slam.render_map` | carte entière refaite plusieurs fois par pas | corrigé : cache par pas |
| `map_events._watch_openings` | âge des murs compté en rendus, pas en pas | corrigé : en pas ; `open_age` 100 pas |
| `slam_comm.comm_in` | la révision d'une correction plus récente redescendait | corrigé |
| `slam_comm.render_map` | une sous-carte reçue est décompressée à chaque correction de pose : pics de calcul | ouvert |
| `slam_comm.remote_placement` | une sous-carte reçue pèse autant que les miennes, même si son drone est mal recalé (f01) | ouvert |
| `slam_comm.offset_at` | cache refait seulement quand le nombre de sous-cartes reçues change | ouvert |
| `slam_comm` | code coupé des étapes 4c.3 et 4d encore mêlé au reste | ouvert |
| `semantic_comm.comm_in` | le bloc « le plus renseigné » gagne même s'il est plus vieux : f01, 40 % d'identifiants communs | ouvert (étape 2) |
| `semantic_comm` | points « dans la zone » gardés sans limite | ouvert |
| `slam_comm.comm_in` | corrections d'une sous-carte reçue comparées par révision d'un flux à l'autre (un compteur par flux depuis `net.py`) : des corrections ignorées pour de bon, sous-cartes mal placées | corrigé : pas de publication du propriétaire |
| `zones._silences` | silence jugé sur la distance à ma position du moment : un soupçon à chaque drone sorti de portée que je suivais | corrigé : distance quand je l'ai entendu |
| `zones._wrecks` | tout drone immobile 40 pas = épave possible (drones en attente) | corrigé : preuve de vie (balise, position relayée) |
| `semantic._window` | fenêtre sans mur : distance infinie, largeurs infinies | corrigé : bornée |

| `config.comm_budget` | 4000 octets par paquet : un drone qui revenait avec sa carte mettait des dizaines de pas à la passer | corrigé : sans plafond, puis champ supprimé (la radio n’a pas de budget) |
| `map_events._hide_bodies` | cases noires sous un blessé laissées par une sous-carte reçue (blessé inconnu de moi) | corrigé : blessés de la mémoire partagée cachés aussi |
| `map_events._hide_rescue` (retiré) | murs (190 cases noires de 3 px sur 262 connues, MapMedium02, 5 drones, 200 pas) sur le centre de secours : rayons hors des ±5,5° du sémantique, sous-cartes reçues | remplacé (2026-12-11) : comme l'agent swarm, le centre est gravé comme un mur dans la carte des drones (fermé : aucune frontière dedans) ; seule la vue de debug ne l'affiche pas (slam_view.py). Effacement, contour partagé par radio, obstacle de route et calque de frontières retirés |

Repris de swarm le 2026-12-11 (demandé) : sens de circulation dans la passe 2 de la route (`route._lanes`,
`_lane_dev`, comme `swarm/pathing._lanes`) : dans un passage où deux drones tiennent côte à côte, chacun roule à 22 px
à droite du milieu ; `RoutePlanner.lanes = False` pour revenir à avant. Mission « rentrer » qui réussit toujours
(`Body.go_home` : base, plus large, sinon le chemin par lequel je suis venu) : un drone sans mission va à la base.

La radio du simulateur ne perd rien et n'a pas de limite de taille : les défauts restants sont d'usage ou
d'assimilation, pas de réception. Ajout : `slam.wall_seen`, dernier pas où chaque case mur a été vue (pour savoir
plus tard où chercher une porte).

### Défauts de l'ancien agent et du modèle, et ce qu'on en fait

| Défaut | Vu dans | Ce qu'on fait |
|---|---|---|
| Plusieurs drones partent vers la même frontière, chacun hors de portée du précédent | modèle (`VERSIONS.md`, grande carte) | réservations relayées par tous, avec un bail |
| Les groupes radio changent d'un pas à l'autre, l'affectation saute | modèle (`explorer`, hongrois par groupe) | chacun choisit pour lui avec les réservations ; garder sa cible sauf nettement mieux |
| Petite frontière devant une grande salle ignorée | modèle avant `fmin`, `route.py` aujourd'hui | juger l'inconnu derrière la frontière, pas sa largeur |
| Ombres et coins qui font repartir un drone pour rien | ancien agent (`docs/probleme_petits_restes.md`) | ombre d'un blessé connu et du centre de secours retirée ; frontière atteinte qui reste : bannie pour ce drone |
| On quitte une salle sans finir ses bouts de frontière | modèle (points 2 et 3) | petit bonus pour finir sa région ; essais `fbr` du modèle ratés, donc pas de règle dure |
| Pénalités symétriques : deux drones quittent la même cible ensemble | ancien agent, mode plan | règle à un seul élu : le moins cher garde, l'autre cède |
| 41 % des pas vers une frontière déjà vue par un autre | modèle, grande carte | signes « fini » et « quelqu'un est là » |
| Une branche finie n'est connue que par radio | tous | blessé posé comme signe |
| Blessé emporté : sa vieille annonce « libre » reste en fantôme (fusion par position seule) | agent_slam `world.py` | ancre publiée avec l'annonce d'un blessé en mouvement : les annonces libres plus anciennes à moins de `GATE` de l'ancre tombent dans son groupe |

## Architecture visée

```
drone.py         capteurs -> Frame ; SLAM et radio dans define_message_for_all ; cerveau et commande dans control
body.py          la base : SLAM, route, conduite, main, sémantique, zones, lecteur de signes, com, mémoire partagée
                 missions simples : explorer(point), aller(point), prendre(blessé), livrer, poser(point, mur), rentrer, suivre(drone)
net.py           com de bas niveau, remplace comm_map.py
world.py         mémoire partagée : blessés, drones, centre de secours, épaves
frontiers.py     frontières et ce qu'il y a derrière
brains/          un cerveau par fichier, choisi par son nom
   solo.py       la mission d'aujourd'hui (brain.py), pour les bancs à un drone
   essaim.py     le nouveau cerveau
```

Le cerveau ne lit que des faits de la base et donne une mission. Il publie ses propres données sur son canal.
`brain.py` reste comme raccourci pour les bancs actuels (`hand_bench`, `wall_bench`, `zone_bench`, `traffic_bench`).

## Ce qui va dans l'agent, ce qui va dans le cerveau

Règle : l'agent dit ce qui est et sait faire. Le cerveau choisit. Un autre cerveau doit pouvoir tout réutiliser de
l'agent sans rien y changer.

### Dans l'agent (ce qui complète la base)

| Quoi | Pourquoi dans l'agent |
|---|---|
| Com de bas niveau : paquets, relais, résumés, balise des voisins | utile à tout cerveau |
| Transport du canal du cerveau | l'agent porte les données, sans les comprendre |
| Ce que les autres ont reçu de moi | un fait de la com |
| Carte, sémantique et bords de zone partagés | des faits |
| Mémoire partagée : blessés et leur état, drones, centre de secours, épaves | des faits |
| Blessé porté vu (piste prise par un autre, observation gardée) | un fait du capteur |
| Zones : passages sans radio ou sans GPS, épaves, interdits dans la route | des faits, et la sécurité du drone |
| Frontières : détection, ce qu'il y a derrière, point visé, coût depuis moi | des faits ; le cerveau peut retirer des régions |
| Régions derrière un passage, et frontières qui y restent | un calcul sur la sémantique |
| Nom d'un blessé collé, lu dans la carte | un fait ; le sens du nom est au cerveau |
| Coût du retour à la base | un fait |
| Missions simples : explorer un point, aller, prendre, livrer, poser contre un mur, rentrer, suivre un drone, attendre | des savoir-faire |
| Blocage, échec d'une mission, frontière atteinte qui ne disparaît pas | l'agent les signale et les bannit pour lui |

### Dans le cerveau d'exploration

| Quoi | Pourquoi dans le cerveau |
|---|---|
| Réservations : contenu, bail, règle du seul élu | un choix de coordination |
| Choix de la frontière : coût, écart aux autres, garder sa cible, finir sa région | le cœur de la stratégie |
| Bail long avant d'entrer dans une zone sans radio | une stratégie |
| Blessés : qui prend, quand, explorer ou porter | un arbitrage |
| Signe : quand le poser, à quel lieu, ce qu'il veut dire | le sens du message |
| Lecture d'un signe : régions déclarées finies, partagées sur son canal | le sens du message |
| Blessé porté vu : rejoindre l'autre drone ou pas | une stratégie |
| Reprise des blessés posés | un arbitrage |
| Fin de partie : quand rentrer | un arbitrage |

## Les étapes

Chaque étape : relire le code listé, coder, banc court sans fenêtre, une partie, commit.
Une étape qui change le comportement collectif se valide avec toi avant d'être codée.

### Étape 0. Base et cerveau séparés

**Intention** : changer de cerveau sans toucher à la base. Le comportement d'un drone seul ne change pas.

- `Body` reprend de `brain.py` tout ce qui n'est pas une décision.
- `SoloBrain` reprend `Brain._decide`.
- Le SLAM passe dans `define_message_for_all`. La commande reste dans `control`.
- Vérification : `hand_bench` et `wall_bench` donnent les mêmes chiffres qu'avant.

À relire :
- `agent_slam/brain.py` en entier
- `agent_slam/drone.py`
- `agent_slam/base.py` : `Navigator.update`, `replan`, `set_goal`, `command`
- `agent_slam/handling.py` : `Hand.take`, `deliver`, `drop_at`, `step`
- `perf/slam/hand_bench.py`, `perf/slam/wall_bench.py`, `perf/slam/zone_bench.py` : ce qu'ils lisent du cerveau
- `simulation/gui_map/gui_sr.py` : `on_update`, ordre des appels

### Étape 1. Com de bas niveau refaite (`net.py`), agent

**Intention** : une donnée publiée par un drone arrive chez tous ceux qu'un chemin de radio relie, sans perte, au plus
vite, et sans pic de calcul.

- On garde le principe qui marche : propriétaire, révision, résumé, relais par tous.
- Un compteur par flux, pas de limite de 16 drones.
- Trois flux par priorité : état et blessés, puis sémantique et corrections, puis sous-cartes.
- Pour chacune de mes données, savoir si un autre drone l'a reçue (résumés des voisins). Sert aux signes (6b).
- Une balise directe dans chaque paquet : position, vitesse, porte ou non. Elle sert aux voisins et au crochet
  `Zones.heard`.
- Paquet figé, jamais vide, construit dans `define_message_for_all`. Une épave ne plante pas.
- Corriger les défauts du tableau plus haut, une fois confirmés au banc.
- Banc : `multi_bench.py` porté sur `net.py`, mêmes chiffres ou mieux. Puis une partie à 10 drones.

À relire :
- `agent_slam/net.py` en entier (`comm_map.py` supprimé, dans git avant l'étape 1)
- `agent_slam/slam_comm.py` : `comm_out`, `comm_in`, `remote_placement`, `offset_at`, `_remote_L`
- `agent_slam/slam.py` : `render_map`, `_plaque`
- `agent_slam/semantic_comm.py` en entier
- `perf/slam/multi_bench.py` : la boucle de rejeu
- `swarm/comms.py` : `Gossip._lagging`, `build_packet`, `_fair_share`
- `simulation/drone/communicator.py`, `simulation/simulation_stepper.py` : `_transmit_messages`

### Étape 1b. Agent de test : exploration en essaim simple (`brains/essai.py`), cerveau

**Intention** (demande du 2026-12-11) : voir la com et l'agent tourner en essaim avant de construire le vrai cerveau.

- Chaque drone annonce sa cible sur le canal du cerveau. Une frontière annoncée par un autre n'est prise que si je suis
  nettement moins cher ; à égalité, le plus petit identifiant.
- Pas de blessés.
- Un drone sans frontière attend sur place tant qu'un autre explore encore.
- L'essaim a fini quand ma carte (faite de celles de tous) n'a plus de frontière et que personne n'annonce de cible :
  chacun rentre à la base.
- Une frontière atteinte (ou le bout de sa route) qui reste frontière est fermée ; les points fermés partent avec
  l'annonce. Sans ça, un reste invisible gardait un drone en exploration et l'essaim ne finissait jamais (partie du
  2026-12-11 : 97 % exploré au pas 750, toujours un drone en « explore » au pas 1500).
- Vidéos sans zones sur MapMedium02 : simulateur (`swarm_bench.py --video`) et écran de debug
  (`swarm_bench.py --debug-video`, `perf/slam/slam_view.py`).

Écran de debug (`perf/slam/slam_view.py`) : la vue de l'agent swarm (`solutions/debug_view.py`, même fenêtre, même
dessin par morceaux) branchée sur agent_slam. Agent et cerveau en tête. Carte la mieux renseignée de l'essaim, vrais
murs pas encore posés, routes large et fine, buts, états, liens radio entendus, blessés suivis, passages, zones ; un
panneau par drone. Coût : environ 80 ms par pas, surtout la capture de la fenêtre.

À relire :
- `agent_slam/brains/solo.py`, `agent_slam/body.py`
- `agent_slam/route.py` : `frontiers`
- `agent_slam/net.py` : `publish`, `take_new`

### Étape 2. Mémoire partagée (`world.py`), agent

**Intention** : tous les drones ont la même liste de blessés, avec leur état, et savent où sont les autres.

- Blessés : position, fixe ou mobile, libre, tenu, posé, sauvé. Un blessé sauvé ne revient pas par un vieux message.
- Drones : dernière position et mission connues, directes ou relayées, avec leur âge.
- Centre de secours vu par un autre.
- Épaves confirmées : partagées, interdites dans la route de tous.
- Crochet `Zones.missing` : un drone dont on n'a plus aucune nouvelle depuis longtemps.

À relire :
- `agent_slam/tracks.py` : `Track`, `Tracker.update`, `wounded`
- `agent_slam/zones.py` en entier
- `agent_slam/handling.py` : `_follow`, `_let_go` (états tenu, sauvé, posé)
- `swarm/brain_zones.py` : `_watch_silences`, `_detect_kills`, `_alive_at`

**Fait (2026-12-11)** : `world.py` (publie ma position tous les 10 pas, mes pistes de blessés à chaque changement,
le centre de secours, les épaves confirmées ; fusion déterministe à moins de 40 px, « sauvé » l'emporte, la plus
récente donne l'état). Branché dans `body.py` : centre de secours d'un autre repris, épaves des autres interdites dans
la route, crochets `Zones.missing` (drones sans nouvelle depuis 60 pas), `Zones.news` (un soupçon tombe quand le drone
donne des nouvelles relayées), `Zones.alive` (preuve de vie relayée). Pas encore lu par un cerveau (étape 5).

### Étape 3. Blessé déjà porté (`tracks.py`), agent

**Intention** : savoir qu'un blessé est pris par un autre, et qu'un autre drone est là.

- Une détection « porté » n'est plus jetée.
- La mienne, à moins de 50 px de moi quand je porte, est ignorée.
- Sinon : la piste du blessé est marquée prise par un autre, et l'observation (pas, position) est gardée.

À relire :
- `agent_slam/tracks.py` : `Tracker.update`, la boucle des détections
- `agent_slam/drone.py` : colonne `grasped` du sémantique
- `agent_slam/slam.py` : appel de `tracker.update`

**Fait (2026-12-11)** : `Tracker.update(..., carrying)`, `Track.taken`, `Tracker.carried_seen` ; état « pris »
publié par `world.py` ; `Body.wounded` ne propose plus un blessé porté par un autre. Chaque piste a un `id` stable.
**Revu (2026-12-11, demande)** : un blessé vu porté est ignoré comme avant (il fait partie de son porteur), sans piste
« pris » ; sa vieille piste libre la plus proche (< 80 px) est effacée, et world.py publie « oublie ».

### Étape 4. Frontières (`frontiers.py`), agent

**Intention** : une frontière compte si elle ouvre sur de l'inconnu où tient un drone ou un blessé, quelle que soit sa
largeur. Sa valeur est ce qu'on verra en y allant.

- Inconnu profond : à plus de 16 px des murs connus. Une frontière compte si l'inconnu derrière en a assez.
- Ombre d'un blessé connu et du centre de secours : comptée comme vue.
- Rien dans une zone interdite ni dans une branche finie.
- Une longue frontière est coupée en morceaux de 60 px, pour plusieurs drones.
- Point visé : la case la moins chère du morceau.

À relire :
- `agent_slam/route.py` : `frontiers`, `_clusters`, `_costs`, `nearest_reachable`, `set_zones`
- `swarm/pathing.py` : `PlanGrid.frontiers`
- `perf/modele/exploration.py` : `frontieres`, `poches`
- `agent_slam/explore.py` : banc d'exploration d'un drone seul

**Fait (2026-12-11)** : `frontiers.py` (`Body.frontiers()`), utilisé par le cerveau de test. Pas encore : branche
finie (étape 6). Mesure, 5 drones sur MapMedium02 sans zones, 150 pas : 30 % exploré avant (2 à 3 frontières sur
la carte, trois drones sur cinq en attente), 76 % après.

### Étape 5. Répartition et zones (`brains/essaim.py`), cerveau

**Intention** : chaque frontière a un seul drone, les drones s'écartent les uns des autres, rien ne saute d'un pas à
l'autre, et tout marche quand la radio manque.

- Chaque drone publie sa réservation : sorte, cible, coût, pas. Relayée par tous, avec un bail.
- Une frontière réservée par un autre n'est prise que si je suis nettement moins cher. Règle commune à tous.
- Coût d'une frontière : trajet, moins ce qu'on y verra, plus un écart si un autre vise près, moins un petit bonus si
  elle est dans ma région.
- Je garde ma cible sauf si une autre est nettement meilleure.
- Zone sans radio : la réservation part avant d'entrer, avec un bail long. Les autres n'y suivent pas.
- Zone mortelle : épaves interdites dans la route.
- Blessés : le moins cher le prend. Porter au centre.
- Fin de partie : rentrer à temps, d'après le coût du retour.

À relire :
- `swarm/tasks.py` : `claims`, `mine`, `build`
- `swarm/brain_tasks.py` : `_tasks_assign`, `_resolve_conflicts`
- `swarm/brain.py` : `_bid`, `_replan_reason`
- `perf/modele/exploration.py` : `explorer`, `branches`
- `perf/modele/partie.py` : `groups`, `mettre_en_commun`
- `agent_slam/zones.py`, `agent_slam/semantic.py` : régions et passages marqués sans radio
- `agent_slam/brain.py` : `_stuck`, `_banned`

**Fait (2026-12-11)** : `brains/essaim.py` (« essaim », `--brain essaim`), avec réservations à bail (300 pas, blessé 450),
règle commune, coût = trajet − inconnu derrière + écart, hystérésis, blessé « libre » / « perdu » avant l'exploration,
retour de fin d'après `t_limit`. Test : 5 drones sur MapMedium02, 93 % exploré au pas 300, 2 blessés sauvés sur 8.
Zones (`zones.py`, `world.py`) : les passages, les liens et les soupçons sont partagés. Une entrée connue d'un autre
compte (swarm : `gate_mem`). Un soupçon reçu fait un disque provisoire, levé par les mêmes règles que les miens.
Pas encore : réservation spéciale avant d'entrer dans une zone sans radio (le bail de 300 pas en tient lieu), liens
reçus non exploités, retour de fin non testé, coordonnées des réservations dans le repère de l'émetteur.

**À revoir (2026-12-12) : explorations tardives à la base (MapMedium02 avec zones).** Exploration finie, de temps en
temps un explorateur repart explorer « quelque chose » dans la zone de dépose : la partie ne finit pas (l'arrêt
anticipé demande 200 pas sans mission). Piste non vérifiée : trous dans le contour gravé du centre de secours (rayons
masqués par les drones garés devant) qui ouvrent sur son intérieur inconnu (grand inconnu profond : MIN_BEHIND
atteint) ; l'ombre du centre (SHADOW_R 30 px) ne couvre pas un centre de 86 x 124. Sonde prête (scratchpad
tardif.py : cible, distance au vrai centre, au drone le plus proche, valeur derrière), pas lancée.

**À revoir (2026-12-12) : blessé mobile annoncé et introuvable.** body._ghosts met de côté un blessé annoncé dont la
place est vide : fixe, vue vide de loin ; mobile, pour l'instant seulement sur place sans rien voir autour (sémantique
360°, 200 px). À faire : le chercher le long de sa trajectoire, ou un petit tour autour.

**À revoir (2026-12-12) : l'attribution des missions n'est pas nette.** Les drones voient à peu près la même chose
(cartes jointes, blessés partagés), et pourtant les cibles changent sans cesse et des drones font demi-tour. Ce n'est
pas du bruit : le protocole lui-même le fabrique. Relu en entier, voici pourquoi.
- Pas d'identité stable des tâches : une cible est un point (la case la moins chère d'un morceau de frontière), qui
  glisse quand le drone avance ; « la même cible » = à moins de 50 px (120 px pour la mienne). Le dépôt swarm
  (`swarm/tasks.py`) a des tâches à identifiant stable ; essaim ne l'a pas repris.
- Coûts pas comparables : je compare MON coût vers un point avec le coût annoncé d'un autre vers un point voisin, et
  son coût est extrapolé (−4 px par pas depuis l'annonce, même s'il est bloqué).
- Conflits réglés par paires à la réception (`clear_goal`), puis le perdant repart en glouton : il peut déloger un
  troisième, d'où des cascades. Tout le monde décide tous les 5 pas, au même pas.
- Empilement de règles qui se croisent : marge, heure de prise, surcoût d'écart, hystérésis, bonus d'inconnu,
  frontières fermées, offres de blessés à part (autre marge).

Piste : une vraie enchère (consensus, type CBAA / CBBA, l'esprit voulu pour swarm), tout le temps et pour tout
groupe :
- tâches à identifiant stable (morceau de frontière par case de la grille du monde, blessé par son identifiant
  fusionné) ;
- chaque drone publie ses offres : son vrai coût (route recalculée, pas extrapolé) pour ses quelques meilleures
  tâches, et la tâche qu'il croit gagner ;
- même règle chez tous : une tâche va à la plus basse offre (égalité : plus petit identifiant), la tâche tenue a un
  rabais fixe (pas de changement pour un gain minime) ; une info plus récente remplace une plus vieille ;
- le perdant reprend la meilleure tâche qui lui reste ; on converge en quelques échanges (diamètre du réseau) ;
- groupes séparés : chacun converge en interne ; à la reconnexion, la même règle règle les doublons.

### Étape 6. Blessés posés comme signes, agent et cerveau

**Intention** : dire sans radio ce qu'on sait à ceux qui arriveront plus tard. « Derrière, c'est fini » d'abord ;
« un drone est passé par là » ensuite.

Agent : poser contre un mur ou à un point, lire les noms, régions derrière une coupe, ce que les autres ont reçu de moi.
Cerveau : le reste.

**6a. Étude des lieux qui ferment une zone** (avant le code ; réponse de l'utilisateur, 2026-12-11)
- Le sens vient du lieu, pas d'un seul nom : plusieurs postes peuvent dire « fini ».
- Lieux qui ferment : portes, fins de mur qui délimitent une zone, bords de zone sans radio.
- Pas un couloir, sauf s'il a un endroit où on peut le « boucher » pour ne pas aller plus loin.
- Étudier ces lieux sur les cartes, avec la sémantique, puis en tirer une règle générale (pas une règle par carte).
- Question à trancher par l'étude : un blessé naturel collé au mur près d'une porte se lirait comme un signe.

**6b. Où et quand poser** (réponse de l'utilisateur)
- Presque à chaque fois qu'on sort d'une zone finie avec un blessé.
- Le lieu compte : comparer le temps de pose à la taille de la zone explorée qu'il ferme. Fermer au plus tôt sur la
  route de la base ferme la plus grande zone.
- Utile seulement si personne ne sait qu'on a exploré cette zone. La com dit ce que les autres ont reçu de moi.
- Seul, ou en quittant une zone : le blessé laissé aide si on explore encore près de là.
- D'autres drones à portée de radio : pas besoin de signe.
- Un blessé déplacé au milieu d'une grande salle dit aussi aux arrivants qu'un drone est quelque part. Second signe, à
  étudier après le premier.

**6c. Lecture**
- Un blessé contre un mur à un lieu qui ferme : les régions de l'autre côté sont finies, leurs frontières ignorées.
- L'information est gardée et partagée sur le canal du cerveau.
- Le blessé posé reste à sauver. Il est repris par un drone sans frontière, ou en fin de partie.

À relire :
- `agent_slam/semantic.py` : `Passage`, `Region`, fin de `update` (côtés des coupes)
- `agent_slam/semantic_cuts.py` : `_wall_tips` (bouts de mur), `_critical`, `_virtual_cut`
- `agent_slam/wallmsg.py` : `candidats`, `lire_scan`, les noms
- `agent_slam/wallmap.py` : `LecteurCarte`, `postes_carte`
- `agent_slam/handling_wall.py` en entier
- `perf/modele/relais.py` : `relais`, `croisement`, `message`
- `perf/signaux/cartes_postes_lidar/*.json` : postes de chaque carte
- `perf/slam/semantic_bench.py` : sémantique contre les vrais murs
- les fichiers `maps/walls_*.py` des cartes étudiées

### Étape 7. Blessé porté vu : rejoindre l'autre drone, cerveau

**Intention** : quand un autre drone est là sans qu'on l'entende, échanger les cartes avec lui plutôt que refaire son
travail.

- Porté vu, sans voisin entendu, loin d'un signe : je suis le porteur à distance jusqu'à l'entendre.
- Pendant ce temps, les frontières autour de là où il est passé coûtent plus.
- Fin : voisin entendu quelques pas (les cartes s'échangent), porteur perdu, ou délai dépassé.

À relire :
- `agent_slam/tracks.py` : pistes de drones
- `agent_slam/forces.py` (ex-`avoid.py`) : rester derrière un drone
- `net.py` : voisins entendus

### Étape 8. Mesures

**Intention** : savoir si le cerveau est bon, contre l'ancien agent, sans longues séries.

- Banc `perf/slam/swarm_bench.py`, fait pour l'exploration : sans fenêtre, une carte, nombre de drones au choix.
  `traffic_bench.py` ne mesure que les rencontres entre drones : pas fait pour ça.
- Mesures : exploration au fil des pas, blessés sauvés, vie perdue, frontières visées par deux drones, signes posés et
  lus, octets par paquet, ms par pas.
- Essais intermédiaires : MapMedium02 toutes zones, ou une petite carte d'exploration faite pour l'occasion, avec moins
  de drones.
- Mesure qui compte au final : MapGrande01, 10 drones.

À relire :
- `perf/slam/traffic_bench.py`
- `perf/record_debug.py` : score officiel, zones
- `perf/COMPETITION.md` : limites de temps

## Décisions

1. Code du signe : le sens vient du lieu (porte, fin de mur qui délimite, bord de zone), plusieurs postes peuvent
   dire « fini ». Règle générale à tirer d'une étude (6a).
2. Quand poser : presque toujours en sortant d'une zone finie, au lieu qui ferme la plus grande zone pour le temps de
   pose, et seulement si personne d'autre ne sait déjà (6b).
3. Com de carte : refaite dans `net.py`, `comm_map.py` supprimé, `multi_bench.py` porté. Accord le 2026-12-11.
