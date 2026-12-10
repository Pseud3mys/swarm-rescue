# Communiquer sans radio

Commencé le 2026-12-10. Question : en zone sans radio, quels signaux un drone peut-il envoyer à un autre, et pour dire
quoi ? Banc d'essai : `perf/signaux/` (arène entièrement sans radio, drones scriptés qui ne lisent que leurs capteurs).

ZONES.md écrivait « pas de communication par le mouvement (1 bit / 5-10 pas, fragile) ». Ce document reprend la
question avec des mesures.

## Avancement

- [x] Sondes physiques (`sonde_physique.py`)
- [x] M1 drapeau de pince : trame, portée, angles (71 trames sur 72, 0 fausse)
- [x] M2 danse lue au lidar + sémantique (marche à 100-130 px, très lente : ~370 pas par message)
- [x] M3 blessé posé de façon codée (1 bit fiable : collé au mur gauche / droit ; centre et profondeur trop imprécis)
- [x] M4 remorquage (blessé tenu à deux) : possible, non retenu
- [x] M5 signaux passifs : sens de passage, porte un blessé, arrêté / en marche
- [x] Combinaisons (raisonnées ; M5 + M1 testés ensemble dans le bout en bout)
- [x] Mini carte entièrement sans radio, essai de bout en bout (`bout_en_bout.py`) : résultat négatif sur une petite carte

## 1. Ce que permet le simulateur (sondes)

| Essai | Résultat |
|---|---|
| Pince fermée contre un drone | rien n'est saisi : seule l'interaction pince × blessé existe |
| Deux drones tiennent le même blessé | possible ; A recule, B (moteurs à zéro) est traîné sur ~200 px, sans perte de santé |
| A pousse B | B bouge, son odomètre le mesure ; contact : 1 à 2 points de vie (sur 40) |
| Porteur arrêté, pince ouverte / fermée à chaque pas | un témoin à 110 px lit le drapeau `grasped` du blessé : 48 bits sur 48, sans décalage ; le blessé reste en place |

Détails utiles :
- la saisie est retentée à chaque pas tant que pince et blessé se touchent (`pre_solve`) : refermer la pince reprend le
  blessé tout de suite ;
- le drapeau `grasped` n'est pas bruité ; le blessé porté n'est caché qu'aux capteurs de son porteur ;
- le sémantique ne donne ni l'identité ni le cap d'un drone : seulement distance, direction, type, drapeau.

Le banc est la vraie simulation : `ClosedPlayground`, physique pymunk, capteurs bruités (GPS ~2 px, boussole ~0,8°,
sémantique ±2,5 px, lidar), commandes calculées par chaque drone sur ses seuls capteurs (vérité terrain refusée dans
`control()`). Limites : 2 drones scriptés, pas l'agent réel.

## 2. Le vocabulaire (`proto.py`, commun à tous les canaux)

Un message tient en 27 bits : type (3) | x (8) | y (8) | n (3) | contrôle CRC-5. Positions en cases de 16 px.

| Type | Sens | (x, y) | n |
|---|---|---|---|
| BLESSE | blessé à prendre | où il est | combien au même endroit |
| PRIS | je m'en occupe | blessé ou zone visée | |
| ZONE_VIDE | zone explorée en entier, rien à prendre | entrée de la zone | |
| ZONE_RESTE | zone explorée, il reste des blessés | le plus proche de l'entrée | combien |
| QUESTION | que sais-tu ? | | |
| OK | reçu | | |
| SUIS_MOI | viens avec moi | où | |
| DANGER | zone mortelle | où | |

Trame = préambule de 8 bits + message (35 symboles).

## 3. M1 : le drapeau de pince (`canal_pince.py`, `essai_m1.py`)

Un porteur arrêté ouvre et ferme sa pince : 1 bit par pas, lu par tout drone qui voit le blessé. Message complet en
35 pas, plus la mise en place (40 à 200 pas).

Le protocole qui marche :
1. **Appel** : le porteur voit un pair, s'arrête et lâche la pince un pas sur quatre. Un porteur normal ne lâche
   jamais : c'est sans ambiguïté.
2. **Le témoin** qui voit un drapeau à 0 s'arrête et s'approche à 100 px. Si le pair ne vient pas en 40 pas,
   le porteur va vers lui, pince fermée.
3. Le porteur se tourne vers le témoin (blessé devant, entre eux) et émet la trame 3 fois.
4. **Le témoin vise** : il tourne pour garder un rayon sémantique pile sur le blessé, direction affinée au lidar.

Pourquoi viser : le sémantique n'a que 35 rayons (10,3° d'écart, 27 px à 150 px) pour un blessé de 24 px. Sans viser,
le blessé tombe entre deux rayons pendant des dizaines de pas. Et un objet vu par un seul rayon a la direction de ce
rayon : il faut le lidar (2°) pour corriger.

Résultat (`resultats_m1.txt`) : 71 trames lues sur 72, aucune fausse ; témoin à 60-190 px, à toutes les directions,
immobile ou de passage à 3 px/pas.

Limites : il faut un blessé en main ; le porteur s'arrête 80 à 250 pas ; un pair à moins de ~250 px.

## 4. M2 : la danse (`canal_danse.py`, `essai_m2.py`)

L'émetteur fait des sauts de ~22 px dans l'une de 4 directions du monde (2 bits par saut), freine activement, fait une
pause. Le témoin lit la direction de chaque saut (sémantique + lidar, dans SON repère : il ne bouge pas).

Ce qui a été essayé, dans l'ordre :
1. aller-retour avec asservissement en position : dépasse et dérive (le drone met ~25 pas à s'arrêter), 0 symbole juste ;
2. sauts avec freinage actif : 2 bits justes sur 3 ;
3. lecture dans le repère du témoin (GPS et boussole ont un bruit lent de 4° et plusieurs px, plus gros qu'un saut) ;
4. distance lue au lidar (le sémantique seul : biais de +3 px, écart 6 px) : 16 symboles sur 16 ;
5. **le tracker de l'agent** (`DroneTracker`, alpha-bêta) : essayé, **pire** (4 symboles justes sur 18). Son filtre lisse la
   position : il étale chaque saut et brouille le repos. Fait pour suivre un drone qui roule, pas pour lire des sauts.
   Gardé : la fusion sémantique + lidar par `lidar_fix`, même principe que `tracker._bearing`.
6. dérive : après 36 sauts l'émetteur est à 140 px de son départ et sort de la portée sémantique (200 px). Il mesure sa
   dérive au GPS et fait un saut double (~44 px) vers son départ au-delà de 55 px ; le lecteur ignore les sauts de plus de 34 px.

Résultat (une partie par ligne) : 100 px : 2 trames sur 2, 36 symboles sur 36 ; 120 px : 2/2, 36/36 ; 130 px : 1/2,
4 erreurs ; 60 px : 1/2 (l'émetteur dérive jusqu'au témoin, choc) ; 160 px : 0/2 (sort de vue). Aucune fausse trame (CRC).

**Durée : environ 370 pas par message** (vs 35 pas + mise en place pour la pince). C'est le prix de 2 bits par saut de ~16 pas.
Fenêtre étroite : 100 à 130 px. Un drone en danse bouge de ±55 px : pas dans un couloir étroit.

## 5. M3 : le blessé posé (`essai_m3.py`)

Couloir de 90 px. Un déposeur prend un blessé, le porte à une cible, le lâche, recule. Un témoin arrivant de l'ouest
estime la position du blessé avec ses seuls capteurs (GPS + sémantique + lidar).

| Cible (y ; 0 = axe) | Posé à (x, y) | Lu par le témoin | Santé perdue par le déposeur |
|---|---|---|---|
| +25 | (158, 24) | (165, 9) | 2 |
| -25 | (168, -16) | (168, -21) | 3 |
| +30 | (141, 29) | (154, 18) | 5 |
| -40 (contre le mur) | (140, -30) | (149, -29) | 7 |
| +40 (contre le mur) | (129, 30) | (124, 28) | 7 (coincé contre le mur) |
| 0 (centre) | (176, 13) | (184, 7) | 4 |

Lecture : à ±10 px de la vérité en y ; en x, +7 px en moyenne (surface vue + rayon). Le blessé tenu est ~40 px devant le drone, et glisse de 10 à 30 px
après le lâcher : **la dépose est imprécise de ±15 px**. Le centre n'est pas reproductible (13 px d'écart pour y = 0).

Donc : le code fiable est **collé au mur gauche ou au mur droit** (|y| ≥ 25, contact : la position est donnée par le
mur) = **1 bit**, lu sans ambiguïté par le signe de y. Profondeur dans le couloir : classes très écartées seulement
(près de l'entrée / 100 px plus loin). Coût : le déposeur perd 2 à 7 points de vie sur 40 (il frotte le mur en
déposant) ; poser sans toucher le mur coûte 2 à 3.

L'intérêt : ce blessé EST un vrai blessé à ramener (c'est le transport par tronçons de l'agent, `leg_drop`) ; le côté
où on le pose ne coûte presque rien en plus. Un blessé posé à un endroit sert d'abord de blessé.

## 6. M4 : saisir un drone, remorquer (sondes de la section 1)

- La pince ne saisit pas un drone (seul l'ensemble pince × blessé existe).
- Deux drones qui tiennent **le même blessé** sont liés : le second est traîné sur ~200 px, moteurs à zéro, sans perte de
  santé (le drone traîné lit son odomètre : « je bouge sans l'avoir commandé »).
- Pousser un drone abîme les deux (1 à 2 points sur 40) ; il le mesure à l'odomètre.

Non retenu : il faut un blessé que les deux tiennent, donc être déjà au même endroit que lui ; le traîné ne reçoit qu'un
sens de déplacement (2 bits au mieux) ; et celui qui traîne perd le temps de la manoeuvre. La pince fermée sur un blessé
posé (M1) dit plus pour moins cher.

## 7. M5 : signaux passifs (`essai_m5.py`)

Rien à émettre : un témoin lit le mouvement d'un drone avec le `DroneTracker` de l'agent (sémantique + lidar).

| Mesure | Résultat |
|---|---|
| sens de passage (vers +x / -x), vitesse 0,8 | **86 pas sur 86** justes (piste à plus de 6 mises à jour) |
| vitesse vue | 3 à 9 px/pas selon la vitesse du passeur, sans retard gênant |
| passeur avec un blessé : drapeau `grasped` lu | 52 pas sur 70 (74 %) ; **0 sur 35 sans blessé** (pas de fausse alerte) |

Ce que ça dit sans coût : un drone qui sort d'une zone avec un blessé a quelque chose à ramener (et à déposer) ; un drone
qui y entre pince vide va explorer ; immobile devant une entrée, il garde l'entrée. L'agent lit déjà la présence vue
(`tracker.py`) pour l'évitement et pour savoir qu'un voisin silencieux est vivant.

## 8. Bout en bout : mini carte sans radio nulle part (`bout_en_bout.py`)

Carte 1300 x 500, aucune radio. Base à l'ouest. W1 dans l'espace ouvert (sud-est), W2 dans une pièce à l'est. E (explorateur)
croise W1 sans pouvoir le prendre, ramène W2 ; H attend au poste ou cherche. Drones scriptés (pas l'agent), capteurs
bruités, une graine.

| Cas | W1 sauvé | W2 sauvé | |
|---|---|---|---|
| information parfaite (H sait où est W1) | 350 | 685 | borne |
| sans message : H balaie la carte en serpentin | 484 | 615 | |
| avec message (pince, M1) : H attend au poste | 886 | 792 | message lu au pas 544 |

**Le message coûte plus qu'il ne rapporte ici.** E s'arrête 139 pas pour émettre (W2 retardé de 177 pas) ; H attend au
poste jusqu'à l'arrivée de E (pas 400) alors que, sans message, il aurait trouvé W1 au pas 484. La petite carte se balaie
en 500 pas : le message n'économise rien.

Règle de décision (à vérifier sur grande carte) : le message vaut le coup si le temps de recherche économisé au drone
informé dépasse le temps d'arrêt de l'émetteur plus l'attente de celui qui écoute :

    gain = T_recherche_sans_message - (T_émission + T_attente_de_H + T_trajet_vers_la_cible)

Avec ~3 px/pas et 400 px de largeur balayée, un drone couvre ~1 200 px² par pas : un tiers de F01 (1,9 million de px²)
prend ~500 pas ; la carte entière ~1 600. Le message n'a de sens que pour une cible loin de tout ce que le receveur
va balayer, ou pour un receveur qui n'a de toute façon plus rien à explorer.

## 9. Synthèse : quoi dire, par quel canal, quand

Fait clé : **en sortant d'une zone sans radio, un drone retrouve la radio** (le simulateur coupe la radio dans la zone, pas
à ses bords). Donc ce qui sort de la zone avec le drone n'a pas besoin de signal. Reste :

1. **Dedans ↔ dedans** (deux drones qui se croisent dans la zone) : positions de blessés, qui prend quoi.
2. **Dehors → dedans** (un drone dehors veut dire quelque chose à un drone dedans) : jamais besoin, il suffit d'attendre sa sortie.
3. **Un drone qui ne peut pas sortir vite** (profond, déjà chargé, 700 px de sortie).

| Information | Canal | Coût (pas) | Portée | Commentaire |
|---|---|---|---|---|
| un blessé à prendre en (x, y), n | M1 pince (message complet) | 40-200 de mise en place + 111 d'émission | 60-190 px | l'émetteur tient déjà un blessé : cas d'un second blessé vu |
| zone vide, ou il reste des blessés | M3 : blessé posé à l'entrée, côté mur gauche / droit | 0 si la dépose est déjà prévue | lu à 110 px, tant que le blessé reste là | 1 bit ; reste lisible après le départ du déposeur (asynchrone) |
| présence, sens, « porte un blessé » | M5 passif | 0 | 200 px (sémantique) | déjà dans l'agent |
| question / réponse | M1 dans les deux sens (QUESTION, OK) | 2 x 150 | 60-190 px | cher |
| message sans blessé en main | M2 danse | ~370 par message | 100-130 px seulement | dernier recours |
| remorquer | M4 | | | non retenu |

Combinaisons utiles :
- **M5 + M1** (testé) : le témoin voit passivement un drone qui porte un blessé (M5), s'arrête, l'appelle ; le porteur répond
  par M1.
- **M3 + M5** : le déposeur pose le blessé du bon côté à l'entrée ; tout drone qui passe lit le côté (M3) et voit que le
  déposeur s'éloigne (M5). Pas de rendez-vous.
- **M1 + M3** : le message complet (position) par la pince quand on se rencontre, le bit d'état par le blessé quand
  on ne se rencontre pas.

Limites de ce travail : drones scriptés (pas l'agent réel), une graine par essai, petites cartes. Rien n'est branché dans
l'agent réel : changer un comportement collectif se décide avec toi.

## 10. Blessé collé à un repère : la méthode retenue

Détails, mesures et intégration : [com_postes.md](com_postes.md).

- Les classes par distance au mur ont été écartées : des blessés naturels tombent à ces distances.
- Le message est la place du blessé collé près d'une extrémité ou d'un angle ; donneur et lecteur la nomment au lidar,
  sans carte, GPS ni boussole.
- Simulation : poses confirmées par le donneur relues justes 29 fois sur 29, environ 3 tentatives sur 4 aboutissent.
- Le clignotement en marchant (`essai_m1_rafales.py`) n'a lu aucun message.
