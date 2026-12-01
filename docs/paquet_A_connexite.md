# Paquet A : exploration, connexité et postes

Statut : conception validée en discussion, **rien n'est codé**. En attente des résultats du lot sur les collisions (évitement v3, `2b1218d`).

## 1. Problèmes mesurés

| # | Problème | Mesure |
|---|---|---|
| A1 | Exploration en double | 42 à 67 % des cibles d'exploration ont déjà été vues par un autre drone, hors réseau dans 58 à 94 % des cas |
| A2 | Réseau éclaté (`F02_full_opts_seed7`) | 5,1 groupes radio en moyenne ; 45 à 74 % du temps passé hors du groupe de la base, par drone ; jusqu'à 2 900 pas d'isolement continu |
| A3 | Information non transmise | jusqu'à 6 600 à 10 600 cases non transmises par un seul drone |
| A4 | Drones libres loin des fronts | aller chercher un blessé coûte jusqu'à 4 fois plus sur la carte 02 ; le coût d'opportunité et la dépose ne sont pas rentables |
| A5 | Drones inactifs au début | quand les options d'exploration sont activées |
| A6 | Blessés mobiles oubliés | jusqu'à environ 7 points perdus en fin de partie |

**Ce qui a échoué :**
- les tâches de connectivité (relais à mi-chemin) ;
- le coût de l'information non transmise, qui faisait revenir les explorateurs ;
- la chaîne fixe du mode plan, qui immobilise trop de drones sur les grandes cartes.

La carte 02 fait environ 1 600 × 1 000 px. Une chaîne fixe de la base au drone le plus loin demanderait 6 à 7 relais. On vise donc un réseau **presque** connecté, pas un réseau connecté en permanence.

**Fait du simulateur qui oriente tout le reste.** Le score d'exploration se calcule à partir des **vraies positions de tous les drones**, que l'information ait été partagée ou non. Une case vue par un drone isolé compte déjà. Partager l'information ne rapporte donc rien directement au score d'exploration ; ça sert à se coordonner :
- éviter les doublons ;
- faire connaître les blessés trouvés ;
- ne pas perdre ce qu'un drone sait s'il meurt (position des blessés qu'il a vus, son retour).

## 2. Deux rôles, un seul code de valeur

Pour la lisibilité, il y a deux rôles, mais ils partagent la même fonction de valeur des zones.

| Rôle | Mission | Valeur d'une zone |
|---|---|---|
| **Explorateur de frontière** | EXPLORE | Cases inconnues de la zone |
| **Chercheur de blessés** | SEARCH (nouvelle lettre dans le debug) | Ancienneté de la dernière observation des cases déjà vues (blessés mobiles) |

- Une seule fonction calcule les deux termes sur les mêmes unités de la topologie (pièces, branches) et avec la même profondeur. Le rôle est celui dont le terme domine.
- Au début, l'inconnu domine. En fin de partie, l'ancienneté prend le relais, sans changement de mode.
- **Profondeur**, reprise du mode plan : finir sa pièce, garder sa voie.
- `_search` (blocs de 120 px) devient le terme d'ancienneté par pièce et par branche.

**Ne pas lâcher sa route pour le premier blessé trouvé** (réactivé). L'explorateur continue et laisse le blessé à un drone mieux placé : un poste ou un drone qui revient. Cette option avait été rejetée sur les grandes cartes faute de connexité : le blessé trouvé restait inconnu des autres. Avec le reste du paquet, elle redevient pertinente.

l'option search_idle  est donc remplacé par ce qui va etre fait là (le role search. code à neotyer).

## 3. Branches de la topologie (au lieu de réservations horaires)

- **Pas de réservation jusqu'à une heure annoncée.** Contrairement à la dépose d'un blessé, on ne connaît pas la durée d'une exploration, et le drone peut mourir.
- **Chaque explorateur tient une branche** : la sous-arborescence de la carte topologique derrière une porte.
- **Subdivision au fil de l'exploration.** Quand une branche se divise (nouvelles portes), le drone garde la sous-branche où il se trouve. Les autres sous-branches deviennent des tâches libres, prises par le drone le plus proche, par exemple un relais ou un poste déjà sur place.
- **Couverture supposée.** Chaque drone marque comme « probablement vues » les cases le long des routes annoncées et des traces des autres.

### Comment une branche se libère quand on n'a plus de nouvelles (question 2)

Le délai s'adapte à la carte au lieu d'être fixe. Pour une branche B tenue par X, chacun l'estime avec ce qu'il sait :

- `U_B` : cases inconnues de B au dernier contact avec X ;
- `r` : vitesse d'exploration observée de l'essaim, en cases par pas. Elle se mesure en ligne, chacun voyant sa propre carte grandir.
- `T_B = U_B / r` : durée attendue pour finir B.

Le silence de X depuis son dernier contact vaut `Δ = t − t_X`.

| Silence `Δ` | Ce qui se passe |
|---|---|
| inférieur à `1,5 × T_B` | B reste tenue : elle ne vaut rien pour les autres |
| de `1,5 × T_B` à `3 × T_B` | la probabilité que X l'ait couverte baisse linéairement jusqu'à 0, et B reprend sa valeur peu à peu |

**Libération immédiate** quand il y a une preuve :
- zone mortelle confirmée dans B ;
- épave vue ;
- X réapparaît ailleurs sans tenir B.

**Repères mesurés :**
- isolements de 1 600 à 2 900 pas sur la carte 02 ;
- portage d'environ 200 à 600 pas ;
- explorateur à 4 px/pas, soit environ 0,5 case de 8 px par pas.

`T_B` donne quelques centaines de pas pour une pièce et plus de 1 000 pour une grande branche : cohérent avec les isolements observés.

## 4. Coût d'un drone isolé (question 1)

Ce qu'un drone isolé a vu n'est connu que de lui. Les autres estiment donc ce que coûte son isolement à partir de ce qu'ils savent de lui. Tout est chiffré **en pas de drone**, la même unité que les enchères, avec des grandeurs mesurées pendant la partie : le coût s'adapte à la carte.

### Grandeurs estimées par chaque drone pour X (isolé depuis `Δ`)

| Grandeur | Définition |
|---|---|
| Cases non partagées | `U_X = min(Δ · r, U_B)`, limitées par ce qui restait à voir dans sa branche |
| Densité de blessés | `ρ` = blessés trouvés / cases libres connues (mesurée sur l'essaim) |
| Blessés connus de X seul | `W_X = ρ · U_X` |
| Risque de mort par pas `h_X` | taux observé dans l'essaim (morts par pas passé en zone inconnue), majoré par les zones mortelles connues dans sa branche et par sa santé au dernier contact |
| Délai avant retour naturel | `R_X` : son retour annoncé ou son prochain passage prévu près du réseau, sinon le temps restant |

quand je disais en fonctione de la carte je disias pas autant (ces mesure sont-elle fiable meme ? si c'est assez fibla après qlq 200 pas pk pas mais sinon c'est compliqué pr rien... autant avoir des valeur prerempli avec les map de test ou des trucs plus simple. je veux jute dire je veux pas de comportment codé en dure, lessaim dans son ensemble va s'adapter à la zone qu'il eplxore et tt mais c'est dejà fait avec les portes deocurete au fur et a meusre et tt. il faut effactivment une faonc de chiffer ca. lié au deplacement et perte potentiel de deplcment dejà fait peut etre). 

### Coût, en pas, si personne ne fait rien

1. **Doublons :** `P_dup · U_X / r`. C'est le temps qu'un autre drone perdrait à revoir ce que X a déjà vu. `P_dup` est la probabilité qu'un autre entre dans sa branche : faible si elle est tenue, elle monte quand le silence de X dure (section 3).
2. **Blessés connus trop tard :** `W_X · V_rescue · P_manqué(R_X)`. `V_rescue` est la valeur d'un sauvetage en pas, déduite des poids du score. `P_manqué` est la probabilité que ce blessé ne soit pas sauvé avant la fin s'il n'est connu que dans `R_X` pas : elle monte quand le temps restant baisse.
3. **Perte si X meurt :** `h_X · R_X · (W_X · V_rescue + V_retour)`. Ses blessés deviennent inconnus, et sa santé ne revient pas à la base.

**Coût total :** `C_X = (1) + (2) + (3)`. Il **grandit** avec le silence, la densité de blessés, les zones mortelles et la fin de partie. Il **reste bas** quand X explore une branche tenue, sur une petite carte ou en début de partie.

### Comment ce coût est utilisé

- **Détours (chaque drone est responsable de la connexité).** Un drone Y accepte un détour de `d` pas pour passer à portée radio de X, ou d'un drone qui vient de croiser X, si :

  > baisse de `C_X` > `d ×` coût d'un pas de Y

  Le coût d'un pas de Y, c'est ce que rapporte par pas la tâche qu'il est en train de faire.
  - Un **porteur** a un coût par pas élevé : le blessé attend, et il va lentement. Il ne fait que de petits détours.
  - Un drone qui **va chercher un blessé**, ou un **explorateur** qui va vite, fait de plus grands détours en moins de temps.

  Aucune longueur de détour n'est fixée par rôle : elle découle du calcul.
- **Sens de propagation.** L'information remonte du front vers la base. Les drones qui partent vers l'extérieur recueillent les cartes de ceux qui reviennent, et les porteurs ramènent celles du front.
- **L'isolé lui-même** connaît exactement ses cases non partagées et ses blessés. Il applique la même règle à ses propres petits détours, sans jamais faire demi-tour, et annonce ce qu'il sait dès qu'il retrouve le réseau.
- **Drone de liaison dédié.** Un drone libre prend la tâche « relier X » quand `C_X`, rapporté au temps qu'il faut pour la faire, vaut plus que sa meilleure autre tâche.
  - Si X est à moins de 2 portées radio du réseau : relais à mi-chemin, hors des passages.
  - Sinon : navette entre l'entrée de la branche de X et le réseau.
  - Au plus 1 ou 2 drones en liaison au total (`conn_max`).

## 5. Postes

- Les drones libres attendent **aux portes des branches actives**, hors des passages (placement des relais repris du mode plan). Si aucune branche n'est active, ils se placent en anneau autour de la base. -> non l'anneau etait un tru codé par simplcité avec le mecanisme d'evitment (v2  voir 3 mtn des drones ranger et qui doivent plus trop se cogner on peut les ranger normlement comme un retour sur les postion ouverte de la zone de retour, le mecanims de l'anneau plu besoin il a ete amélioré).
- Ils servent de relais passifs, de réserve proche des fronts, et prennent les sous-branches libérées à côté d'eux.
- Le coût d'opportunité se calcule depuis les postes, ce qui rend la dépose des blessés rentable.
- Ils évitent les drones inactifs en début de partie.

## 6. Degré de connexité (option `conn_level`)

| Valeur | Ce qui est actif |
|---|---|
| 0 | Branches et couverture supposée seulement |
| **1 (par défaut)** | Plus le coût d'un drone isolé : détours, liaison, postes |
| 2 | Plus une laisse souple : une frontière coûte plus cher selon le nombre de relais qu'il faudrait pour la relier |
| 3 | Réseau quasi connecté imposé (petites cartes, zones mortelles) |

## 7. Livraison (question 3)

Deux lots, pour savoir ce qui marche. L'ancien test « toutes options » (82,3 contre 82,5) n'avait rien permis de conclure, parce que tout était mélangé.

1. **Lot A-1 : information et tâches.**
   - Deux rôles (explorer, chercher) qui partagent une seule fonction de valeur avec topologie et profondeur.
   - Branches avec subdivision et libération adaptative.
   - Couverture supposée.
   - Postes.
   - L'explorateur ne lâche pas sa route pour le premier blessé.
2. **Lot A-2 : connexité.**
   - Coût d'un drone isolé.
   - Détours selon le coût d'un pas de chaque drone.
   - Liaison (relais ou navette, `conn_max`).
   - `conn_level` 2 et 3.

**Tests :**
- carte 02 sans radio et sans GPS, graine 7 (référence : le nouvel évitement v3) ;
- carte 01 sans radio, graine 7.
sont dejà fini et analysé (normalent quand on commence se trvail c'est que l'vitmeent fonctionne bien et qu'il est actif.)

**Mesures :**
- groupes radio, temps passé hors du groupe de la base, plus long isolement ;
- cases non transmises, part d'exploration en double ;
- temps d'attente d'un blessé connu (entre sa découverte et sa prise en charge) ;
- score.

autre remarque: sur les points nevralige ou on garde des drones en attente les entré et sortie surotut de zone no comms osnt impotant (pour diffuser les info de ce ux qui rentret et sorte. exemple sur v3c en medium 2 de dorne qui font des double et tt et qui sont pas forcemnt informé que ca a dejà etait fait juste avant eux car le ore ui l'a fait est rerntré dans la zone no comm.. alors que si le posiotnnment icic existait il aurait transmis le msg).

autre émliroration d'algo possible: compteer pr l'esaim (avec ise à jour et fusion intelignete) le nombre de dorne entré dnas chaque zone no comm. pour le limiter et eviter que 5 explorteur y aille d'affiler et sans trop se voir..
ca presage aussi une gestion topooique des zones no comm (genre drone rentré dedans et ressorti ailluer ca veut dire que c'est la meme zone no comm). il doit y a voir une brique de logique qui fusion et partage ces infos de zone no comme topomlmoige (et ca aide pr les compte et pour les postes...).

autre émiortion à faire rapide: la fusion de la zone de goutte d'eau autour d'une zone de mort. on l'a vu grndire alor qu'elle avait etre rendu plus petit par un precendent passage de drone (qui a commencé dedans). faut jsute relger un eut bug (les info devrit converger vers la plus petit zone vu qu'au moinsun drone à l'info). sans forvetn de test dedié (jsute bien otve rou eest le bug et si on est sur on corggie si c'est pas clair on pourra remettre va à plus tard). sur carte medium 2 v3c la zone rouge aoutr de la zone mortelle isprait carrement alorsqu'elle a etre trouvé (a cause du mort qui a ete vu) et validée... ca c'est porblématque.
pariel pr la diffsion des zone type couloir porte et tt regarde qu'il y a pas un bug similaire qui fasse une mauviase oncvergence (c'est mieux mais je vois des regression sur la carte medium 2 de v3c..). aprèes la veritié est plus dur  àavoir parce que ca depende de l'obescvation de smurs.. voir ce qu'on peut faire..
fait les modef de cette arti avant de lancer le rest eenfaite. c'est prioritaire s'il y a des bug evident.

## 7 bis. Carte qui ne sort pas des zones sans radio (constat du 2026-12-01, en attente)

Des drones repartent explorer, en fin de partie, ce qu'un autre a déjà vu. Rejeu de M02 jusqu'au pas 800 : sur 291 missions
d'exploration vers de l'inconnu déjà connu d'un autre drone, 280 viennent d'un retard de carte. Le gros cas : le drone 4 entre
dans la zone sans radio au pas 256 ; les autres ont 460 à 540 versions de retard sur sa couche, et le retard grandit tant
qu'il y reste. Les cibles visées en boucle sont dans cette zone ou à son bord : les autres refont son travail.
Pistes : un explorateur dans une zone sans radio ressort régulièrement annoncer sa carte ; plafond plus bas que 5 drones par
zone sans radio ; postes aux entrées des zones sans radio (relais qui transmet ce que rapporte celui qui ressort).
Outils : rejeu instrumenté (scratchpad share_why.py) ; à refaire en outil perf/ si on reprend ce point.
doit etre corrigé par les poste de relais devntles no com zone (qui peuvent ussi compter le nbr de dorne quson rentré et pas ressorti ou jsp faut voir). maisjuste en trnmettant avec un peu de memeoire (physque car il reste devnt donc les autres le croise quoi). et mee si le 1er exploreur n'est pas sortir ce droene doit savoir ce qu'il visait donc ca pourra aiderà terme à dire au nouvelle exploreur viens pas.

## 7 ter. Code existant à reprendre dans ce paquet (relevé du 2026-12-01)

Deux mécanismes actuels touchent directement les postes et le partage des zones sans radio. Le paquet doit les remplacer, sans laisser l'ancienne règle en place à côté de la nouvelle.

**Portes et passages des zones sans radio oubliés (mémoire limitée à 8).**
- Chaque drone ne diffuse que ses 8 dernières portes (`_gates[-8:]`) et ses 8 derniers passages (`_links[-8:]`, `brain.step`, publication).
- `world.nocom_gates()` est reconstruit à chaque fois à partir des seuls états diffusés, y compris pour moi. Au-delà de 8, les portes les plus anciennes disparaissent chez tout le monde, et rien ne les fusionne dans le temps.
- Effets : zones sans radio qui perdent des portes, regroupement (`zones.group_gates`) et comptage des drones faux, surcoût d'entrée qui disparaît. C'est un candidat pour les régressions vues sur M02 (v3c).
- À faire : une mémoire des portes et passages connus, fusionnée et qui ne fait que grandir (comme `kills`), sur laquelle s'appuient le comptage par zone et les postes aux entrées (section 7 bis). Brouillon complet ci-dessous.

### Entrées / sorties de zone sans radio (CODÉ le 2026-12-01 : `zones.py`, `brain_zones._nocom_watch`, ZONES.md ; reste : postes aux entrées, section 7 bis)

Une « entrée » n'est pas une porte de la carte topologique : c'est un endroit de la LIMITE de la zone sans radio, là où un drone a perdu (ou retrouvé) sa radio. Les drones qui y passent la découvrent.

**Faits observés et diffusés (en ajout seulement, fusionnés, relayés : pas de limite à 8)**
- Passage : (point, direction vers l'intérieur, pas). Le point est ma dernière position avec radio. La direction vient de ma marche sur 10 pas ; si j'ai trop peu bougé (aujourd'hui : moins de 5 px, et rien n'est noté), on prend la direction de ma route.
- Lien : je suis entré par A et ressorti par B, donc A et B donnent sur la MÊME zone. C'est le drone qui ressort ailleurs qui le diffuse, avec le fait qu'il est dehors.

**Ce que chacun en déduit (même calcul chez tous, sans rien diffuser de plus)**
- Même entrée : passages très proches (environ 30 px, la largeur d'un couloir à un drone ; aujourd'hui 60 px), fusionnés de proche en proche. Plusieurs passages côte à côte dessinent peu à peu la ligne de la limite.
- Même zone : entrées reliées par un lien. Jamais par simple proximité de deux entrées différentes, ni par la topologie : `zones.zone_of` disparaît, ce qui règle la zone qui déborde.
- Dedans : un drone dont le dernier passage connu est une entrée (sans sortie depuis).
- En route vers la zone : un drone dont la route annoncée traverse la ligne d'une entrée vers l'intérieur.
- Plus aucun rectangle : `behind`, `NEAR_GATE`, `nocom_range` et le surcoût `nocom_cost` / `nocom_count` sont retirés. Le plafond par zone (`nocom_cap`) suffit.

**Une seule notion de « près d'une entrée »** (remplace les six distances actuelles)
- Fusion de deux passages en une entrée : environ 30 px.
- Bulle juste après l'entrée (55 px autour du point à 50 px vers l'intérieur) : un drone qui s'y tait n'est pas suspect (aujourd'hui 150 px), une épave possible n'y est pas crédible.
- Demi-tour pour annoncer une entrée : seulement si je perds la radio hors de la bulle d'une entrée CONFIRMÉE. Les soupçons ne comptent pas : un soupçon n'est pas une entrée (aujourd'hui ils comptent dans les 150 px).
- Épave possible : un drone connu dedans (entré, pas ressorti) ne « manque » pas. Il n'est pas candidat épave, même immobile loin de l'entrée (aujourd'hui : bulle de 55 px seulement, au-delà un drone vivant garé dedans peut devenir une épave).

**Déjà en place, à garder** : le premier drone qui entre dans une zone nouvelle ressort l'annoncer ; quand il reparle, le soupçon créé par ses voisins est levé (règle « il reparle »). Le porteur ne fait pas ce demi-tour (il connaît son chemin de retour).

**Par où commencer (état au 2026-12-01 au soir).**
- Ce qui existe déjà et sert de base aux postes : les entrées de zone sans radio (`zones.entries_of` : centre, direction vers l'intérieur, ligne, largeur du couloir), les zones (`zones.group`, entrées reliées par les drones qui ressortent ailleurs) et le comptage dedans / en route (`zones.count_drones`). Un poste « devant une entrée » se place naturellement à quelques dizaines de px AVANT la ligne (`Entry.frame` : along < 0), hors du couloir si possible.
- Pour voir ce qui se passe sans vidéo : `python perf/zone_trace.py <log>` (chronologie : passages, liens, demi-tours, soupçons, épaves), `--at 300,600,900 --drone 0 --png f.png` (évolution). Partie de départ : `debug_export/entrees_nocom_2026-12-01/log_m02_toutes_v2_seed7.json`.
- Ce que cette partie montre déjà, et que les postes doivent régler :
  - l'information circule lentement autour de la zone sans radio : la zone mortelle confirmée au pas 420 (D8) n'arrive aux autres qu'au pas 550, et à D9 (presque toujours dedans) qu'au pas 940 : un poste à l'entrée principale aurait transmis à chaque passage ;
  - la limite du bas de la zone (y ≈ -40) est découverte par plusieurs drones à des endroits différents (13 passages de x = -461 à -249) : elle reste en deux zones tant que personne n'entre par l'une et ne ressort par l'autre ; c'est l'endroit où plusieurs explorateurs entrent l'un après l'autre (le plafond `nocom_cap` ne compte que par zone connue) ;
  - un drone dedans n'est vu « dedans » que s'il s'est tu près d'une entrée ou si sa route y entrait : au-delà, il est seulement silencieux (comptage à vérifier avec `perf/nocom_offline.py` sur la boîte noire `bb_m02_toutes_v2_seed7.npz`, qui compare au vrai nombre de drones sans radio).
  - partie complète `log_m02_complete_seed7.json` (94,24, 6/6) : D4 entre par une entrée encore inconnue de lui (pas 772, alors que D8 l'avait trouvée à 6 px au pas 634 : information pas arrivée), fait demi-tour, ressort, puis en phase « tell » (`_probe`, règle ancienne) va attendre au dernier point connu d'un voisin parti, sans personne à portée : 140 pas immobile (860-1000) en tenant un blessé à aller chercher ; son voisin D9 le soupçonne 220 pas (disque provisoire de 110 px sur l'entrée). Les derniers sauvetages passent de 1220-1485 (nuit) à 1566-1716. Cause : la règle « entrée connue » d'e242ed2 était trop étroite (demi-tour sur une limite déjà connue). Corrigé (a568551) : prolongement de la ligne d'une entrée, « tell » vers la base ; partie complète 94,9, un seul demi-tour. Un poste à l'entrée reste la vraie réponse au retard d'information.
- Premier pas proposé : mesurer avec `perf/nocom_offline.py` et le journal le retard d'information (pas entre un fait et sa connaissance par chaque drone), puis placer UN poste à l'entrée la plus passée et mesurer le même retard.

**Relais qui reste en place (relais émergent).**
- Règle actuelle (`brain_tasks._tasks_assign`) : un drone sans tâche qui est un point d'articulation du réseau radio réellement entendu (`_real_cut`) reste où il est, tant qu'un drone entendu, n'importe lequel, travaille encore (exploration, va-chercher, porteur, dépose, suiveur). Sinon il rentre se garer.
- `cut_penalty` / `comp_link` complètent cette règle : un point d'articulation qui partirait au-delà de `comp_link` paie un surcoût dans ses préférences.
- Limites : le poste est l'endroit où le drone se trouvait, pas un endroit choisi ; « quelqu'un travaille » vaut pour tout l'essaim, pas pour un drone de l'autre côté de la coupure.
- Les postes (section 5) remplacent ce mécanisme. Le jour où ils sont codés, il faut retirer `_task_cut`, le test `busy` et `cut_penalty` (`comp_link` reste : mode plan et `tasks._connectivity`), et mettre à jour MECANISMES (ligne « Point d'articulation du réseau radio ») et le graphe de l'agent.

## 8. Code : éviter les doublons

- Une seule fonction de valeur pour les zones : inconnu et ancienneté par pièce ou branche, avec la profondeur. Les deux rôles ne diffèrent que par l'étiquette de la mission.
- Un seul « coût d'un pas » par drone, réutilisé par les détours, la liaison et le coût d'opportunité.
- Les branches viennent de `topo` / `keypoints` (déjà calculés), sans nouvelle analyse de la carte.
- Un seul fichier pour la connexité (`brain_conn.py`), comme `brain_avoid.py` pour l'évitement.
