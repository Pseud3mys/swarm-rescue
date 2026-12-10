# Versions utiles du modèle réel : suivi

Demande de l'utilisateur (2026-12-10) : un document qui suit chaque version utile, V1, V6, V8 et V9mf. Les autres
versions (V0, V2 à V5, V7, V9 à V9bg, V10) sont des essais ; leur détail est dans `ETAT.md`. Réglages :
`perf/modele/reglages.py` (`VERSIONS`). Rappel : seul l'agent réel compte ; le modèle sert à trouver ce qui pèche
et à tester des idées vite (`ETAT.md`, « Pour reprendre »).

## Les quatre versions

| Version | Ce qu'elle ajoute | Statut |
|---|---|---|
| **V1** | Chemin critique (`tb=1`) : avant de prendre un explorateur pour porter, on compare « fin des blessés connus » et « fin des blessés pas encore trouvés ». | base des suivantes |
| **V6** | V1 + loin d'abord (`loin=1`) : les frontières loin de la base d'abord. | remplacée par V8 |
| **V8** | V6 + petites frontières (`fmin=20`) : une frontière de 1 ou 2 cases compte si elle ouvre sur au moins 20 cases inconnues (comme l'agent). | stable jusqu'au 2026-12-10 |
| **V9mf** | V8 + exploration d'abord : les blessés remontent de croisement en croisement, portés par le drone qui quitte la branche finie, posés comme message ; rester groupés ; finir les pièces ; tout ramener à la base à la fin. | **meilleure** (2026-12-10) |

V9mf en détail (`relais.py`, options `rt`, `coh`, `rprox`, `rmsg`, `finir`) : `ETAT.md`, « Exploration d'abord ».

## Les cinq arbitrages (sans vraie solution)

Liste de l'utilisateur (2026-12-10). Aucune n'a de bonne réponse unique : chaque version choisit un point sur chacun.

1. **Explorer ou transporter** : un drone pris pour porter retarde la découverte des blessés restants.
2. **Se disperser ou rester connecté** : dispersés, on explore plus vite ; connectés, l'information circule.
3. **Transport direct ou relais par dépôt** (chaîne de seaux, « bucket brigade ») : un drone fait tout le trajet, ou
   le blessé avance par morceaux, posé puis repris.
4. **Spécialisation ou polyvalence** : des drones à rôle fixe (explorateur, porteur, relais radio), ou tous font tout.
5. **Signe physique ou radio locale** : un blessé posé contre un mur dit « branche finie » sans radio, mais il
   disparaît quand on le reprend ; la radio va plus loin, seulement à 250 px.

Où se place chaque version (lu dans le code) :

| | V1 / V6 / V8 | V9mf |
|---|---|---|
| 1. Explorer / transporter | arbitré en continu par le chemin critique : un explorateur n'est pris que si ça ne repousse pas la fin des inconnus (prévision `chemin_critique`, la même que V10, biaisée) | exploration d'abord. Pendant l'exploration, seuls partent à la base les blessés dont la branche est finie jusqu'à la base, plus les relais. Le gros du transport attend que le groupe n'ait plus rien à explorer |
| 2. Disperser / connecté | dispersés ; les drones libres se postent sur les chemins explorateurs -> base (postes, toutes versions) | + rester groupés (`coh`) : une frontière à plus de 0,8 x la portée radio de tout coéquipier coûte plus |
| 3. Direct / relais | direct : un drone va chercher le blessé et le porte jusqu'à la base | relais par les croisements de l'arbre des chemins : le drone qui quitte une branche finie pose ses blessés au croisement suivant pas fini ; à la fin, direct du croisement à la base |
| 4. Spécialisation / polyvalence | polyvalents : rôle revu à chaque décision | polyvalents ; le rôle vient de la situation (celui qui sort d'une branche porte) |
| 5. Signe / radio | radio seulement (tout en commun à 250 px, au même pas) | radio + signe : le blessé posé dit « branche finie » (`rmsg`) ; vidéo F02 : 16 posés, 4 lus |

L'agent réel : enchère par drone (1 : `opp_cost`, désactivé par défaut, penche vers explorer) ; dispersé ; direct
(la dépose à la porte du mode plan n'est plus utilisée) ; polyvalent ; radio seulement.

## Résultats (2026-12-10, 4 cartes x 3 graines, 10 drones, même code)

Dernier blessé ramené / modèle oracle (plus bas = mieux) :

| | Radio 250 (cible) | Radio infinie | Score officiel estimé (radio 250) |
|---|---|---|---|
| V1 | 1,297 | 1,213 | 93,3 |
| V6 | 1,269 | 1,183 | 93,3 |
| V8 | 1,252 | 1,183 | 93,4 |
| V9mf | **1,216** | **1,165** | 93,4 |

Radio 250, par carte : dernier ramené (tout trouvé), en pas.

| Carte | V1 | V6 | V8 | V9mf |
|---|---|---|---|---|
| M02 | 997 (493) | 972 (470) | 972 (470) | 1043 (508) |
| F01 | 3120 (2358) | 3210 (2353) | 3038 (1437) | **2727 (1093)** |
| F02 | 4563 (2793) | 4183 (2843) | 4183 (2843) | **3658 (1510)** |
| F03 | 2810 (1868) | 2833 (1897) | 2833 (1897) | 2990 (**955**) |

- V9mf trouve tout bien plus tôt sur les trois grandes cartes (F03 : 955 contre 1897).
- Il ne gagne pas partout sur le dernier ramené : sur M02 et F03, le retour est plus lent que V8. Ce qu'il reste
  à gagner est là (section suivante).

## Ce qui a changé V9mf en route (corrections, 2026-12-09 et 10)

1. **Coin oublié** : « moins de 30 cases inconnues = fini » laissait un coin de 15 cases avec un blessé ; fini = plus
   aucune frontière (`finir`).
2. **Ronds à confirmer** : fini = plus de frontière ET plus de blessé vu au lidar à confirmer ; sinon un drone en route
   pour le confirmer était pris pour porter (F02 radio infinie, graines 1 et 2 : fin 4760 -> 3775 et 4715 -> 3705).
3. **Blessé marqué « disparu » à tort** (`partie.py`, arrivée d'un va-chercher) : un drone qui trouvait vide l'ancienne
   place d'un blessé posé ailleurs le marquait disparu même s'il connaissait déjà sa nouvelle place ; l'information
   l'emportait dans tout le groupe et le blessé n'était plus jamais repris (2 parties bloquées jusqu'à la limite).
   Cette correction fait passer V9mf de 1,557 à **1,216** en radio 250.

## Ce que V9mf peut encore gagner (diagnostic du 2026-12-10)

- **La queue de fin** : les blessés aux plus longs retours (700 à 800 pas) partent en dernier. F03 graine 1 : tout
  trouvé à 870, le blessé n° 19 pris à 2365, ramené à 3085. Le transport de V8 ordonne les trajets d'un porteur « le
  plus de détour économisé, puis les plus courts » : bon quand les blessés arrivent au fil de la partie (V8), mauvais
  quand tout est connu d'un coup (V9mf). Piste : le plus long d'abord (`lpt`).
- **Le transport limité par le nombre de drones** (F02) : à la fin, tous portent et la fin tombe sur la borne (travail
  / drones). Piste sans prévision : les drones sans frontière ramènent des blessés pendant l'exploration (`rlib`).
- Essai des deux pistes (2026-12-10, 4 cartes x 3 graines), dernier ramené / oracle :

  | | Radio 250 | Radio infinie | Sauvetage moyen F01 / F02 (radio 250) |
  |---|---|---|---|
  | V9mf | 1,216 | 1,165 | 1707 / 2818 |
  | + `lpt` (plus long d'abord) | 1,207 | 1,160 | 1707 / 2815 |
  | + `rlib` (libres ramènent pendant l'exploration) | 1,203 | 1,184 | 1385 / 2471 |
  | + les deux | **1,190** | 1,182 | 1385 / 2471 |

  Petits gains sur le dernier (F03 surtout : 2990 -> 2803), gros gain sur le sauvetage moyen avec `rlib`. Trois
  graines : l'écart sur le dernier reste du même ordre que le bruit entre graines.

- **Relais sur les trajets qu'on fait déjà** (arbitrage 3, essayé : `rdiv`, voir plus bas) : aujourd'hui le drone qui quitte une
  branche pose ses blessés au croisement suivant pas fini. Il pourrait les porter jusqu'au point où SA route vers sa
  prochaine frontière quitte la route du blessé vers la base : même trajet pour lui, plus de chemin fait pour le blessé.
  Calcul : porter un blessé coûte 1 / 2,4 pas par px, aller à vide 1 / 3,4. Une chaîne de seaux ne réduit donc pas le
  travail total (chaque morceau est porté à 2,4) ; elle ne gagne que les allers à vide, et seulement si les drones sont
  déjà sur la route. C'est le cas d'un drone qui y passe de toute façon, et des drones libres en fin de partie (66 à
  90 % sans rien faire pendant la queue de F03).

- **Retenu : V9mf2 = V9mf + `lpt` + `rlib`** (meilleure version, 1,190 en radio 250). Essai de la dépose là où les
  routes se séparent (`rdiv`, V9mf3, `divergence` dans `relais.py`) :

  | Radio 250, dernier ramené | M02 | F01 | F02 | F03 | Moyenne / oracle | Radio infinie |
  |---|---|---|---|---|---|---|
  | V9mf | 1043 | 2727 | 3658 | 2990 | 1,216 | 1,165 |
  | V9mf2 | 1063 | 2575 | 3708 | 2803 | **1,190** | 1,182 |
  | V9mf3 (+ `rdiv`) | 1063 | 2575 | 3732 | 2805 | 1,193 | 1,183 |

  `rdiv` se déclenche (267 à 450 fois par partie en graine 0, compté à chaque décision), mais ne change rien au
  dernier. Hypothèse : ce qui gagne, c'est le nombre de blessés laissés en route, pas l'endroit. Avancer le point de
  dépôt le long de la route ne fait que déplacer le même travail de portage (2,4 px/pas, qui que ce soit). Le
  dernier dépend de la queue (F02 limité par le nombre de porteurs), pas de là où le relais pose. Gardé en option,
  désactivé dans V9mf2.

## Archivée : V10 (2026-12-10)

Salles fermées (découpage de l'agent, `topo.py`), relais par celui qui sort, retour à la base tout le temps par un
coût global. 1,281 en radio 250. La prévision de fin d'exploration sur laquelle repose le coût global est biaisée
(400 pas trop tôt en début de partie, 500 trop tard à la fin) et utilise la taille de la vraie carte, que l'agent ne
connaît pas : une constante réglée sur nos cartes casserait sur une carte inconnue plus grande. Décision de
l'utilisateur : abandonner la prévision, garder V9mf. Code gardé : `salles.py` (le découpage en salles reste utilisable).

## Refaire ces chiffres

```
python perf/modele_ref.py compare --versions V8 V1 V6 V9mf --range 250 1e6 --seeds 3 --sans-ancien
```
