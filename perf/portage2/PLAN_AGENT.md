# Portage à deux dans l'agent réel : plan (2026-12-10, rien n'est codé)

But : en fin de partie, un drone libre vient aider le dernier porteur. Le banc (`ETAT.md`) donne 20 à 30 % de temps de
portage en moins quand les deux partent ensemble, 10 % quand l'aide rejoint en route.

## Ce que l'agent a déjà
- Le porteur actuel tire le blessé **derrière** lui (`brain_motion.py`) : c'est déjà le « meneur » du banc. Le second
  drone n'a qu'à venir **derrière le blessé et pousser**.
- La route du porteur est déjà diffusée par radio.

## Étapes
Chaque étape se mesure avant de passer à la suivante. Option `buddy_carry`, coupée par défaut.

0. **Borne haute, sans coder l'agent.** Sur des parties déjà jouées (`carry_log` : durée de chaque portage), compter
   combien de pas on gagnerait au mieux sur le dernier sauvetage. Si c'est moins de 50 pas, s'arrêter là.
1. **Qui aide.** Dans `tasks.py` : une tâche « aider le porteur X », prise par enchère, un seul aide par porteur.
   Seulement quand il n'y a plus de blessé libre ni de zone à explorer, pour le porteur qui arrivera le dernier, avec
   assez de route devant lui, et sans virages en couloir étroit.
2. **Rejoindre et saisir** par l'arrière, en mouvement (nouveau fichier `brain_pair.py`).
3. **Porter.** L'aide pousse le long de son levier. Le porteur vise une vitesse plus haute (aujourd'hui 3,2 px/pas ;
   à deux, environ 4,8) avec son modèle d'accélération et de freinage corrigé.
4. **Finir.** Près de la base, le porteur lâche et s'écarte ; l'aide devient le porteur normal et dépose avec la
   règle actuelle (blessé devant).
5. **Se détacher** (blocage, choc, demi-tour) : on revient au portage seul d'aujourd'hui.

## Pièges repérés dans le code
| endroit | problème | réponse |
|---|---|---|
| `brain.py`, fin de portage | un drone qui lâche marque le blessé **sauvé** | cas « lâcher d'un binôme » séparé |
| `brain_drop.py` | deux porteurs réclament la même place de dépose | l'aide n'en prend pas avant de devenir porteur |
| `brain_avoid.py`, `controller.py` | les deux binômes se repoussent (55 px d'écart) | partenaire exclu de l'évitement |
| `brain_avoid.py` | les autres voient deux porteurs indépendants | binôme traité comme un porteur long |
| récupération de blocage | le porteur tourne sur place, la liaison de l'aide résiste | l'aide lâche d'abord |
| radio perdue entre les deux | commandes contraires | l'aide lâche après quelques pas sans nouvelle |
| sémantique | chaque porteur ne voit pas le blessé qu'il tient | position déduite de la pose et du cap |

## Résultat de l'étape 0 (2026-12-10, révisé : aide au repos et au courant par radio)
`python perf/portage2/borne.py`, sur les parties déjà enregistrées (rien rejoué) : 65 parties complètes à plusieurs
drones. L'aide ne peut être qu'un drone **au repos** (mission IDLE ou RETURN) qui **sait** qu'un porteur tire :
l'information part du porteur à la saisie et passe de proche en proche à moins de 250 px.
Gain sur le **dernier sauvetage**, médiane (maximum) :

| hypothèse | 8 parties sans relais (agent actuel) | 65 parties |
|---|---|---|
| n'importe quel drone libre, au courant tout de suite | 141 pas, 0,25 pt (0,42) | 150 pas, 0,24 pt (0,52) |
| au repos, au courant tout de suite | 128 pas, 0,21 pt (0,42) | 0 pas (0,47) |
| **au repos et au courant par radio** | **128 pas, 0,21 pt (0,42)** | **0 pas (0,46)** |

- **Agent actuel : environ 0,2 point.** Sur le dernier portage, une aide arrive dans 7 parties sur 8, vers le quart du
  trajet. La radio change très peu : le porteur revient vers la base, où attendent les drones au repos.
- **Parties anciennes, avec relais** (57 sur 65) : les drones libres tenaient un poste de relais, aucun n'était au
  repos ; une aide n'arrivait que dans 20 parties sur 65.
- Limites : 8 parties seulement pour l'agent actuel (dont les 5 du 04/12 et après : 143 pas, 0,20 pt) ; zones sans
  radio ignorées ; aide qui vole tout droit, et qui, venant de la base, rencontre le porteur **de face** : passer
  derrière le blessé (impossible en couloir étroit) n'est pas compté. Le gain réel sera donc plus bas.

## Ce qu'on peut attendre
Le gain ne touche le score que par le **dernier** sauvetage (estimation ci-dessus, environ 0,2 point). Un point de vie
perdu coûte 0,05 point. Le gain est donc réel mais petit.

## Mesure
Mêmes cartes et mêmes seeds, option coupée puis active (`perf/record_debug.py`) : pas du dernier sauvetage, vie
perdue, blessés sauvés.
