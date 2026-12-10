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

## Résultat de l'étape 0 (2026-12-10)
`python perf/portage2/borne.py`, sur les parties déjà enregistrées (rien rejoué) : 65 parties complètes à plusieurs
drones, 824 sauvetages tous reliés à leur portage. Gain sur le **dernier sauvetage**, médiane (maximum) :

| hypothèse | toutes les parties (65) | grandes cartes, 14 blessés et plus (40) |
|---|---|---|
| plafond physique (aide dès la saisie, durée / 1,5) | 227 pas (1078) | 356 pas, 0,58 pt |
| gain du banc sur tout le portage (29 %) | 198 pas (938) | 309 pas, 0,51 pt |
| l'aide doit d'abord rejoindre | 145 pas (890) | 217 pas, 0,34 pt |
| **prudent** : rejoindre, et n'accélérer que le roulage libre | **113 pas, 0,25 pt (0,51)** | **180 pas, 0,28 pt (0,51)** |

- **Le seuil de 50 pas est passé** : 63 parties sur 65 dans le cas prudent.
- Ordre de grandeur à retenir : **environ 0,25 point sur 100**, au mieux 0,5. Cela vaut 5 points de vie perdus.
- Les gros maximums (900 à 1000 pas) viennent de porteurs presque bloqués : une aide ne règle pas sûrement un blocage.
- Limites : parties jouées par des versions différentes de l'agent (5 seulement du 04/12 ou après : même ordre de
  grandeur, 161 pas en prudent) ; sans limite de temps réel ; distance de l'aide à vol d'oiseau ; couloirs étroits à
  virages (pas de portage à deux), chocs et relais non comptés. Les parties à 1 drone sont écartées.

## Ce qu'on peut attendre
Le gain ne touche le score que par le **dernier** sauvetage (estimation ci-dessus, environ 0,25 point). Un point de vie
perdu coûte 0,05 point. Le gain est donc réel mais petit.

## Mesure
Mêmes cartes et mêmes seeds, option coupée puis active (`perf/record_debug.py`) : pas du dernier sauvetage, vie
perdue, blessés sauvés.
