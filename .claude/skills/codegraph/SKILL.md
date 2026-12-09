---
name: codegraph
description: Carte du dépôt en ligne de commande (boîtes de code, liens, docs rangées avec leur code, historique git). À utiliser au début d'une tâche pour voir l'architecture et où le travail récent a lieu ; avant de modifier du code, pour voir tout ce qui l'entoure (appelants, appelés, docs qui en parlent, commits) et ce qui en dépend ; avant d'écrire ou de compléter une doc ; après un changement, pour vérifier la doc. Préférer à une exploration par grep et lectures de fichiers quand la question porte sur « où », « qui utilise », « qu'est-ce qui casse si », « quelle doc ». Geste de base : `context <nom>` dès qu'un nom de code ou de doc est connu.
---

# codegraph : la carte du dépôt, par niveaux de lecture

Toutes les commandes se lancent depuis la racine du dépôt :
`python -m codegraph.query <commande>` (ici : `.venv312/Scripts/python -m codegraph.query`).
Chaque sortie est courte (une ligne par élément) et finit par `zoomer :`, les commandes pour descendre d'un niveau.
Les chemins affichés sont ceux à passer à Read ; `fichier.py:42` donne la ligne.

## Le geste de base : `context` sur un nom

Ce que l'outil apporte, grep ne le donne pas : le **voisinage** d'un élément. Dès qu'un nom de fichier, de fonction,
de classe ou de doc apparaît (dans la demande, une doc, un grep), lancer `context <nom>` plutôt que de chercher ses
appelants et ses docs à la main. Puis `context` sur les voisins qui comptent (n+1), `impact` avant de proposer un
changement.

## La carte choisit quoi lire, le code conclut

Les noms et résumés de la carte valent ce qu'ils valent : un petit résumé pour un grand morceau de code, écrit par un
petit modèle. Ils disent où regarder, pas ce que fait le code. Donc :
1. `context <nom>` finit par « à lire ensuite » : des plages exactes (le corps, les appels chez les appelants, les
   sections de doc). Les lire, avec Read par plages ou avec `code`.
2. `code <symbole>` sert le vrai code : le corps, les appelés courts en entier, les lignes d'appel chez les appelants
   (`--callers` : tous), et avec `--state` les lignes qui écrivent l'état que le symbole touche. C'est le moyen le
   moins cher de lire ensemble plusieurs morceaux reliés (une règle posée ici, refusée là).
3. Toute affirmation sur ce que fait le code (une cause, un bug, un risque) s'appuie sur une ligne lue, citée en
   `fichier:ligne`, jamais sur un résumé de la carte.
4. Une revue ou une recherche de bug : la carte dit où creuser (état partagé par beaucoup de méthodes, code central,
   changé récemment, `check`) ; ensuite, lire en profondeur, voisin par voisin.

## Le graphe à la manière de grep

Trois commandes sortent des lignes `chemin:ligne: code  [bloc a-b]`, comme grep, mais tirées du graphe : on les
enchaîne avec ses lectures habituelles (sed -n a,bp, Read par plages), le bloc dit quelle plage lire.
- `refs <symbole>` : les vraies références (lignes d'appel, homonymes d'autres classes écartés, objets typés suivis),
  puis les lignes des docs reliées qui le nomment. À la place de `grep -rn nom`.
- `state <attr | Classe.attr>` : un état dans tout le dépôt, rangé en écrit / remis à zéro / modifié / lu, y compris
  par `self.world.x`, `w.x` ou `getattr`. Le bon outil pour les bugs d'état (écrit ici, jamais remis à zéro, lu
  périmé là).
- `impact <x>` : au premier saut, la ligne de chaque appel.

## Au début d'une tâche

1. Un nom est déjà connu : `context <nom>` directement.
2. Sinon : `overview -l 1` (20 lignes), les grandes parties, les docs d'entrée, les derniers commits ; puis
   `box <id>` sur la partie concernée, ou `search <mots>` pour trouver un premier nom.

Si la première ligne dit « carte en retard », les liens des fichiers cités peuvent manquer : le dire, et lire ces
fichiers directement (ou refaire la carte : `python -m codegraph.build`, ~30 s).

## Avant de modifier du code

- `context <fichier | Classe.méthode | fonction>` : où il est, ce qu'il utilise et qui l'utilise (rangés par boîte),
  les sections de doc qui en parlent, ses derniers commits. Un nom ambigu donne la liste des noms exacts.
- `impact <x>` : ce qui dépend de x, par saut et par boîte (appels seulement : les données partagées passent par
  `writes`).
- `docs-for <x>` : les sections qui le citent ; les lire avant de changer un comportement qu'elles décrivent.

Au besoin :
- `writes <attribut>` : quelles méthodes écrivent et lisent `self.<attribut>` (état partagé entre mixins).
- `path <A> <B>` : comment A finit par appeler B.
- `history <x>` : les commits qui ont touché ce symbole, avec leur message (le pourquoi).
- `cochange <fichier>` : ce qui change d'habitude avec lui. Indice faible : ici les commits mêlent plusieurs sujets.

## Ce qui a changé (relire, reprendre après une pause)

- `changes` : le travail en cours non commité (sinon le dernier commit), rangé par boîte, avec les fonctions
  ajoutées (+), modifiées (~), supprimées (-), puis « à vérifier » : le code qui utilise ce qui a changé sans avoir
  été touché, les docs qui en parlent et n'ont pas changé. Même chose : `impact --diff`.
- `changes <commit>` ou `a..b`, `changes -n 5`, `changes --since 2026-12-01` ; ajouter un dossier ou une boîte pour
  ne garder que cette partie (`changes --since 2026-12-01 src/swarm_rescue/solutions`).
- Avant de committer : `changes` pour se relire.

## Chercher

- `search <mots>` : seulement pour trouver un premier nom (noms, descriptions, titres de doc). Ensuite `context`.

## Avant d'écrire ou de compléter une doc

1. `search <sujet>` puis `docs-for <fichiers concernés>` : la doc existe-t-elle déjà ? La compléter plutôt
   qu'en créer une.
2. `docs` : où vivent les docs, rangées dans la boîte du code qu'elles citent.
3. Écrire en suivant la consigne ci-dessous, puis `check`.

### La consigne d'écriture

1. Un sujet, un endroit. Chercher d'abord ; compléter l'existant plutôt que créer.
2. En tête : l'intention en une ou deux phrases, dans les mots de l'utilisateur, avec la date. Ce que l'agent
   suppose est marqué comme hypothèse.
3. Citer le code par son nom exact (`zones.py`, `Classe.méthode`) : c'est ce qui crée le lien dans la carte.
4. Renvoyer plutôt que recopier.
5. Relier dans l'autre sens : une ligne dans la docstring du module (« voir ZONES.md »).
6. Une seule liste « à faire » par sujet, dans la doc du sujet. Chaque point dit d'où il vient : demande de
   l'utilisateur ou idée de l'agent.
7. Ne pas répéter ce qui se lit dans le code.
8. Une note datée (compte rendu d'une série) dit à quelle doc de fond elle se rattache ; ce qui reste vrai y remonte.

## Après un changement

`check` : carte en retard, noms de code cités par les docs et introuvables (renommés ? mettre la doc à jour),
docs isolées, sujets éclatés entre deux docs, docs mêlées, fichiers centraux du travail récent sans doc.
Signaler à l'utilisateur ce qui concerne le changement ; ne pas tout corriger d'office.

## Limites

- Le graphe vient de l'analyse statique. `obj.m()` est relié quand `obj` est typé (paramètre annoté,
  `obj = Classe(...)`, `self.obj`) ou que `m` n'existe qu'une fois dans le dépôt. Sinon (`drone.control()` appelé
  par le simulateur, nom courant) : listé à part, « appelé aussi par nom », à vérifier en lisant la ligne. Les
  lectures d'attributs d'un autre objet (`grid.free`) n'y sont pas : un grep `\.free\b` les complète.
- Les données échangées par messages (radio) ne sont pas des appels : suivre le chemin avec `path` jusqu'à l'envoi,
  puis `context` sur la fonction qui reçoit.
- Les descriptions de boîtes, fichiers et symboles sont écrites à la construction de la carte, en résumé ; le code
  fait foi.
