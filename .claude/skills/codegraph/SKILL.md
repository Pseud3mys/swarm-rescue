---
name: codegraph
description: Carte du dépôt en ligne de commande (boîtes de code, liens, docs rangées avec leur code, historique git). À utiliser au début d'une tâche pour voir l'architecture et où le travail récent a lieu ; avant de modifier du code, pour voir tout ce qui l'entoure (appelants, appelés, docs qui en parlent, commits) et ce qui en dépend ; avant d'écrire ou de compléter une doc ; après un changement, pour vérifier la doc. Préférer à une exploration par grep et lectures de fichiers quand la question porte sur « où », « qui utilise », « qu'est-ce qui casse si », « quelle doc ».
---

# codegraph : la carte du dépôt, par niveaux de lecture

Toutes les commandes se lancent depuis la racine du dépôt :
`python -m codegraph.query <commande>` (ici : `.venv312/Scripts/python -m codegraph.query`).
Chaque sortie est courte (une ligne par élément) et finit par `zoomer :`, les commandes pour descendre d'un niveau.
Les chemins affichés sont ceux à passer à Read ; `fichier.py:42` donne la ligne.

## Au début d'une tâche

1. `overview -l 1` (20 lignes) : les grandes parties et leurs sous-parties, les docs d'entrée, les 5 derniers
   commits. `[actif : N]` = fichiers changés dans les 40 derniers commits.
2. `overview -l 2` (~80 lignes) si la tâche touche une partie active : ses liens, ses docs, ses fichiers centraux.
3. `box <id>` sur la partie concernée, puis `context` sur le fichier ou le symbole.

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

- `search <mots>` : noms, descriptions des fichiers et symboles, titres et premières phrases des docs.
  Sans accents, plusieurs mots ; les mots vides (« de », « sans »…) sont ignorés.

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

- Le graphe vient de l'analyse statique. Un appel sur un objet dont le type est inconnu (`grid.cost_to()` quand
  `grid` est un paramètre, `drone.control()` appelé par le simulateur) n'est pas relié : `context` et `impact` le
  listent à part, « appelé aussi par nom », à vérifier en lisant la ligne. Les lectures d'attributs d'un autre objet
  (`grid.free`) n'y sont pas : un grep `\.free\b` les complète.
- Les données échangées par messages (radio) ne sont pas des appels : suivre le chemin avec `path` jusqu'à l'envoi,
  puis `context` sur la fonction qui reçoit.
- Les descriptions de boîtes et de fichiers sont écrites à la construction de la carte ; le code fait foi.
