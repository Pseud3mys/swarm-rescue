# Recherche codegraph : le résumé

**Intention** (2026-12-08, dans les mots de l'utilisateur) : rendre l'outil utile « à moi et à l'agent qui travaille
sur le code », couvrir « ce que VS Code ne couvre pas déjà », sans « usine à gaz dès le début ».

Trois niveaux de lecture :
1. **En bref**, juste en dessous.
2. **Les réponses**, une par question, chacune avec ses liens vers le détail.
3. **Le détail** : [RECHERCHE.md](RECHERCHE.md), sources comprises.

Ce résumé suit RECHERCHE.md : quand une section change là-bas, la ligne qui la résume change ici.

---

## En bref

- Un humain ne lit pas le code de bout en bout. Il suit une piste et garde sous les yeux quelques fonctions utiles.
  Les outils de compréhension à part ne sont pas utilisés ; ceux qui survivent vivent dans l'outil de tous les
  jours. ([A1](RECHERCHE.md#a1-comment-on-lit-du-code--ce-quon-fait-vraiment), [A3](RECHERCHE.md#a3-les-interfaces-qui-aident-à-travailler-vue-de-côté-vue-de-dedans))
- Pour un agent, ce qui aide le plus : les valeurs à l'exécution, une recherche par nom au format court, puis les
  liens d'appel et de flux de données. Le graphe sert à ce que la recherche texte ne voit pas. ([C2](RECHERCHE.md#c2-ce-qui-aide-par-ordre-de-preuve))
- Avec les agents, le développeur lit moins de code. Il fixe le plan, relit, vérifie, garde l'architecture.
  L'ancien travail passe aux commandes de l'agent ; la page doit suivre le nouveau. ([G](RECHERCHE.md#g-le-travail-qui-change--le-développeur-et-lagent))
- Les agents écrivent des docs isolées, sans lire l'existant, et mêlent les intentions. La doc doit entrer dans le
  graphe. ([H](RECHERCHE.md#h-la-doc-et-lintention-quand-lagent-écrit), [K](RECHERCHE.md#k-la-doc-comme-partie-du-graphe))
- Ce qui marche ailleurs pour la doc : à côté du code, un genre par doc, des niveaux, des vérifications
  automatiques. ([L](RECHERCHE.md#l-les-systèmes-inventés-pour-ce-problème-et-ce-qui-sert-vraiment))
- Le chat de l'agent est dans VS Code, et Claude y voit tout seul le fichier ouvert. Un lien qui ouvre le bon
  fichier suffit pour commencer. ([J](RECHERCHE.md#j-sintégrer-à-vs-code))
- La suite : cinq chantiers petits ou moyens, chacun utile seul. ([C6](RECHERCHE.md#c6-théorique-ou-utile-et-la-taille-des-chantiers))

---

## Les réponses

### Comment un humain comprend-il du code ?

- On suit une piste (noms, mots) plus qu'une hypothèse, et on se fait un « ensemble de travail ». Les experts lisent
  dans l'ordre d'exécution. ([A1](RECHERCHE.md#a1-comment-on-lit-du-code--ce-quon-fait-vraiment))
- Environ 58 % du temps va à comprendre, et on en fait le moins possible. Aucun des 28 professionnels observés
  n'utilisait d'outil de compréhension. ([A1](RECHERCHE.md#a1-comment-on-lit-du-code--ce-quon-fait-vraiment))
- Quatre familles de questions (Sillito). Trouver un point de départ et élargir : l'éditeur le fait. Comprendre un
  sous-graphe et raisonner sur plusieurs : il faut voir plusieurs fichiers ensemble. ([A2](RECHERCHE.md#a2-les-questions-quon-se-pose-et-celles-qui-sont-dures))
- Les questions dures sont des questions de chemin : « d'où vient cette valeur ? », « pourquoi ceci ne s'est pas
  produit ? ». ([A2](RECHERCHE.md#a2-les-questions-quon-se-pose-et-celles-qui-sont-dures))
- Ce qui a marché : Code Bubbles, Debugger Canvas (un mode du débogueur, pas un remplaçant), Mylyn. ([A3](RECHERCHE.md#a3-les-interfaces-qui-aident-à-travailler-vue-de-côté-vue-de-dedans))

### Qu'est-ce qui aide un agent ?

- Les outils open source se ressemblent : chercher, voir autour, impact, architecture, lire. Leur défaut commun :
  des sorties trop grosses. ([B1](RECHERCHE.md#b1-outils-open-source--ce-quils-offrent-aux-agents))
- Les mesures ([B2](RECHERCHE.md#b2-recherche-sur-les-agents--quelles-commandes-quels-gains)) :

  | Ce qu'on donne à l'agent | Effet |
  |---|---|
  | un débogueur | +11 à +15 points de réussite (debug-gym) |
  | la recherche par nom | la retirer coûte 18 points (LocAgent) |
  | le flux de données | +17 points pour trouver la bonne fonction (ARISE) |
  | une carte d'architecture au départ | +12 % de justesse, −54 % de temps (RIG) |
  | le graphe à la place de la lecture | 10 fois moins de jetons, un peu moins juste (Codebase-Memory) |

- Le minimum va loin. Trouver l'endroit n'est plus le problème principal ; comprendre ce qui s'y passe l'est.
  ([B3](RECHERCHE.md#b3-les-preuves--ce-qui-aide-vraiment-ce-qui-naide-pas))
- Classement des commandes par vue (dessus, côté, dedans, exécution, pourquoi, temps) : [C1](RECHERCHE.md#c1-classement-des-commandes).

### Que couvre déjà VS Code, que manque-t-il ?

- VS Code sert bien : trouver, aller d'appelant en appelé, l'historique ligne par ligne. ([E](RECHERCHE.md#e-les-facettes-du-travail-et-ce-que-vs-code-couvre-déjà))
- Il manque : comprendre un mécanisme sur plusieurs fichiers, l'impact d'un changement, le diff replacé dans
  l'architecture, la trace d'exécution, les fichiers qui changent ensemble, les docs liées au code. ([E](RECHERCHE.md#e-les-facettes-du-travail-et-ce-que-vs-code-couvre-déjà), [D](RECHERCHE.md#d-le-temps--ce-que-lhistorique-git-apprend))
- La règle : une **vue** quand la réponse est une forme (un chemin, des groupes, une étendue) ; une **commande**
  quand c'est une liste ou un fait. ([F](RECHERCHE.md#f-vue-commande-ou-les-deux-))

### Comment le travail change-t-il avec les agents ?

- Les professionnels contrôlent l'agent : un plan d'abord, de petits morceaux, de la relecture. ([G](RECHERCHE.md#g-le-travail-qui-change--le-développeur-et-lagent))
- Le plus dur : comprendre du code qu'on n'a pas écrit (59 %), suivre les changements d'une session à l'autre
  (58 %). 69 % ne suivent plus ligne à ligne. ([G](RECHERCHE.md#g-le-travail-qui-change--le-développeur-et-lagent))
- La compréhension se perd quand on délègue tout ; elle se garde quand on fait expliquer ce qui a été généré
  (86 % au quiz, contre moins de 40 %). ([G](RECHERCHE.md#g-le-travail-qui-change--le-développeur-et-lagent))
- Des outils nouveaux : relire le plan avant le code, l'intention à côté du diff, le diff regroupé par intention.
  ([G](RECHERCHE.md#g-le-travail-qui-change--le-développeur-et-lagent))
- Pour codegraph : l'ancien travail devient des commandes ([C3](RECHERCHE.md#c3-pour-codegraph)) ; la page suit le nouveau ([C5](RECHERCHE.md#c5-troisième-tour--suivre-le-nouveau-travail)).

### La doc et l'intention

- Ailleurs : la doc générée prolifère (Thoughtworks la classe en « prudence ») ; des consignes d'agent écrites par
  un modèle font baisser sa réussite (ETH) ; les agents réutilisent peu le code existant. ([H](RECHERCHE.md#h-la-doc-et-lintention-quand-lagent-écrit))
- Ici : 25 docs créées en 19 jours ; MECANISMES.md cite 28 fichiers de code, aucun ne le cite ; une quinzaine de
  listes « à faire » ; la moitié des commits mêlent au moins 3 changements. ([H](RECHERCHE.md#h-la-doc-et-lintention-quand-lagent-écrit))
- La doc comme partie du graphe : chaque doc reliée au code qu'elle cite, `docs-for`, `docs-check`, et une
  consigne d'écriture en 8 points portée par la skill. ([K](RECHERCHE.md#k-la-doc-comme-partie-du-graphe))
- Les systèmes qui servent : la doc comme du code (Spotify : un nouveau opérationnel en 20 jours au lieu de 60),
  Diátaxis (un genre par doc), C4 (des niveaux de zoom), les registres de décisions (le pourquoi, daté). ([L](RECHERCHE.md#l-les-systèmes-inventés-pour-ce-problème-et-ce-qui-sert-vraiment))

### Ce dépôt au jour le jour

- La boucle : lancer des parties, regarder journaux et vidéos, trouver le mécanisme en cause, faire changer
  l'agent, comparer, écrire une note, committer. ([I](RECHERCHE.md#i-le-travail-au-jour-le-jour--ce-dépôt-puis-ailleurs))
- Explorer sert : le code bouge trop vite pour tout garder en tête, et l'agent redécouvre le code à chaque
  session. ([I](RECHERCHE.md#i-le-travail-au-jour-le-jour--ce-dépôt-puis-ailleurs))
- Ce qui servirait à chaque étape de la boucle : le tableau de [I](RECHERCHE.md#i-le-travail-au-jour-le-jour--ce-dépôt-puis-ailleurs).

### Où vivre : dans VS Code

- Claude Code dans VS Code voit tout seul le fichier ouvert et le texte sélectionné. ([J](RECHERCHE.md#j-sintégrer-à-vs-code))
- Du plus simple au plus lourd : liens `vscode://file`, une skill, une extension VS Code, un volet à côté du chat
  (sans carte interactive), MCP Apps, un serveur MCP. ([J](RECHERCHE.md#j-sintégrer-à-vs-code))

### Que faire, et dans quel ordre ?

| # | Chantier | Taille |
|---|---|---|
| 1 | Un lien « ouvrir dans VS Code » sur chaque case de la carte | petite |
| 2 | Les docs dans le graphe : `docs-for`, `docs-check`, les docs sur la carte | moyenne, en petits morceaux |
| 3 | La skill de l'agent, qui passe par les docs et porte la consigne d'écriture ; puis 5 vraies questions avec et sans | petite |
| 4 | Les changements récents sur la carte : un commit, une session, depuis une date | moyenne |
| 5 | Les fonctions qui ont tourné pendant une partie, d'après le profileur | petite à moyenne |

État (2026-12-08) : 1 existait déjà ; 2 et 3 faits côté CLI et testés (moins d'appels d'outils, justesse égale ou
meilleure après corrections) ; 4 fait (CLI `changes`, onglet « Changements » de la carte, flèches entre commits) ; les
docs sont sur la carte, par sections (fin du 2). Détail : [C6](RECHERCHE.md#c6-théorique-ou-utile-et-la-taille-des-chantiers).

Plus tard ou théorique ici : `tests-for`, l'ensemble de travail à la Code Bubbles, le serveur MCP, le diff regroupé
par un modèle. Le détail et les raisons : [C6](RECHERCHE.md#c6-théorique-ou-utile-et-la-taille-des-chantiers). Ce qui reste à chercher : [4](RECHERCHE.md#4-à-creuser-au-prochain-tour).
