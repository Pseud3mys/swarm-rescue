# Recherche : comprendre un dépôt, pour un humain et pour un agent

Document vivant. Le plan (partie 1) sert d'ossature et évolue au fil des découvertes. Le rapport (partie 2) se remplit
axe par axe. La synthèse (partie 3) dit ce qu'on en tire pour codegraph. Point de départ : la section 6 du
[README](README.md) (modèles de lecture, questions de Sillito, Code Bubbles, Codebase-Memory).

**Vocabulaire.**
- **Vue de dessus** : où sont les choses, ce qui va ensemble, les grandes dépendances (carte, architecture).
- **Vue de côté** : comment ça marche, le long d'un chemin : qui appelle quoi, dans quel ordre, d'où vient une
  valeur, qu'est-ce qui casse si je change ceci.
- **Vue de dedans** : travailler sur un morceau précis (lire, modifier, vérifier) en gardant sous les yeux ce qui
  compte pour cette tâche.

**Lire d'abord le [résumé](RECHERCHE_RESUME.md)** (moins de 300 lignes) : il pointe vers chaque détail d'ici.

État : **six tours faits** (2026-12-09) ; la synthèse utile est en C6, le dernier tour en M ; la partie 4 liste la suite.

---

## 1. Plan de recherche

Questions de fond :
1. Quelles commandes (outils d'agent, requêtes sur le graphe) aident **vraiment** en pratique, d'après des mesures ?
2. Comment un humain comprend-il du code, et quelles interfaces l'aident pour la vue de côté et la vue de dedans ?
3. Qu'est-ce qui sert aux deux à la fois ?

| Axe | Contenu | État |
|---|---|---|
| **A. L'humain** | | |
| A1 | Modèles cognitifs de la lecture de code, au-delà de Brooks / Pennington : conjectures (Letovsky), recherche d'information (« information foraging »), découpe mentale (« slicing », Weiser), mémoire de travail | fait |
| A2 | Les questions que posent les développeurs, celles qui sont dures (Sillito, LaToza et Myers, Ko), et le temps passé à comprendre (Xia, Roehm, Maalej) | fait |
| A3 | Interfaces : vue de dessus (CodeCity, matrices de dépendances, Sourcetrail, CodeSee), vue de côté et de dedans (Code Bubbles, Code Canvas, Whyline, Reacher, Mylyn), ce qui a marché, ce qui a été abandonné et pourquoi | fait pour côté / dedans ; vue de dessus à creuser |
| **B. Les agents** | | |
| B1 | Outils open source qui donnent un graphe de code aux agents (MCP, CLI) : quelles commandes ils exposent | fait |
| B2 | Recherche : interface de l'agent (SWE-agent), localisation (Agentless, AutoCodeRover, LocAgent, RepoGraph, CodexGraph…), documentation générée (DeepWiki, RepoAgent) | fait |
| B3 | Preuves : ce qui aide vraiment (ablations, résultats négatifs, usage réel des outils dans les traces d'agents) | fait |
| **Seconde phase** (demandée le 2026-12-08) : couvrir ce que VS Code ne couvre pas déjà en usage normal | | |
| D | Le temps : ce que l'historique git apprend (fichiers modifiés ensemble, zones qui bougent, raisons des changements), chez l'humain et chez l'agent | fait |
| E | Les facettes du travail du développeur (s'orienter, localiser, comprendre un mécanisme, préparer un changement, relire un diff, déboguer, tester, documenter, régler, garder l'architecture) : pour chacune, ce que VS Code couvre, ce qui manque | fait |
| F | Pour chaque manque : vaut-il une **vue** (humain), une **commande** (agent), ou les deux ? Quand une visualisation bat-elle le texte ? | fait |
| G | Le travail qui change : avec les agents, le développeur voit de moins en moins le code. L'ancien travail (naviguer, lire, localiser) passe aux commandes de l'agent ; le nouveau (diriger, relire, vérifier, garder la vue d'ensemble) est ce que l'interface doit suivre | fait |
| H | La doc et l'intention quand l'agent écrit : docs isolées, écrites sans lire l'existant ; code en double ; intentions mêlées | fait (mesures de ce dépôt) |
| I | Le travail au jour le jour : la boucle de ce dépôt, où la carte et les commandes y entrent, puis ce qui se généralise | fait |
| J | S'intégrer à VS Code, là où est le chat de l'agent | fait |
| K | La doc comme partie du graphe : modèle, commandes, consigne d'écriture « dense au sens du graphe » | première version |
| L | Les systèmes inventés pour la doc (la doc comme du code, Diátaxis, C4, ADR, Swimm, AGENTS.md, llms.txt…) : ce qui sert vraiment, avec quels gains | fait |
| M | Faire servir un graphe à un agent qui préfère grep : adoption, terminal contre outils typés, recherche par le sens, hooks sur grep | fait (6e tour) |
| **C. Synthèse** | | |
| C1 | Classement des commandes : dessus / côté / dedans, et les autres axes si besoin (temps, exécution, vérification) | première version |
| C2 | Ce qui aide d'après les mesures, à part ce qui est seulement à la mode | première version |
| C3 | Pour codegraph : commandes à offrir à l'agent, vue de côté et de dedans pour l'humain | première version |
| C4 | Seconde phase : ce qui servirait au jour le jour | fait |
| C5 | Troisième tour : la page suit le nouveau travail | fait |
| C6 | Ce qui est théorique, ce qui sert vraiment ; taille de chaque chantier | première version |

---

## 2. Rapport

### A1. Comment on lit du code : ce qu'on fait vraiment

**On ne découpe pas le programme, on se fait un « ensemble de travail ».** Weiser (1982) pensait qu'en déboguant, on
reconstruit mentalement la tranche du programme qui mène à l'erreur (« slice »). Ko et coll. (2006, bilan en 2025)
ont observé des développeurs dans un IDE, sur un vrai programme Java : ils construisent plutôt un **ensemble de
travail**, un morceau flou du graphe de dépendances qui *pourrait* compter. Ils y arrivent en cherchant du texte, en
faisant défiler, en sautant aux définitions, en suivant aussi des dépendances indirectes. Ce qui fait la différence
entre deux développeurs, ce sont surtout leurs **premiers choix** sur ce qui mérite attention. L'opération la plus mal
servie par l'IDE : **revenir** à un endroit déjà vu. Ils perdaient la trace du code utile et devaient le retrouver.

**On suit une odeur, pas une hypothèse.** Dans la théorie de la recherche d'information (« information foraging »),
on navigue comme un prédateur qui suit une piste : les noms, les mots, les liens visibles promettent de
l'information. Chez des développeurs professionnels qui déboguent, les phrases dites à voix haute parlaient bien plus
souvent de suivre une piste que de vérifier une hypothèse (Lawrance et coll., 2013). Et la piste trompe souvent : la
moitié des déplacements menait à moins d'information qu'attendu, pour un coût 40 % plus élevé que prévu (Piorkowski
et coll., cité de seconde main).

**On évite de comprendre, quand on peut.** Roehm et coll. (2012) ont observé 28 professionnels dans 7 entreprises :

| Constat | Développeurs |
|---|---|
| Une méthode récurrente selon le contexte (corriger : reproduire, localiser, corriger, tester) | 26 / 28 |
| Le code source est plus cru que la documentation | 21 |
| Ils manipulent l'interface du programme pour vérifier ce qu'il fait | 17 |
| Ils lancent le débogueur pour voir les valeurs à l'exécution | 16 |
| Ils **copient** du code pour ne pas avoir à le comprendre | 14 |
| Ils partent d'un point de départ et écartent le reste d'après leur expérience | 10 |
| La raison d'être du code et l'usage prévu comptent, mais sont rarement écrits | 10 |
| Ils prennent des notes pour fixer leur modèle mental | 9 |
| **Aucun** n'utilise d'outil dédié à la compréhension | 28 / 28 |

Comprendre n'est pas une tâche en soi : c'est une étape de la correction ou de l'ajout. On en fait le moins possible.

**Le temps passé.** Environ 58 % du temps des développeurs va à comprendre (Xia et coll., 78 professionnels, 3 148
heures enregistrées), dont environ 24 % à naviguer dans le code. Les plus expérimentés y passent une part plus faible.

**L'œil ne lit pas le code comme un texte.** Les débutants lisent le code de façon moins linéaire qu'un texte (70 %
de mouvements dans l'ordre, contre 80 % pour un texte) ; les experts encore moins (60 %) : ils sautent des lignes et
suivent plutôt **l'ordre d'exécution** que l'ordre d'écriture (Busjahn et coll., 2015 ; répliqué en 2020).

### A2. Les questions qu'on se pose, et celles qui sont dures

- **44 types de questions**, en quatre familles selon la part du graphe du code qu'il faut voir pour répondre
  (Sillito, Murphy et De Volder, 2006 et 2008) :

  | Famille | But | Exemples |
  |---|---|---|
  | 1. Trouver les points de départ | savoir où commencer, au début d'une tâche ou dans un projet inconnu | quelle classe correspond à ce message d'erreur ? où cette fonction est-elle faite ? |
  | 2. Élargir depuis ces points | explorer ce qui est directement relié | d'où cette méthode est-elle appelée ? quelles sont les sous-classes ? quelle valeur a cette variable à l'exécution ? |
  | 3. Comprendre un sous-graphe | se faire un modèle d'un ensemble relié | comment ces objets sont-ils liés ? comment les données circulent-elles entre ces parties ? |
  | 4. Raisonner sur plusieurs sous-graphes | comparer, relier, évaluer un changement | quelle différence entre ces deux parties semblables ? quel sera l'impact de ce changement ? où ajouter cette branche ? |

  Les familles 1 et 2 sont bien servies par l'éditeur (recherche, aller à la définition, références). Les familles 3
  et 4 demandent de voir **plusieurs fichiers ensemble** : c'est là que les outils manquent.
- **Les questions d'atteignabilité** sont les plus coûteuses : chercher, le long des chemins possibles du programme,
  les instructions qui répondent à un critère (« d'où peut venir cette valeur nulle ? », « qu'est-ce qui finit par
  écrire ce champ ? »). Sur 460 professionnels, 82 % en jugent au moins une difficile ; on y passe souvent des dizaines
  de minutes ; la moitié des bugs introduits dans une étude en labo leur étaient liés. L'outil REACHER, qui y répond,
  multiplie par 5 la réussite (LaToza et Myers, 2010-2011).
- **« Pourquoi est-ce arrivé ? Pourquoi pas ? »** : 68 % des questions posées en déboguant sont des « pourquoi pas ».
  Le Whyline, qui laisse cliquer sur un résultat et demander pourquoi, a rendu le débogage 8 fois plus rapide dans un
  langage simple, et les experts 3 fois plus souvent victorieux en Java (Ko et Myers, 2004-2009).
- **Les questions sur la raison d'être** (« pourquoi c'est écrit comme ça ? ») sont les plus fréquentes chez les
  développeurs de Microsoft et les moins servies par la recherche (LaToza et Myers, 2010). Le code ne les contient pas ;
  les développeurs gardent un modèle mental riche et passent par l'oral plutôt que par les documents (LaToza, Venolia
  et DeLine, 2006).

### A3. Les interfaces qui aident à travailler (vue de côté, vue de dedans)

**Code Bubbles (2010)** : au lieu de fichiers, des **bulles** de code (une fonction chacune) qu'on dispose côte à côte
sur un grand plan ; un groupe de bulles forme l'ensemble de travail, toujours visible. Point de départ : on passe 35 %
du temps à naviguer entre des morceaux de code (60 à 90 % pour lire et naviguer). Mesuré sur deux tâches : moins de
temps pour comprendre et nettement moins de navigations, surtout moins d'allers-retours répétés.

**Debugger Canvas (Microsoft, 2012)**, la version industrielle : pendant le débogage, chaque appel où l'on entre
**ajoute une bulle** sur la toile, reliée à son appelant ; la toile se range selon les chemins d'appel, pas selon les
fichiers. Plus de 14 000 téléchargements. Sondage : 72 utilisateurs, dont 53 l'utilisaient toujours ; les abandons
viennent surtout de bugs, de lenteur et de fonctions **pas découvertes**, rarement du principe. Il sert le plus pour
les **chemins d'appel longs**, le code relié à l'exécution (fabriques, injection de dépendances), les gros dépôts et
le code inconnu. Leçon de conception : en faire **un mode** de l'environnement habituel, pas un remplaçant.

**Mylyn (2006-2007)** : l'IDE garde, pour chaque tâche, les éléments qu'on a vraiment regardés et modifiés (un
« degré d'intérêt »), et masque le reste. Étude de terrain sur 16 développeurs pendant plusieurs semaines : la part de
modification par rapport à la navigation augmente nettement. C'est l'ensemble de travail, construit automatiquement
à partir de ce qu'on fait.

**Ce qui a été abandonné.** Sourcetrail (graphe d'appels interactif à côté du code), passé en open source en 2019, a été
arrêté en 2021 faute de financement ; une reprise communautaire existe. L'étude de Roehm montre le fond du problème :
les outils de compréhension dédiés ne sont pas utilisés. Ceux qui survivent sont **dans** l'outil quotidien (« aller
à la définition », « retour », Debugger Canvas comme mode du débogueur).

**Ce que ça dit pour codegraph, en l'état.**
1. La vue de côté pour travailler, c'est un **ensemble de travail** : les quelques fonctions qui comptent pour la
   tâche, posées ensemble, reliées par leurs appels, avec un moyen d'y revenir. Pas un fichier, pas tout le graphe.
2. Il se construit **à partir d'une piste** (une recherche, une fonction, un bug), en dépliant ce qui est appelé, et
   l'ordre qui aide est **l'ordre d'exécution**.
3. Les questions dures sont des questions de **chemin** : qu'est-ce qui atteint ceci, qu'est-ce qui écrit cette
   valeur, pourquoi ceci ne s'est pas produit. Les valeurs réelles à l'exécution aident beaucoup (débogueur, Whyline).
4. Les bons noms et les bonnes descriptions sont la piste qu'on suit : leur qualité compte autant que le graphe.

Sources : [Ko et coll., bilan 2025](https://faculty.washington.edu/ajko/papers/Ko2025SeekRetrospective.pdf),
[Ko et coll. 2006](https://faculty.washington.edu/ajko/papers/Ko2006SeekRelateCollect.pdf),
[Weiser 1982](https://courses.cs.washington.edu/courses/cse503/11au/readings/weiser-slicing-icse81.pdf),
[Lawrance et coll. 2013](https://web.engr.oregonstate.edu/~burnett/Reprints/TSE-IFT-2013-asprinted.pdf),
[Roehm et coll. 2012](https://memphis-cs.github.io/comp-7085-8085-2012-fall/papers/Roehm2012ICSE.pdf),
[Xia et coll.](https://xin-xia.github.io/publication/TSE17.pdf),
[Busjahn et coll.](https://huang.isis.vanderbilt.edu/cs8395-f23/paper/linear-order-eye.pdf),
[ordre de lecture, 2020](https://www.se.cs.uni-saarland.de/publications/docs/PSA20.pdf),
[Sillito et coll.](https://bibtex.github.io/FSE-2006-SillitoMV.html),
[LaToza et Myers, atteignabilité](https://memphis-cs.github.io/comp-7085-8085-2012-fall/papers/LaToza2010ICSE.pdf),
[REACHER](https://people.cs.gmu.edu/~tlatoza/papers/vlhcc2011.pdf),
[Whyline Java](https://faculty.washington.edu/ajko/papers/Ko2009JavaWhylineUI.pdf),
[LaToza, Venolia et DeLine 2006](https://www.st.cs.uni-saarland.de/edu/empirical-se/2006/PDFs/latoza06.pdf),
[Code Bubbles](https://www.cs.ucf.edu/~jjl/pubs/p2503-bragdon.pdf),
[Debugger Canvas](https://microsoft.com/en-us/research/wp-content/uploads/2016/02/p1064-213-deline.pdf),
[Mylyn](https://www.st.cs.uni-saarland.de/edu/softmine2007/Papers/mylar.pdf),
[Sourcetrail](https://en.wikipedia.org/wiki/Sourcetrail).

### B1. Outils open source : ce qu'ils offrent aux agents

Tous partent du même principe : extraire le graphe une fois (le plus souvent avec tree-sitter), puis le servir en
commandes, souvent par MCP. Les noms changent ; les fonctions se ressemblent beaucoup.

| Outil | Principe | Commandes principales |
|---|---|---|
| **aider, carte du dépôt** (2023) | pas de commande : une carte jointe à chaque message ; les fichiers sont classés par PageRank, poussé vers les fichiers de la conversation ; taille fixée (1 000 jetons par défaut) | aucune ; la carte liste les définitions importantes, fichier par fichier |
| **Serena** | s'appuie sur les serveurs de langage (LSP), donc des références exactes | `get_symbols_overview` (plan d'un fichier), `find_symbol` (avec ou sans le corps), `find_referencing_symbols` (qui s'en sert, avec un extrait), modification par symbole (`replace_symbol_body`, insérer avant / après) |
| **Outil LSP de Claude Code** (fin 2025) | le serveur de langage directement | aller à la définition, trouver les références, survol (type, doc), plan du fichier, symboles du dépôt, appels entrants et sortants ; certaines opérations ont été signalées défaillantes en 2026 |
| **CodeGraph** (colbymchenry) | graphe tree-sitter local, tenu à jour par un observateur de fichiers | `search`, `context` (le contexte d'une tâche en un appel), `explore`, `callers`, `callees`, `impact`, `node` |
| **GitNexus** | calcule d'avance les groupes, les « processus » (chemins d'exécution) et les scores | `query` (recherche mixte, résultats groupés par processus), `context` (vue complète d'un symbole : références classées, processus où il joue), `impact` (rayon d'effet par profondeur), `detect_changes` (diff git → processus touchés), `rename`, requête libre ; option : dépendances de contrôle et de données à l'instruction près |
| **Codebase-Memory** | voir B2 | 14 commandes, dont chemin d'appels, impact d'un diff, résumé d'architecture, import de traces d'exécution |
| **DeepWiki, CodeWiki** | un wiki du dépôt écrit par un modèle, du haut vers le bas, avec schémas d'architecture et de flux | pages par module ; questions en langage naturel |

Constats :
- Les commandes se rangent en peu de familles : **chercher** un symbole, **voir autour** (appelants, appelés,
  références), **impact** (ce qui casse), **architecture** (résumé, groupes), **lire** le code d'un symbole. Les plus
  récents ajoutent les **processus** : des chemins d'exécution nommés, qui sont une vue de côté.
- Les gains annoncés viennent surtout des auteurs. CodeGraph annonçait 92 % d'appels d'outil en moins, puis, mesuré
  plus soigneusement, 16 % de coût et 47 % de jetons en moins. Un test indépendant le trouve **20 à 43 % plus cher sur
  les questions étroites** (trouver une route, suivre un middleware) : les gros résultats du graphe restent dans la
  conversation et sont relus à chaque tour. Les auteurs eux-mêmes conseillent de le lancer dans un sous-agent.
- Le point faible commun : des **sorties trop grosses**. C'est la leçon de SWE-agent (B2) : un retour court vaut mieux
  qu'un retour complet.

Sources : [carte d'aider](https://aider.chat/2023/10/22/repomap.html),
[analyse de repomap.py](https://deepwiki.com/Aider-AI/aider/4.1-repository-mapping),
[Serena, outils](https://oraios.github.io/serena/01-about/035_tools.html),
[LSP dans Claude Code](https://azukiazusa.dev/en/blog/claude-code-lsp-support),
[CodeGraph](https://github.com/colbymchenry/codegraph),
[test indépendant de CodeGraph](https://dev.to/harrisonsec/i-tested-codegraph-on-hono-the-tool-call-savings-reproduce-the-cost-savings-dont-389p),
[GitNexus](https://cdn.jsdelivr.net/gh/abhigyanpatwari/GitNexus@main/README.md),
[CodeWiki](https://arxiv.org/abs/2510.24428).

### B2. Recherche sur les agents : quelles commandes, quels gains

**L'interface compte autant que le modèle (SWE-agent, 2024).** Même modèle (GPT-4 Turbo), seule l'interface change.
Taux de réussite sur 300 tâches de SWE-bench Lite, 18,0 % avec les choix par défaut :

| Choix d'interface | Réussite | Écart |
|---|---|---|
| Recherche qui **résume** (liste des fichiers qui contiennent le mot) | 18,0 % | référence |
| Recherche **itérative** (un résultat après l'autre) | 12,0 % | −6,0 |
| Pas de commande de recherche | 15,7 % | −2,3 |
| Lecture par fenêtre de **100 lignes** | 18,0 % | référence |
| Fenêtre de 30 lignes | 14,3 % | −3,7 |
| **Fichier entier** | 12,7 % | −5,3 |
| Modification sans vérification de syntaxe | 15,0 % | −3,0 |
| Garder tout l'historique au lieu des 5 dernières sorties | 15,0 % | −3,0 |

Leçons qu'en tirent les auteurs : des actions simples et compactes, des retours informatifs mais courts, des garde-fous
qui arrêtent l'erreur tôt. Deux points surprenants : une mauvaise commande de recherche fait **pire que pas de
commande du tout**, et montrer le fichier entier fait pire qu'une fenêtre.

**Un graphe aide à trouver où intervenir (LocAgent, ACL 2025).** Le graphe contient les dossiers, fichiers, classes et
fonctions, reliés par « contient », « importe », « appelle », « hérite ». L'agent a trois commandes :
- `SearchEntity(mots)` : les entités dont le nom ou le code correspond, avec un extrait ; repliées en simples
  identifiants s'il y en a plus de 3 ;
- `TraverseGraph(départ, sens, sauts, types d'entités, types de liens)` : parcours en largeur, rendu en **arbre
  indenté** dont les liens sont nommés ;
- `RetrieveEntity(id)` : le code complet.

Trouver la bonne fonction parmi 10 propositions, sur SWE-bench Lite : 77 % pour LocAgent, contre 59 à 70 % pour
Agentless, SWE-agent et OpenHands avec le même modèle (Claude 3.5). Retirer une commande, mesuré avec un petit modèle
(Qwen 7B) :

| Version | Bonne fonction dans les 10 |
|---|---|
| Complète | 71,5 % |
| Sans la recherche par nom | **53,3 %** |
| Recherche sans index de mots-clés | 60,2 % |
| Sans le parcours du graphe | 66,1 % |
| Parcours limité aux liens « contient » | 66,4 % |
| Parcours limité à 1 saut | 66,8 % |
| Sans lecture du code complet | 69,3 % |

La **recherche par nom** pèse le plus. Le parcours compte aussi, et ce sont les liens d'appel, d'import et d'héritage
qui apportent, pas la simple arborescence. Effet sur la correction finale : +12 % de réussite (Pass@10, 37,6 % contre
33,6 % pour Agentless).

**Le voisinage d'un symbole, ajouté au contexte (RepoGraph, ICLR 2025).** Le graphe est fait de lignes de code
(définitions et usages) ; on en extrait le voisinage à 1 ou 2 sauts d'un mot cherché, mis à plat en texte.
Gains sur SWE-bench Lite : Agentless de 27,3 à 29,7 %, AutoCodeRover de 19,0 à 21,3 %, SWE-agent de 18,3 à 20,3 %.
Le gain est réel mais modeste, et le coût monte un peu.

**Requêtes structurelles contre lecture de fichiers (Codebase-Memory, 2026).** Un graphe tiré de tree-sitter, servi
en MCP par 14 commandes : recherche de symbole, **chemin d'appels**, requête libre sur le graphe, import de traces
d'exécution, **impact d'un diff git**, **résumé d'architecture**, extrait de code, recherche plein texte, décisions
d'architecture. Comparé à un agent qui lit et cherche dans les fichiers (même modèle, Claude Opus 4.6, 31 dépôts) :

| | Requêtes sur le graphe | Lecture de fichiers |
|---|---|---|
| Qualité des réponses | 0,83 | 0,92 |
| Appels d'outil par question | 2,3 | 4,8 |
| Jetons par question | ~1 000 | ~10 000 |

Le graphe gagne sur les **moyeux** et le **classement des appelants** ; la lecture gagne quand il faut le **code
source complet** ou une liste **exhaustive** des appels (le graphe en manque, surtout avec des macros ou des appels
dynamiques). Les auteurs concluent à un partage des rôles : le graphe d'abord, la lecture pour finir. Limites : un seul
modèle, notes données par l'auteur, pas de comparaison avec un serveur de langage (LSP).

**Une carte d'architecture fournie d'avance (Repository Intelligence Graph, 2026).** Un graphe tiré du système de
build et des tests (composants, exécutables, tests, dépendances), donné à Claude Code, Cursor et Codex sur 8 dépôts :
+12 % de réponses justes, −54 % de temps. Les erreurs passent de « mauvaise idée de la structure » à « mauvais
raisonnement ».

**Le flux de données, à l'instruction près (ARISE, 2026).** Au graphe habituel s'ajoutent des liens « définie ici, lue
là » entre instructions d'une même fonction, et une commande de découpe (« slice ») par flux de données. Par rapport à
SWE-agent : +17 points pour trouver la bonne fonction du premier coup, +15 pour la bonne ligne, +4,7 points de
correction (22 %). Les auteurs vérifient que le gain vient du flux de données, pas de la forme des commandes.
SliceMate (2025), qui fait calculer la découpe par des agents, annonce jusqu'à +34 % pour trouver l'endroit du bug.

**Les valeurs à l'exécution (debug-gym, Microsoft, 2025).** Un agent simple reçoit un débogueur (pdb : points
d'arrêt, pas à pas, afficher une variable). Sur SWE-bench Lite avec Claude 3.7 Sonnet : 37,2 % sans débogueur, 48,4 %
avec, 52,1 % quand le débogueur n'arrive qu'après 5 tentatives de correction. C'est le plus gros gain mesuré de toute
cette revue pour un seul outil, et c'est l'équivalent agent du Whyline et de Debugger Canvas côté humain (A2, A3).

**La documentation écrite d'avance (CodeWiki, 2025).** Un wiki du dépôt, du haut vers le bas, avec schémas
d'architecture et de flux de données. Note de qualité 68,8 % contre 64,1 % pour DeepWiki, jugée par un modèle contre
la documentation officielle des projets. Pas de mesure de son effet sur un agent qui travaille.

**Côté humain avec un modèle (CodeMap, 2026).** Une carte visuelle du dépôt, générée et reliée aux explications du
modèle, testée par 15 développeurs : 79 % de lecture de réponses du modèle en moins, et moins d'exploration sans but
chez les débutants.

### B3. Les preuves : ce qui aide vraiment, ce qui n'aide pas

- **Le minimum va loin.** Un agent de 100 lignes, sans autre outil que le terminal (mini-SWE-agent), atteint
  ~70-74 % sur SWE-bench Verified avec les meilleurs modèles. Claude Code a d'abord indexé le code (plongements
  vectoriels), puis a gardé une **recherche agentique** (glob, grep, lecture) jugée meilleure, plus simple et toujours
  à jour (Boris Cherny, 2025).
- **Les échafaudages de recherche compliqués n'aident pas toujours.** ContextBench (2026, 5 agents, 4 modèles) : les
  agents qui récupèrent plus (rappel) réussissent mieux que ceux qui récupèrent juste (précision) ; les méthodes de
  récupération complexes ne battent pas régulièrement une base simple ; une bonne part du contexte récupéré **n'est
  jamais utilisé**.
- **Comprendre est le goulot.** « Code Understanding is a Bottleneck » (2026) : 69 % des lectures et 56 % des analyses
  ont lieu avant la première modification ; les agents tiennent sur de gros programmes en écrivant de petits scripts
  (grep, exécution) plutôt qu'en lisant ; ils échouent quand il faut vraiment comprendre deux classes pour en
  extraire ce qu'elles ont en commun (moins de 50 % de réussite). Les mesures de compréhension prédisent l'échec,
  mais faiblement.
- **Trouver l'endroit n'est plus le principal problème.** Dans les traces d'OpenHands, SWE-agent et Prometheus, 72 à
  81 % des échecs avaient pourtant trouvé le bon fichier (Majgaonkar et coll., 2025). Les traces qui échouent sont plus
  longues et tournent en rond (Graphectory, 2025).
- **Côté humain, la vitesse coûte la compréhension.** Avec un agent, des étudiants finissent plus vite mais
  comprennent moins bien ce qu'ils ont produit, et savent moins le prolonger seuls ((Im)Paired Programming, 2026, 54
  participants). Ceux qui posent des questions pour comprendre s'en sortent mieux (Anthropic, 2026).

**Ce que ça dit pour codegraph, en l'état.**
1. Une commande de recherche **courte** compte plus que tout le reste ; un mauvais format coûte plus cher que pas
   d'outil.
2. Le graphe sert surtout à **ce que grep ne voit pas** : moyeux, appelants classés, chemins d'appel, impact,
   architecture. Pour le code exact, la lecture reste meilleure.
3. Les sorties gagnent à être **compactes et structurées** : arbre indenté, fenêtre courte, liste repliée au-delà de
   quelques éléments.
4. Le prochain gain n'est plus de trouver l'endroit, mais de **comprendre** ce qui s'y passe : la vue de côté.

Sources : [SWE-agent](https://arxiv.org/abs/2405.15793), [LocAgent](https://arxiv.org/abs/2503.09089),
[RepoGraph](https://arxiv.org/abs/2410.14684), [Codebase-Memory](https://arxiv.org/abs/2603.27277),
[Repository Intelligence Graph](https://arxiv.org/abs/2601.10112), [ARISE](https://arxiv.org/abs/2605.03117),
[SliceMate](https://arxiv.org/abs/2507.18957),
[debug-gym](https://www.microsoft.com/en-us/research/blog/debug-gym-an-environment-for-ai-coding-tools-to-learn-how-to-debug-code-like-programmers),
[CodeMap](https://arxiv.org/abs/2504.04553),
[mini-SWE-agent](https://github.com/SWE-agent/mini-swe-agent),
[recherche agentique de Claude Code](https://newsletter.pragmaticengineer.com/p/building-claude-code-with-boris-cherny),
[ContextBench](https://arxiv.org/abs/2602.05892),
[Code Understanding is a Bottleneck](https://arxiv.org/abs/2610.10610),
[traces de succès et d'échec](https://arxiv.org/abs/2511.00197), [Graphectory](https://arxiv.org/abs/2512.02393),
[(Im)Paired Programming](https://arxiv.org/abs/2607.26375),
[Anthropic, aide de l'IA et compétences](https://www.anthropic.com/research/AI-assistance-coding-skills).

### D. Le temps : ce que l'historique git apprend

**Des liens que le code ne montre pas.** Deux fichiers modifiés ensemble, commit après commit, sont liés même sans
import ni appel : un format de journal et le script qui le lit, une constante et le test qui la vérifie. Sur 45
projets Java, **la majorité des modifications conjointes ne correspond à aucune dépendance du code** (Oliva et Gerosa) ;
elles s'expliquent par un lien de sens ou une dépendance implicite (Zhou et coll., 2019, 27 000 commits). Ajouter ces
liens à ceux du code **améliore le regroupement** des fichiers (Diehl et coll., 2010).

**Prévoir le reste du changement.** Après une première modification, l'outil ROSE propose les autres endroits qui
changent d'habitude avec elle ; un endroit juste figure dans ses 3 premières propositions dans plus de 70 % des cas
(Zimmermann et coll., 2004, 8 projets). C'est la question « n'ai-je rien oublié ? », que ni l'éditeur ni le graphe
d'appels ne posent.

**Où sont les risques.** Les zones qui changent beaucoup, **rapporté à leur taille**, concentrent les bugs : ce
critère distingue les modules fragiles des autres avec 89 % de justesse sur Windows Server 2003 (Nagappan et Ball,
2005). La taille du changement brute, elle, prédit mal. Les outils commerciaux (CodeScene) croisent ces zones avec la
complexité du code ; leurs propres validations sont peu publiées.

**Le pourquoi est dans les messages de commit.** Donner à un agent qui répare le commit qui a écrit la ligne fautive
(« blame ») l'aide : +4,4 % sur Defects4J quand l'endroit est connu, beaucoup plus quand l'endroit est approximatif
(40 à 56 % de réussite là où l'agent sans historique tombe à 0) (HAFixAgent, 2026). Hipikat (2003-2005) recommandait
aux nouveaux venus les commits, tickets et messages liés à leur tâche : ils s'en servaient surtout **au début** de la
tâche.

**Les questions sur les personnes et l'histoire** (« qu'ont fait mes collègues ? », « qui a changé ceci, pourquoi ? »)
forment 78 questions mal servies chez des professionnels ; en assemblant les sources, 94 % de réponses justes en
2,3 minutes (Fritz et Murphy, 2010). Dans ce dépôt, un seul auteur, des agents : la question devient « qu'a changé
l'agent, et pourquoi ? ».

**Ce que VS Code couvre déjà au quotidien** : l'historique d'un fichier (Chronologie), l'auteur et le commit de chaque
ligne (GitLens), le diff. **Ce qui manque** : les fichiers qui changent ensemble, les zones chaudes, l'histoire à
l'échelle d'une **boîte** plutôt que d'un fichier, et les messages de commit rattachés à un symbole.

Pour ce dépôt, un atout : les messages de commit sont longs et disent le pourquoi (les commits de codegraph décrivent
chaque choix). C'est une source de « pourquoi » prête à l'emploi. Une limite : un commit mêle souvent plusieurs
changements (H), ce qui brouille les fichiers « modifiés ensemble ».

### E. Les facettes du travail, et ce que VS Code couvre déjà

Le travail est très morcelé : on change d'activité plusieurs dizaines de fois par heure, et écrire du code n'en prend
qu'une petite part, de 9 à 61 % du temps selon les études (Meyer et coll., 2017). Comprendre en prend ~58 % (A1).

| Facette | Question typique | VS Code, en usage normal | Ce qui manque | Preuves du besoin |
|---|---|---|---|---|
| **S'orienter** (arrivée, retour après absence) | où sont les choses ? | arborescence, recherche | la carte par le sens, noms et descriptions | carte d'architecture : −54 % de temps (RIG) |
| **Localiser** (famille 1 de Sillito) | où est fait X ? | recherche texte, symboles, chat | recherche par **description** | recherche par nom : la commande la plus utile (LocAgent) |
| **Élargir** (famille 2) | qui appelle ? qu'appelle-t-il ? | définition, références, hiérarchie d'appels | appels via `self.x` typés et mixins ; résumé de chaque appel | déjà bien servi : peu de gain à attendre |
| **Comprendre un mécanisme** (famille 3) | comment ça marche de bout en bout ? par où passent les données ? | rien : sauts un par un, onglets | l'ensemble de travail ; le flux de données entre fichiers ; qui écrit, qui lit un état | questions d'atteignabilité : les plus dures (LaToza) ; flux de données : +17 points (ARISE) |
| **Préparer un changement** (famille 4) | qu'est-ce qui casse ? où l'ajouter ? qu'oublié-je ? | références à un niveau | impact transitif ; fichiers qui changent ensemble ; tests concernés | ROSE : 70 % ; modifications conjointes invisibles dans le code (D) |
| **Relire un diff** (le sien, celui d'un collègue, **celui de l'agent**) | qu'a changé ceci, pour quoi, qu'est-ce que ça touche ? | diff ligne à ligne | le diff replacé dans l'architecture : boîtes et chemins touchés, ce qui dépend des lignes changées | comprendre le changement est le premier défi de la relecture (Bacchelli et Bird, 2013) ; 7 développeurs sur 10 approuvent du code d'IA sans bien le comprendre, 18 % ont le contexte pour juger ce qu'il peut casser (enquête 2026, financée par un éditeur) |
| **Déboguer, observer l'exécution** | que se passe-t-il vraiment ? | débogueur (lancé dans 9 % des sessions), journaux et `print` (81 % des développeurs) | la trace d'un passage posée sur le graphe ; un journal relié au code qui l'a produit | débogueur pour l'agent : +11 à +15 points (debug-gym) |
| **Tester, vérifier** | quels tests couvrent ceci ? que relancer ? | explorateur de tests, couverture ligne à ligne | les tests liés à un symbole ; ceux à relancer après un changement | les agents relancent rarement les tests de non-régression (Graphectory) |
| **Documenter, commenter** | la doc est-elle à jour ? où est expliqué X ? | recherche texte | les liens doc ↔ code ; les docs plus vieilles que le code qu'elles citent ; les docstrings qui contredisent le code | détection brute par un modèle : 98 % de fausses alertes, 14 % après filtrage (DocPrism, 2025) |
| **Régler** (paramètres) | quel paramètre agit où ? lesquels ne servent à rien ? | recherche texte | qui lit chaque paramètre, jusqu'où son effet porte ; les paramètres jamais lus | trop de réglages, dont seuls 2 ou 3 choix servent (Xu et coll., 2015) |
| **Garder l'architecture** | les dépendances suivent-elles l'intention ? | rien | l'architecture voulue comparée à la réelle, et les liens qui la violent | « modèles de réflexion » : une vue d'ensemble utile en quelques heures, sur NetBSD et Excel (Murphy et Notkin, 1995-1997) |
| **Savoir pourquoi, et ce qui bouge** | pourquoi c'est ainsi ? qu'est-ce qui change souvent ? | auteur et commit par ligne (GitLens) | modifications conjointes ; zones chaudes ; messages de commit par symbole et par boîte | voir D |

### F. Vue, commande, ou les deux ?

**Ce qu'on sait des visualisations.** Une carte bien faite aide sur les questions de **structure** : CodeCity (une
ville 3D du code) a donné, sur 41 participants, des réponses plus justes et plus rapides qu'un IDE avec tableur
(Wettel et coll., 2011). Mais 62 % des visualisations publiées n'ont jamais été évaluées, et leur effet dépend de la
tâche précise (Merino et coll., 2018). Et un outil de compréhension à part n'est pas ouvert au quotidien (Roehm : 0 sur
28).

**La règle qui s'en dégage.**
- Une **vue** gagne quand la réponse est une **forme** : des groupes, un chemin, l'étendue d'un impact, beaucoup de
  liens à la fois (familles 3 et 4 de Sillito, relecture d'un diff, architecture).
- Une **commande** gagne quand la réponse est une **liste ou un fait** : qui appelle, quels tests, quel paramètre, quel
  commit. Côté agent, c'est la seule forme possible, et elle sert tous les jours sans effort, puisque l'agent l'appelle
  lui-même.
- Les deux reposent sur **la même requête** ; la page la dessine, la CLI l'écrit en texte court.

**Au jour le jour.** Plonger dans un code inconnu, c'est un moment rare. Pour servir chaque jour, la vue doit
s'ouvrir sur un **événement** du travail, pas sur une envie d'explorer :
- **un diff à relire**, surtout celui d'un agent : la carte avec les boîtes et chemins touchés ;
- **une partie qui a mal tourné** : la trace du passage posée sur le graphe (ce dépôt a déjà ses journaux de
  partie) ;
- **un mécanisme à comprendre avant de le changer** : l'ensemble de travail ;
- **un retour après absence** : ce qui a changé, par boîte, depuis la dernière fois.

| Manque | Vue | Commande | Pourquoi |
|---|---|---|---|
| Comprendre un mécanisme multi-fichiers | **oui** : ensemble de travail | oui : `flow`, `path`, `writes` | la réponse est un chemin ; l'agent en a besoin pour comprendre avant de modifier |
| Impact d'un changement | calque sur la carte | **oui** : `impact` | une liste pour agir, une forme pour juger l'étendue |
| Relire un diff | **oui** : diff sur la carte | oui : `impact --diff` | la question la plus urgente avec les agents ; VS Code ne montre que des lignes |
| Trace d'exécution | oui : passages sur le graphe | **oui** : `trace` | le plus gros gain mesuré chez l'agent |
| Tests concernés | non | **oui** : `tests-for` | une liste ; l'agent oublie de relancer les tests |
| Modifications conjointes, zones chaudes | calque discret | **oui** : `cochange`, `hot` | « n'ai-je rien oublié ? » se pose à l'agent à chaque modification |
| Pourquoi (messages de commit) | dans le panneau de détails | **oui** : `history <symbole>` | du texte ; ce dépôt a des messages riches |
| Docs périmées, docstrings fausses | badge sur la case | **oui** : vérification | une liste à corriger ; le modèle seul crie trop souvent au loup |
| Paramètres | calque « qui lit ce paramètre » | **oui** : `param <nom>` | une liste, plus un chemin pour les effets |
| Architecture voulue contre réelle | **oui** : écarts sur la carte | oui : vérification | la réponse est une forme ; la vérification peut tourner seule |
| Élargir (appelants, appelés) | non (VS Code le fait) | déjà : `ego` | déjà couvert au quotidien |

Sources : [Oliva et Gerosa](https://www.ime.usp.br/~gerosa/papers/changecoupling.pdf),
[Zhou et coll. 2019](https://zhoudaihong.github.io/files/2019_ICPC_UEC.pdf),
[Diehl et coll.](https://www.st.uni-trier.de/diehl/pubs/wcre10-clustering.pdf),
[ROSE](https://www.st.uni-trier.de/diehl/pubs/icse04.pdf),
[Nagappan et Ball](https://www.st.cs.uni-saarland.de/edu/recommendation-systems/papers/ICSE05Churn.pdf),
[CodeScene, zones chaudes](https://codescene.io/docs/guides/technical/hotspots.html),
[HAFixAgent](https://arxiv.org/abs/2511.01047),
[Hipikat](https://www.st.cs.uni-saarland.de/edu/softmine2007/Papers/cubranic05a.pdf),
[Fritz et Murphy 2010](https://www.cs.ubc.ca/~fritz/publications.html),
[Meyer et coll. 2017](https://thomas-zimmermann.com/publications/files/meyer-tse-2018.pdf),
[Bacchelli et Bird](https://huang.isis.vanderbilt.edu/cs4278/readings/codereview.pdf),
[relecture du code d'IA, enquête 2026](https://sdtimes.com/coderabbit-survey-finds-most-engineers-dont-fully-understand-the-ai-generated-code-they-approve/),
[Beller et coll. 2018](https://www.spinellis.gr/pubs/conf/2018-ICSE-debugging-analysis/html/BSSZ18.pdf),
[DocPrism](https://arxiv.org/abs/2511.00215), [CCISolver](https://arxiv.org/abs/2506.20558),
[Xu et coll. 2015](https://cs.unibg.it/esecfse_proceedings/fse15/p307-xu.pdf),
[modèles de réflexion](https://www.cs.kent.edu/~jmaletic/cs63902/Papers/Murphy95.pdf),
[CodeCity](https://www.inf.unibz.it/~rrobbes/p/ICSE2011-codecity.pdf),
[Merino et coll. 2018](https://boris.unibe.ch/126936/8/Meri18a-postprint.pdf).

### G. Le travail qui change : le développeur et l'agent

Depuis 2025, l'agent écrit une part croissante du code. Le développeur lit moins de code. Il passe plus de temps à
dire quoi faire, à suivre, à relire et à vérifier. Les facettes de E restent, mais beaucoup changent de main.

**Ce que font les développeurs avec un agent.**
- Sur Claude Code, 79 % des échanges sont de l'**automatisation** (l'agent fait), contre 49 % dans le chat. Dans 36 %,
  l'humain sert de **boucle de retour** : il recolle les erreurs (Anthropic, avril 2025, 500 000 échanges).
- Chez Anthropic, Claude enchaîne ~20 actions seul avant de demander, contre ~10 six mois plus tôt. Les ingénieurs
  disent passer à la conduite des agents, et craignent de perdre l'habitude d'écrire et de critiquer du code
  (décembre 2025, 132 ingénieurs, 53 entretiens).
- Les professionnels **contrôlent** l'agent (13 observés, 99 sondés) :
  - 11 sur 13 fixent la conception par un plan ;
  - 9 sur 13 relisent chaque changement dans leur domaine ;
  - ils avancent par petits morceaux : 1,8 étape par demande en médiane ;
  - ils délèguent l'échafaudage, les tests, la doc, les tâches simples ;
  - ils gardent la planification, la logique métier, la sécurité, et surveillent l'architecture (50 sur 99).
- Chez Microsoft (19 développeurs, Cursor), avancer par étapes réussit à 83 %, tout demander d'un coup à 38 %. Une
  demande qui contient le savoir de l'expert réussit à 64 %, sans lui à 29 %. **Trouver où va le code** reste le
  travail de l'humain.
- Dans une enquête de 2026 (203 développeurs, 79 % sur Claude Code) :

  | Ce qu'ils vérifient | Part |
  |---|---|
  | la sortie comparée à la demande | 63 % |
  | le diff | 56 % |
  | l'approche suivie | 53 % |
  | les tests et l'intégration continue | 38 % |
  | le journal des actions de l'agent | 20 % |

  | Ce qui est dur | Part |
  |---|---|
  | comprendre du code qu'on n'a pas écrit | 59 % |
  | suivre les changements d'un fichier à l'autre et d'une session à l'autre | 58 % |
  | ne pas savoir si c'est juste | 57 % |
  | les gros changements sur plusieurs fichiers | 55 % |

  69 % pensent que la relecture ligne à ligne ne suit plus le débit de l'agent. La moitié a déjà approuvé du code
  mal compris, parce que le réécrire prendrait trop de temps. Plaintes fréquentes : l'agent dit avoir fini alors
  qu'il manque des morceaux (41 %), il en fait trop (41 %).
- METR (16 développeurs expérimentés, 246 tâches, début 2025) : **19 % plus lents** avec l'IA, alors qu'ils se
  croyaient 20 % plus rapides. Le temps passe du code et de la lecture vers demander, attendre et relire. Moins de
  44 % des propositions gardées, 75 % des développeurs lisent chaque ligne.
- En open source, sur 33 596 PR d'agents dans des dépôts populaires, 61 % n'ont aucune relecture visible. Un quart des
  commentaires humains **pilotent** l'agent, au lieu de relire (2 % sur les PR humaines). La relecture devient du
  pilotage.

**Ce qui se perd : la compréhension.**
- Essai contrôlé d'Anthropic (52 ingénieurs, une bibliothèque nouvelle) : même durée, mais 50 % au quiz avec l'IA
  contre 67 % sans. L'écart est le plus grand sur le **débogage**. Ce qui compte, c'est la façon de s'en servir :

  | Façon de faire | Quiz |
  |---|---|
  | générer, puis demander d'expliquer ce qui a été généré | 86 % |
  | demander code et explication ensemble | 68 % |
  | ne poser que des questions de fond | 65 % |
  | tout déléguer, ou déboguer en boucle par l'IA | moins de 40 % |

- Sur 35 participants, son propre code se comprend 20 % plus vite, et on y trouve 11 % de défauts introduits en plus
  (Oertel et coll., 2026).
- On parle de **dette de compréhension** : l'écart entre ce que l'équipe sait de son code et ce qu'il faudrait savoir
  pour le changer. Elle ne se voit pas : vitesse, nombre de PR et couverture restent bons pendant qu'elle grandit.

**Les outils qui suivent ce nouveau travail.**
- **Relire le plan avant le code** : Waypoint (16 professionnels, Claude Code et Codex).
  - Le plan est un fichier du dépôt. Il cite les fichiers et les symboles au lieu de recopier le code ; un clic
    ouvre l'endroit.
  - Chaque hypothèse est marquée : vue dans le dépôt (fichier et symbole donnés), venue d'ailleurs, vérifiée par un
    test, ou sans appui.
  - Les décisions gardent les options écartées. Chaque étape a sa vérification ; après l'exécution, chaque critère
    reçoit sa preuve (commande, sortie).
  - Résultat : plus de contrôle ressenti, hypothèses mieux jugées, engagements tenus à 31 sur 33 contre 11 sur 18,
    aucun test cassé. Mais une relecture deux fois plus longue (18 min contre 8), et pas de meilleure compréhension
    au quiz.
- **Relire un changement sur plusieurs fichiers** (Lund et JetBrains, 17 + 43 développeurs) : « c'est un problème de
  confiance plus que de diff ». Le prototype a trois niveaux :
  - une vue d'ensemble : les raisons, un schéma d'architecture ou de flux de données ;
  - un risque par fichier, plus haut sur le code rarement modifié ;
  - des morceaux : le plus petit ensemble de changements qui vont ensemble, relié à la demande qui l'a produit.

  72 % l'utiliseraient (jugé sur une vidéo, pas à l'usage).
- **L'intention à côté du diff** (Meta, 2026) : le pourquoi du changement, tiré de la conversation avec l'agent ; un
  score d'écart entre ce qui était voulu et ce que fait le diff ; les quelques zones du diff à regarder d'abord.
  L'intention proposée est approuvée à 90 %. Voir l'écart l'a fait baisser un peu.
- **Le diff groupé par intention** : la vue sémantique de CodeRabbit, et semantic-diff (libre), regroupent les morceaux
  de diff de plusieurs fichiers par but (« refonte de l'authentification », « tests »).
- **Les consignes de l'agent** (CLAUDE.md, AGENTS.md) : un nouveau lecteur pour la doc. Sur 2 303 fichiers, ils sont
  longs et durs à lire. On y trouve surtout les conventions, l'architecture et les commandes de construction.
- **Les spécifications d'abord** (Spec Kit, Kiro) : des fichiers de spécification dans plus de 73 000 dépôts. Sur
  88 052 PR fusionnées, ils n'ont pas réduit les défauts (Hill, ESEM 2026). Une seule étude.

**Les facettes, avant et maintenant.**

| Facette (E) | L'agent la prend, avec | Ce qui reste à l'humain | Ce que l'interface suit |
|---|---|---|---|
| S'orienter | `tree`, `box` | garder une image juste d'un système qui bouge sans lui | la carte, avec ce qui a changé |
| Localiser | `search` | vérifier que l'agent est au bon endroit | les endroits choisis par l'agent, sur la carte |
| Élargir | `ego` | presque rien | — |
| Comprendre un mécanisme | `flow`, `path`, `writes` | comprendre assez pour juger un plan | le chemin que le plan touche |
| Préparer un changement | `impact`, `cochange`, `tests-for` | fixer le plan, juger les hypothèses | le plan relié aux symboles, avec l'impact |
| Écrire | l'agent | presque plus rien | — |
| Relire un diff | `impact --diff`, pour se relire | **le cœur du nouveau travail** | le diff groupé par intention, sur la carte, avec un signal de risque |
| Déboguer | `trace`, débogueur | recoller les erreurs ; c'est là que la compréhension baisse le plus | la trace sur le graphe |
| Tester | l'agent écrit les tests | juger si les tests prouvent la bonne chose | la preuve de chaque critère |
| Documenter | l'agent écrit la doc | garder justes les consignes de l'agent | consignes et docs vérifiées contre le code |
| Garder l'architecture | vérification | le rôle qui grandit | les écarts sur la carte après une série de changements |
| Savoir pourquoi | `history` | l'intention vit dans la conversation et le plan, plus seulement dans le commit | le changement relié à la demande |

**Ce qui en sort.**
- L'**ancien travail** (s'orienter, localiser, élargir, lire un mécanisme) passe à l'agent. Il lui faut des
  **commandes** courtes : c'est la liste de C3.
- Le **nouveau travail** (fixer le plan, relire, vérifier, garder l'architecture, suivre plusieurs sessions) est ce
  que la page doit suivre. La carte devient le lieu où l'on voit **ce que l'agent a fait ou va faire**, plus que le
  lieu où l'on lit du code.
- **Garder la compréhension** : générer puis faire expliquer garde l'essentiel (86 %). La page peut servir ce moment :
  après une série de changements, montrer ce qui a bougé et l'expliquer par appel. La lecture actuelle sert déjà à
  ça.
- **La confiance plus que le diff** : les signaux par fichier que la carte connaît déjà (« utilisé par N », zones
  chaudes, code rarement touché) disent où relire avec soin.
- **D'autres outils** que la page : la relecture du plan (à la Waypoint) et le diff groupé par intention se font dans
  l'éditeur ou dans la conversation. codegraph peut les nourrir : citer les symboles d'un plan, donner l'impact de
  chaque morceau.

Prudence : petits échantillons, études surtout de 2025-2026, souvent en prépublication, sur des outils qui changent
vite. Les chiffres de Microsoft et ceux de METR au-delà du résultat principal viennent de résumés des articles, pas
du texte lu en entier.

Sources : [Anthropic, développement logiciel](https://www.anthropic.com/research/impact-software-development),
[Anthropic, le travail en interne](https://www.anthropic.com/research/how-ai-is-transforming-work-at-anthropic),
[Don't Vibe, They Control](https://arxiv.org/abs/2512.14012),
[Why AI Agents Still Need You](https://arxiv.org/abs/2506.12347),
[From Delegation to Action Approval](https://arxiv.org/abs/2611.10058),
[METR](https://arxiv.org/abs/2507.09089),
[relecture des PR d'agents](https://arxiv.org/abs/2605.02273),
[Anthropic, apprentissage](https://www.anthropic.com/research/AI-assistance-coding-skills),
[Comprehension Gap](https://arxiv.org/abs/2611.24216),
[dette de compréhension](https://arxiv.org/abs/2604.13277),
[Waypoint](https://arxiv.org/abs/2611.36197),
[Lund et JetBrains](https://arxiv.org/abs/2606.01969),
[Meta, intention et écart](https://arxiv.org/abs/2607.29516),
[semantic-diff](https://docs.rs/crate/semantic-diff/0.9.0),
[CodeRabbit, vue sémantique](https://coderabbit.ai/blog/introducing-semantic-diff),
[fichiers de consignes](https://arxiv.org/abs/2511.12884),
[Context Engineering](https://arxiv.org/abs/2510.21413),
[spécifications pratiquées](https://arxiv.org/abs/2608.25202),
[Hill, ESEM 2026](https://drops.dagstuhl.de/storage/00lipics/lipics-vol394-esem2026/LIPIcs.ESEM.2026.84/LIPIcs.ESEM.2026.84.pdf).

### H. La doc et l'intention, quand l'agent écrit

Deux défauts reviennent, pour la doc comme pour le code :
1. ce que l'agent écrit est **isolé** dans le graphe, donc dur à retrouver ;
2. il l'écrit **sans lire** ce qui existe ailleurs, et rate des choses importantes.

**Ailleurs.**
- Thoughtworks classe la « prolifération de doc écrite par l'IA » en **prudence** (radar de novembre 2026). Les
  fichiers Markdown s'empilent. Périmés ou contradictoires, ils trompent les outils qui les lisent. Aucune
  vérification automatique ne passe dessus, au contraire du code. Une doc bien tournée donne une fausse impression de
  qualité. Conseil : élaguer et fusionner à la main ; des consignes d'agent courtes, qui renvoient aux docs au lieu de
  les recopier.
- IBM (« Markdown Mayhem », 2026, article de position) : trop d'agents qui mettent à jour trop de fichiers, des
  redites, plus aucune source qui fait foi.
- ETH Zurich (138 tâches, ICLR 2026) : des fichiers de consignes écrits par un modèle font **baisser** la réussite de
  l'agent ; écrits par les développeurs, le gain est faible ou nul. Dans les deux cas, le coût monte de 20 %.
  Conseil : n'y mettre que le minimum.
- Augment (un éditeur, mesures internes) : l'agent lit la doc qui entoure le code. Sur un module avec 226 docs,
  enlever AGENTS.md n'a presque rien changé.
- **Côté code, le même défaut.** Les agents réutilisent peu :
  - au fil des tours, ils lisent moins le code utile, et une logique en double apparaît dans environ la moitié des
    suites de tâches au 5e tour (2026) ;
  - les PR d'agents créent plus de redites que celles des humains, surtout des copies de sens, que les détecteurs de
    copie par mots ratent (2026) ;
  - chez GitClear (un éditeur), le code copié dépasse le code déplacé depuis 2024.

**L'intention.**
- Un commit qui mêle plusieurs buts : 6 à 15 % des corrections chez des humains (Herzig et Zeller, 2013). Ces
  mélanges faussent ensuite l'historique, par exemple les fichiers « modifiés ensemble ».
- Quand la demande se précise en chemin, comme dans une conversation, l'agent la suit moins fidèlement que si elle
  était donnée d'un coup (SLUMP, 2026, Claude Code et Codex). Le remède proposé : un état du projet tenu à part, qui
  garde la demande.
- Un cas rapporté souvent : l'agent interprète, écrit sa lecture dans un document, et la session suivante prend ce
  document pour la demande. L'hypothèse de l'agent est devenue une exigence.

**Ce dépôt** (du 2026-11-20 au 2026-12-08) :
- 29 docs dans le dépôt, dont 25 créées en 19 jours et 5 supprimées par fusion (paquet A en trois versions devenu un
  seul fichier, un récapitulatif, un bilan). S'y ajoutent 11 comptes rendus dans `debug_export` (hors git) et 29
  fichiers de mémoire de l'agent (hors du dépôt).
- **Les docs citent le code, le code ne cite pas les docs.** MECANISMES.md cite 28 fichiers de code et a changé 37
  fois : il est bien tenu. Mais aucun fichier de code ne le mentionne. Un agent qui arrive par le code ne le trouve
  pas. Seules 8 docs sur 29 sont citées par du code.
- Une dizaine de listes « à faire » dans les docs du dépôt (pistes ouvertes, « pour reprendre », « à faire », « à
  creuser »), plus des points ouverts dans plusieurs fichiers de mémoire. Une même idée peut vivre à trois endroits,
  sous trois formulations.
- Les messages de commit font 302 caractères en médiane. La moitié ont au moins 3 parties séparées par « ; », un
  quart au moins 5. Plusieurs intentions par commit, bien plus que chez les humains.
- Les dates ne montrent pas de doc périmée, sauf les docs d'origine du simulateur. Le risque ici est la
  **dispersion** et les redites, pas l'âge.

**Ce qu'un outil de graphe peut faire, sans écrire de doc en plus :**
- mettre les docs dans le graphe : chaque doc reliée aux fichiers et symboles qu'elle cite, et dans l'autre sens,
  « les docs qui parlent de ce fichier » (panneau de détails ; `docs-for <fichier>` pour l'agent, avant de modifier) ;
- avant d'écrire, chercher ce qui existe : `search` pour une fonction, une recherche dans les sections de doc pour une
  note ;
- signaler : symboles cités qui n'existent plus, docs que rien ne cite, deux docs qui citent les mêmes fichiers
  (candidates à fusionner) ;
- montrer l'intention par boîte : les commits qui l'ont touchée, avec leur message ; les listes « à faire » qui la
  citent, avec leur source et leur date.

Sources : [Thoughtworks, prolifération de doc](https://www.thoughtworks.com/radar/techniques/ai-driven-documentation-sprawl),
[IBM, Markdown Mayhem](https://research.ibm.com/publications/markdown-mayhem-taming-the-agentic-documentation-explosion),
[ETH, Evaluating AGENTS.md](https://arxiv.org/abs/2602.11988),
[Augment](https://www.augmentcode.com/blog/how-to-write-good-agents-dot-md-files),
[réutilisation par les agents](https://arxiv.org/abs/2609.35357),
[More Code, Less Reuse](https://arxiv.org/abs/2601.21276),
[GitClear](https://gitclear.com/the_ai_code_quality_maintainability_gap),
[Herzig et Zeller](https://www.st.cs.uni-saarland.de/publications/files/herzig-msr-2013.pdf),
[SLUMP](https://arxiv.org/abs/2603.17104),
[hypothèses devenues exigences](https://community.openai.com/t/repeated-scope-drift-in-long-codex-tasks-agent-generated-assumptions-become-requirements/1409425).
Mesures du dépôt : deux petits scripts de session (citations entre docs et code, messages de commit), non gardés.

### I. Le travail au jour le jour : ce dépôt, puis ailleurs

**Ce dépôt.** 137 commits en 19 jours, environ 7 par jour ; 557 modifications de fichiers de code, 136 de docs. La
boucle qui revient :
1. lancer des parties courtes, ou une série de nuit ;
2. regarder ce qui s'est passé : journaux (zones, replanifications), vidéos de debug, comparaisons de séries ;
3. trouver le mécanisme en cause, souvent sur plusieurs fichiers (évitement, zones, stationnement) ;
4. faire changer l'agent par Claude, relire ;
5. relancer, comparer ;
6. écrire une note, committer, souvent plusieurs changements ensemble.

Où la carte et les commandes entrent dans cette boucle :

| Étape | Question | Ce qui servirait |
|---|---|---|
| 2 → 3 | quel code a produit ce comportement ? | les fonctions qui ont tourné pendant la partie, posées sur la carte ; d'un message de journal à la ligne qui l'écrit |
| 4 | qu'a changé l'agent, et qu'a-t-il oublié de lire ? | les changements sur la carte ; les docs liées aux fichiers touchés |
| 6 | où va cette note ? existe-t-elle déjà ? | les docs qui citent déjà ces fichiers |
| retour après une pause | qu'est-ce qui a bougé ? | les commits depuis une date, par boîte |

**Explorer sert, mais pas comme une plongée dans un code inconnu.**
- L'utilisateur ne peut pas tout garder en tête : ~7 commits par jour, écrits surtout par l'agent. Il a besoin de
  **se réorienter souvent** : où est passé tel mécanisme, qu'est-ce qui a bougé.
- L'agent **redécouvre** le code à chaque session : il repart de zéro, relit, recherche. Une carte donnée au départ
  fait gagner du temps (RIG : −54 %, B2), et les bons liens vers la doc lui évitent de rater ce qui est écrit
  ailleurs (H, K).
- Il a d'autres problèmes que la carte peut aider : il réécrit ce qui existe déjà (H), oublie des fichiers liés,
  perd l'intention d'une session à l'autre (G, H).

Ce qui sert peu ici : naviguer d'appelant en appelé à la main (VS Code le fait).

**Ailleurs.** La même boucle se retrouve dans les études de G : fixer le plan, déléguer, suivre, relire, vérifier.
Les tests et l'intégration continue y remplacent les parties. Les trois problèmes de ce dépôt sont les problèmes
généraux :
- relire les changements de l'agent (56 % lisent les diffs, 69 % disent ne plus suivre ligne à ligne) ;
- le savoir dispersé en fichiers Markdown (H) ;
- l'intention perdue d'une session à l'autre (58 % ont du mal à suivre les changements d'une session à l'autre).

Ce qui est propre à ce dépôt : des parties simulées au lieu de tests, des journaux de comportement, un seul
développeur avec son agent (pas de relecture par d'autres), des docs en français.

### J. S'intégrer à VS Code

Le chat de l'agent est dans VS Code. Une page web à côté oblige à changer de fenêtre. Ce qui existe, du plus simple au
plus lourd :

| Moyen | Ce qu'il permet | Limites | Taille |
|---|---|---|---|
| Liens `vscode://file/<chemin>:<ligne>` dans la page | un clic ouvre le fichier à la bonne ligne dans VS Code ; Claude voit alors le fichier ouvert et la sélection, sans rien faire | la page reste dans un navigateur à part | petite |
| Une skill pour l'agent (un fichier `.claude/skills/…`) | Claude appelle la CLI `python -m codegraph.query` au bon moment | texte seulement | petite |
| Une extension VS Code | la carte dans un onglet de l'éditeur ; clic → fichier à la ligne ; curseur dans l'éditeur → case sur la carte | scripts à sortir de la page (règles de sécurité des onglets) ; une extension à installer et tenir | moyenne |
| Un volet à côté du chat (mod de Claude Code) | texte, boutons, Markdown, une image SVG fixe, à côté de la conversation | pas de script ni de clic dans le dessin, liens `https` seulement : pas la carte interactive | moyenne |
| MCP Apps (page interactive dans le chat) | une vue interactive dans la conversation | Claude sur le web et l'appli, Copilot dans VS Code ; rien de documenté pour l'extension Claude Code | moyenne à grande |
| Un serveur MCP | des outils dédiés pour l'agent | n'apporte rien de plus que la CLI tant qu'elle suffit | moyenne |

Le point clé : Claude Code dans VS Code **voit tout seul** le fichier ouvert et le texte sélectionné. Tout ce qui
ouvre le bon fichier à la bonne ligne passe donc le contexte à l'agent, gratuitement.

Sources : [Claude Code dans VS Code](https://code.claude.com/docs/en/vs-code),
[ligne de commande VS Code](https://code.visualstudio.com/docs/configure/command-line),
[onglets web des extensions](https://code.visualstudio.com/api/extension-guides/webview),
[MCP Apps](https://modelcontextprotocol.io/extensions/apps/overview),
[MCP Apps dans VS Code](https://code.visualstudio.com/blogs/2026/01/26/mcp-apps-support) ; volet à côté du chat :
types de l'API des mods de cette version de Claude Code.

### K. La doc comme partie du graphe

Une doc est un nœud, comme un fichier de code. Ses liens vont vers le code qu'elle cite et vers les autres docs, et
viennent du code qui renvoie à elle. Une bonne doc, au sens du graphe, est **bien reliée** :
- on y arrive depuis le code qu'elle explique ;
- elle renvoie aux autres docs au lieu de les recopier ;
- un sujet n'a qu'un endroit.

Dense au sens du graphe, donc, pas au sens du texte.

**Ce qu'on sait.**
- Cinq défauts de doc (Khan et coll., 2021). Sur 1 000 extraits de doc, 778 en ont au moins un, et 95 % des
  développeurs interrogés disent qu'ils les ralentissent. Deux sont des défauts de graphe :
  - **mêlée** : un passage parle de plusieurs sujets ;
  - **éclatée** : un sujet est réparti sur trop d'endroits.

  Les trois autres : **gonflée** (trop longue), **redondante** (répète ce que l'éditeur montre déjà), **vide** (trop
  pauvre, le plus fréquent).
- Swimm (un éditeur) relie la doc au code : elle cite des extraits, des chemins, des noms. À chaque commit, une
  vérification relit ces références et échoue quand le code cité a changé.
- Claude Code offre déjà des liens que l'agent suit tout seul :
  - **règles par chemin** : un fichier de `.claude/rules/` avec `paths:` en tête est chargé quand Claude lit ou
    modifie un fichier qui correspond. C'est un lien **code → doc** que l'agent suit sans y penser ;
  - **imports** `@chemin` dans CLAUDE.md : chargés au lancement, quatre sauts au plus, sans gain de place. La doc
    conseille moins de 200 lignes par fichier ;
  - **skills** : un SKILL.md court (moins de 500 lignes) qui pointe vers des fichiers lus au besoin.
- Thoughtworks : des consignes d'agent courtes, qui pointent vers les docs au lieu de les recopier.

**Le modèle.**
- Nœuds : chaque doc et ses sections (un titre = une section).
- Liens :
  - section → fichier ou symbole cité par son nom ;
  - section → autre doc ;
  - code → doc, par un renvoi dans la docstring ou une règle par chemin.
- Rangement : une doc va dans la boîte vers laquelle vont la plupart de ses liens, comme un fichier de code.
  Sur la carte, elle se trouve à côté de son code. Seules les docs reliées à rien restent à part.

**Les commandes**, pour la CLI et donc pour la skill :
- `docs-for <fichier | symbole>` : les sections qui le citent, une ligne chacune ;
- `search` cherche aussi dans les titres et la première phrase des sections ;
- `docs-check`, sans modèle, signale :
  - les fichiers et symboles cités qui n'existent plus ;
  - les docs isolées (ni citées, ni citantes) ;
  - deux docs qui citent presque les mêmes fichiers (sujet éclaté : fusionner ?) ;
  - une doc qui cite beaucoup de boîtes différentes (sujet mêlé : découper ?) ;
  - les fichiers très utilisés qu'aucune doc ne cite.

La skill dit à l'agent quand s'en servir :
- avant de modifier un fichier : `docs-for` ;
- avant d'écrire une doc : `search`, puis `docs-for` sur les fichiers concernés ;
- après : `docs-check`.

**La consigne d'écriture.** Elle vit dans la skill (pour l'agent) et `docs-check` la vérifie. Pas de doc de plus.
1. Un sujet, un endroit. Chercher d'abord ; compléter l'existant plutôt que créer.
2. En tête : l'intention en une ou deux phrases, dans les mots de l'utilisateur, avec la date. Ce que l'agent suppose
   est marqué comme hypothèse.
3. Citer le code par son nom exact (`zones.py`, `Classe.méthode`). C'est ce qui crée le lien.
4. Renvoyer plutôt que recopier.
5. Relier dans l'autre sens : une ligne dans la docstring du module (« voir ZONES.md »), ou une règle par chemin.
6. Une seule liste « à faire » par sujet, dans la doc du sujet. Chaque point dit d'où il vient : demande de
   l'utilisateur ou idée de l'agent.
7. Ne pas répéter ce qui se lit dans le code.
8. Une note datée (compte rendu d'une série) dit à quelle doc de fond elle se rattache. Ce qui reste vrai y remonte.

**Taille.**

| Morceau | Taille |
|---|---|
| Extraire les docs dans le graphe : sections, citations par nom (le script de mesure de H le fait déjà en ~100 lignes) | petite |
| `docs-for`, `search` élargi, `docs-check` | petite |
| La skill avec la consigne | petite |
| Les docs sur la carte, dans leur boîte, et dans le panneau de détails | petite à moyenne |
| Règles par chemin, une par boîte | petite, mais à écrire avec l'utilisateur : ce sont des consignes |

En tout : un chantier moyen, fait de petits morceaux utiles chacun seul.

Sources : [Khan et coll. 2021](https://arxiv.org/abs/2102.08486),
[Swimm](https://swimm.io/blog/continuous-documentation-through-continuous-integration-with-swimm),
[CLAUDE.md, règles et imports](https://code.claude.com/docs/en/claude-md),
[skills](https://code.claude.com/docs/en/skills),
[Thoughtworks](https://www.thoughtworks.com/radar/techniques/ai-driven-documentation-sprawl).

### L. Les systèmes inventés pour ce problème, et ce qui sert vraiment

Doc périmée, introuvable, mêlée, sans le « pourquoi » : le problème est ancien. Plusieurs systèmes sont nés pour y
répondre. Peu ont des gains mesurés ; la plupart sont adoptés sur l'expérience.

| Système | Problème visé | Principe | Où | Gain mesuré |
|---|---|---|---|---|
| **La doc comme du code** (g3doc chez Google, TechDocs dans Backstage) | doc périmée, introuvable | la doc vit dans le dépôt, à côté du code, avec un propriétaire, relue comme le code | Google ; Backstage chez Spotify et des centaines d'entreprises | Spotify : arrivée d'un nouveau de 60 à 20 jours (catalogue + docs ; chiffre de l'entreprise). Google : ses meilleures réussites ont traité la doc comme du code |
| **Le catalogue** (Backstage) | savoir à qui et à quoi sert un composant | un graphe des composants, chaque doc accrochée à son composant | idem | compris dans le chiffre de Spotify |
| **Diátaxis** | doc mêlée | quatre genres jamais mélangés : tutoriel, guide pratique, référence, explication | Canonical, Cloudflare, Gatsby, plusieurs centaines de projets | aucun chiffre ; premier effet rapporté : les manques deviennent visibles |
| **Modèle C4** | architecture illisible | des niveaux de zoom : contexte, conteneurs, composants, code | courant en entreprise | aucun chiffre ; les deux premiers niveaux servent le plus (81 et 79 %, le 3e 41 %, enquête d'un éditeur) |
| **Registre des décisions** (ADR) | le « pourquoi » perdu | une décision par fichier court : contexte, décision, conséquences ; jamais réécrit, seulement remplacé | équipes d'architecture ; peu en open source | équipes qui le jugent utile, meilleure coopération (études de cas) ; mais la moitié des dépôts qui l'essaient s'arrêtent avant 5 décisions |
| **Doc liée au code** (Swimm) | doc qui dérive du code | la doc cite des extraits et des noms ; chaque commit vérifie qu'ils existent encore | entreprises clientes | aucun chiffre indépendant |
| **Pyramide inversée** (presse), conclusion d'abord (armée) | on ne lit pas tout | l'essentiel en tête, le détail en dessous | partout | l'œil lit le haut de la page et le début des lignes (Nielsen Norman, 232 personnes) |
| **AGENTS.md, CLAUDE.md** | l'agent ne sait pas comment travailler ici | un fichier de consignes à la racine | plus de 60 000 projets (chiffre d'OpenAI) | écrit par un modèle : moins bien ; par un humain : peu ou pas mieux ; +20 % de coût (ETH) |
| **Skills, règles par chemin** | trop de consignes chargées d'un coup | un fichier court, chargé au bon moment, qui pointe vers le détail | Claude Code | pas de mesure publiée |
| **llms.txt** | un site trop gros pour un modèle | un index Markdown à la racine du site, qui pointe vers les pages | ~9 % des grands sites | 97 % ne sont jamais lus ; les agents de code sont parmi les rares lecteurs |
| **Wikis générés** (DeepWiki, CodeWiki) | pas de doc du tout | un modèle écrit la doc du haut vers le bas | open source | qualité jugée par un modèle (B2) ; pas d'effet mesuré sur le travail |

**Ce qui se dégage.**
- **À côté du code, dans le même flux de travail.** C'est le seul principe avec un gain chiffré en entreprise
  (Spotify), et la leçon de Google.
- **Un genre par doc.** Diátaxis vise exactement la doc « mêlée » de Khan et coll.
- **Des niveaux.** Un haut court qui pointe vers le détail : C4 pour l'architecture, la pyramide inversée pour le
  texte, les skills et les règles par chemin pour l'agent. Les lecteurs, humains ou agents, restent surtout en haut.
- **Le pourquoi dans de petits fichiers datés**, jamais réécrits : les ADR. Le risque connu : on arrête vite.
- **Des vérifications automatiques** des liens vers le code : sinon la doc dérive.
- Les problèmes les plus cités par les praticiens restent les mêmes : doc périmée, incomplète, incohérente (Aghajani
  et coll., 2019-2020, 146 praticiens).

**Pour ce dépôt.**
- La carte a déjà les niveaux de C4 : boîtes, fichiers, fonctions. Les docs peuvent suivre les mêmes niveaux : ce
  résumé en haut, une doc courte par boîte au milieu, le détail en bas.
- Genres présents : explication (MECANISMES.md, ZONES.md), référence (OPTIONS.md), guide pratique (perf/README.md),
  et des **comptes rendus datés** (séries), que Diátaxis ne prévoit pas : ils jouent le rôle de journal.
  docs/README.md mêle état, liste des docs et pistes.
- Les fichiers de mémoire de l'agent marqués « feedback » sont déjà des registres de décisions : courts, datés, avec
  le pourquoi. Mais ils sont hors du dépôt.
- `docs-check` (K) fait le travail de Swimm sans dépendre d'un éditeur.

Sources : [Software Engineering at Google, ch. 10](https://abseil.io/resources/swe-book/html/ch10.html),
[Backstage chez Spotify](https://newsletter.pragmaticengineer.com/p/backstage),
[Diátaxis](https://diataxis.fr/), [Diátaxis chez Canonical](https://ubuntu.com/blog/diataxis-a-new-foundation-for-canonical-documentation),
[C4, enquête 2025](https://icepanel.io/blog/2026-01-21-state-of-software-architecture-survey-2025),
[ADR, étude de cas](https://conf.researchr.org/details/ecsa-2024/ecsa-2024-research-papers/9/Introducing-Architecture-Decision-Records-in-Practice-An-Action-Research-Study),
[ADR en open source](https://conf.researchr.org/details/icsa-2026/icsa-2026-papers/34/Architecture-Decision-Records-Adoption-Impact-and-Developer-Engagement-in-Open-Sou),
[Swimm](https://swimm.io/blog/continuous-documentation-through-continuous-integration-with-swimm),
[Nielsen Norman, lecture en F](https://www.nngroup.com/articles/F-shaped-pattern-reading-web-content/),
[AGENTS.md, Agentic AI Foundation](https://openai.com/index/agentic-ai-foundation/),
[llms.txt, Ahrefs](https://ahrefs.com/blog/llmstxt-study/),
[Aghajani et coll. 2020](https://www.inf.usi.ch/faculty/lanza/PUBS/P/Agha2020a.pdf).

### M. Faire servir un graphe à un agent qui préfère grep (6e tour, 2026-12-09)

Question : nos agents n'ouvrent pas la skill sans qu'on le leur dise, et même poussés, ils reviennent à grep. Ce
problème est-il connu, et qu'est-ce qui marche ?

**L'adoption est le vrai problème, pas la qualité de l'outil.**
- *Navigation Paradox* (2026, Claude Sonnet 4.5 dans Claude Code, 30 tâches, 258 essais) : un serveur MCP donne le
  voisinage d'un fichier dans un graphe d'imports et d'héritage. Quand l'agent l'appelle, il trouve 99,5 % des
  fichiers à modifier, 80 % sinon. Mais il ne l'appelle que dans 42 % des essais, alors que la consigne le demande.
  Une liste de contrôle obligatoire placée **à la fin** de la demande a porté l'adoption à 100 %.
- Un index du dépôt avec graphe d'appels, 30 jours, 467 sessions : environ 46 000 grep contre 600 appels à l'outil.
  Presque tous les appels venaient d'une consigne, d'un hook ou d'un enchaînement qui **nommait** l'outil.
- Le graphe ne gagne que sur les **dépendances cachées** : 99 % des fichiers utiles trouvés, contre 76 % sans. Sur les
  tâches où les mots ou la structure visible suffisent, grep et une recherche par mots-clés font aussi bien ou mieux.

**Le terminal et des sorties à enchaîner battent les outils typés.** *Is Bash All You Need?* (Microsoft et CMU, 2026,
Opus 4.8 et GPT-5.5) : l'agent avec un terminal fait +6 à +25 points de plus qu'avec des outils typés seuls. Ajouter
les outils typés au terminal ne change rien, sauf le coût en jetons. Plus de 94 % des appels au terminal sont
composés (des commandes enchaînées). D'où la CLI au format de grep, plutôt qu'un serveur MCP.

**La recherche par le sens, à côté de grep, pas à sa place.**
- Cursor (mesures de l'éditeur) : une recherche par plongements, apprise sur les traces de l'agent, ajoutée à grep,
  donne +12,5 % de justesse en moyenne (+6,5 à +23,5 selon le modèle). Le mélange des deux fait le mieux.
- Sur Claude Code (turbopuffer, ~50 tâches), le gain est faible. Le sens aide pour du code au même comportement mais
  aux noms différents. grep aide dès qu'un premier nom trouvé se suit d'import en import. L'auteur l'explique par un
  agent tourné vers grep, sans règle sur quand prendre l'autre outil.
- Les chiffres des outils de grep sémantique (mgrep, grepai : de 2 fois à 97 % de jetons en moins) viennent des
  auteurs, sur un seul dépôt, sans mesure de la justesse.
- La recherche classique « du concept au code » (*feature location* : Dit, Revelle, Gethers et Poshyvanyk, 89
  articles, 2013) arrive au même mélange. Le texte (noms, commentaires) trouve des points de départ, les dépendances
  filtrent et étendent, et combiner les deux bat chaque source seule. C'est ce que fait `search` depuis ce jour (texte
  des commentaires et des docs, puis liens du graphe), sans plongements.

**Des hooks qui suivent le grep de l'agent : l'idée existe, sans mesure d'effet.**

| Projet | Moment | Ce qui est ajouté | Ce qu'ils ont appris |
|---|---|---|---|
| archex | **après** Bash, Grep, Glob | chaque résultat ramené au bloc qui le contient, 3-4 lignes, ~80 jetons | un hook « avant » sur Grep seul ne se déclenchait presque jamais, car Claude Code cherche surtout par Bash ; il faut les vrais résultats, pas seulement le motif ; garde de 0,5 s |
| graphe (même idée que la nôtre) | avant Grep, Bash, PowerShell | une ligne si le motif est un nom du graphe | une sortie de code 2 bloque l'appel : toujours sortir en 0 ; ~0,5 s par appel sous Windows ; jamais essayé en vraie session |
| Graphify, code-review-graph | avant | répond par le graphe, puis **refuse** les grep suivants | agressif ; un contournement prévu ; aucune mesure |
| GitNexus | avant Grep, Glob, grep par Bash | contexte structurel et sémantique | page non lue |

Ce qui est ajouté par un hook reste dans la conversation et se relit à chaque tour. Il est limité à 10 000 caractères.

**Ce qu'on en tire pour codegraph.**
1. Notre constat est le constat général : sans un nom d'outil dans la demande, pas d'appel. La qualité ne suffit pas.
2. L'avantage du graphe est limité aux **liens que grep ne voit pas**. Dans ce dépôt, ce sont l'état passé d'un fichier
   à l'autre (`world.near` écrit dans `brain_world`, lu dans `pathing`), les mixins de `Brain`, les objets typés, les
   docs qui décrivent une règle et les homonymes. Le reste, grep le fait.
3. Le meilleur moyen de le donner est de **suivre grep**, sans le remplacer. Un hook *après* Bash et Grep ramène les
   résultats à leurs blocs et ajoute en 2 ou 3 lignes ce que le graphe sait et que grep ne montre pas. Cela tient
   ensemble trois constats : l'outil est nommé au bon moment, en fin de contexte (comme la liste de contrôle), et sans
   changer d'habitude.
4. Personne n'a mesuré ce genre de hook : c'est le trou à combler. Notre banc s'y prête. Il faut des tâches à
   dépendances cachées (A, B), sans consigne, hook ou pas, et une **liste d'éléments attendus** par tâche. On compte
   la part trouvée, comme la couverture des fichiers de *Navigation Paradox*, au lieu de « justesse égale ».

Sources : [Navigation Paradox](https://arxiv.org/html/2602.20048v1),
[index ignoré par les agents](https://dev.to/kentkandiforge/we-built-a-context-system-for-our-coding-agents-they-ignored-it-and-used-grep-58pk),
[Is Bash All You Need? (résumé)](https://datasciocean.com/en/paper-intro/is-bash-all-you-need/),
[Cursor, recherche sémantique](https://cursor.com/blog/semsearch),
[turbopuffer sur Claude Code](https://www.ai.engineer/talks/zKk7sDMGDEQ-benchmarking-semantic-code-retrieval-on-claude),
[grepai](https://yoanbernabeu.github.io/grepai/blog/benchmark-grepai-vs-grep-claude-code),
[60 tâches de recherche de code](https://dev.to/nike-17/i-benchmarked-code-retrieval-for-ai-coding-agents-on-60-tasks-f9h),
[feature location, Dit et coll.](https://www.cs.wm.edu/~denys/pubs/JSME-FL-SurveyCRCV1.pdf),
[archex, hook après la recherche](https://github.com/Mathews-Tom/archex/pull/676),
[graphe, hook sur grep](https://github.com/amelienbergerot/graphe/issues/77),
[Graphify et code-review-graph](https://dev.to/mir_mursalin_ankur/graphify-code-review-graph-build-a-self-updating-knowledge-graph-for-claude-code-and-other-ai-j1m),
[coût des hooks](https://dev.to/paul_irolla_6b5ae261d0224/claude-code-hooks-which-ones-add-tokens-which-cut-them-dpc),
[référence des hooks](https://code.claude.com/docs/en/hooks).

---

## 3. Synthèse pour codegraph

### C1. Classement des commandes

Trois vues ne suffisent pas : trois autres sortent nettement des lectures, l'exécution, le « pourquoi » et le temps.

| Vue | Question | Commandes typiques | Preuves |
|---|---|---|---|
| **Dessus** | Où sont les choses, qu'est-ce qui va ensemble ? | carte d'architecture, groupes, moyeux, points d'entrée, carte classée sous un budget de jetons, wiki | carte fournie d'avance : +12 % de justesse, −54 % de temps (RIG) ; moyeux mieux servis par le graphe que par la lecture (Codebase-Memory) ; carte visuelle utile aux débutants (CodeMap) |
| **Côté** | Comment ça marche le long d'un chemin ? Qu'est-ce qui atteint ceci ? Qu'est-ce qui casse ? | appelants / appelés, chemin entre deux points, processus (chemins nommés), qui écrit / lit cette valeur, découpe par flux de données, impact d'un symbole ou d'un diff | sans parcours du graphe : −5 points (LocAgent) ; flux de données : +17 points (ARISE) ; questions d'atteignabilité : réussite ×5 avec un outil (REACHER), elles causent la moitié des bugs |
| **Dedans** | Travailler sur ce morceau : le lire, le modifier, vérifier | trouver un symbole par son nom, plan d'un fichier, corps d'un symbole par fenêtre, références avec extrait, modifier par symbole, vérification de syntaxe, ensemble de travail | sans recherche par nom : −18 points, la plus forte perte (LocAgent) ; format de recherche et taille de fenêtre : jusqu'à −6 points (SWE-agent) ; ensemble de travail gardé : plus de modification, moins de navigation (Mylyn, Code Bubbles) |
| **Exécution** | Que se passe-t-il vraiment, avec quelles valeurs ? | débogueur (points d'arrêt, pas à pas), trace d'un passage, « pourquoi / pourquoi pas » | débogueur donné à l'agent : +11 à +15 points (debug-gym) ; Whyline : débogage 8 fois plus rapide ; 16 des 28 professionnels lancent le débogueur pour comprendre (Roehm) |
| **Pourquoi** | Pourquoi c'est écrit comme ça ? | résumés, descriptions, décisions d'architecture | question la plus fréquente et la moins servie (LaToza) ; rien de mesuré côté agents |
| **Temps** | Qu'est-ce qui a changé, qu'est-ce qui change ensemble, qu'ai-je oublié ? | diff → impact, fichiers modifiés ensemble, zones chaudes, messages de commit d'un symbole | modifications conjointes : un endroit juste dans les 3 premières propositions à 70 % (ROSE), la plupart invisibles dans le code ; changements fréquents → bugs, 89 % (Nagappan) ; commit fautif donné à l'agent : jusqu'à +38 % quand l'endroit est approximatif (HAFixAgent) |

### C2. Ce qui aide, par ordre de preuve

1. **Les valeurs réelles à l'exécution.** Le plus gros gain mesuré pour un seul outil, chez l'agent (debug-gym) comme
   chez l'humain (Whyline, Debugger Canvas).
2. **Une bonne recherche par nom, au format court.** La plus forte perte quand on l'enlève ; un mauvais format fait
   pire que rien.
3. **Les liens d'appel, d'import, d'héritage et de flux de données.** Gains réels mais modérés (2 à 17 points), plus
   forts quand on descend au flux de données.
4. **Une carte d'architecture donnée au départ.** Gros gain de temps, gain moyen de justesse.
5. **Le graphe à la place de la lecture.** Dix fois moins de jetons, un peu moins juste. Il vaut comme premier pas,
   la lecture reste le dernier.

Ce qui **n'aide pas** ou nuit : les fichiers entiers, les résultats longs ou itératifs, l'historique complet, les
chaînes de récupération compliquées, les gros retours de graphe qui restent dans la conversation.

Pour l'humain, une seule leçon domine : un outil de compréhension **à part** n'est pas utilisé (Roehm : 0 sur 28). Ce
qui survit vit **dans** le geste quotidien, comme un mode (Debugger Canvas) ou un raccourci (« aller à la définition »,
« retour »).

### C3. Pour codegraph

C6 reclasse ces commandes et ces vues par utilité et par taille ; c'est elle qui fixe l'ordre.

**Pour l'agent** : une CLI d'abord (`python -m codegraph.query`), MCP ensuite. Les mêmes requêtes servent la page et
la CLI. Toutes rendent un **texte court** : arbre indenté, une ligne de description par élément, repli au-delà de
quelques résultats, chemin du fichier et ligne pour aller lire.

| Commande | Vue | État |
|---|---|---|
| `tree` / `box` : la carte, noms et descriptions, moyeux et points d'entrée, sous un budget de lignes | dessus | existe ; vérifier la taille de sortie |
| `search <mots>` : symboles par nom et description, repliés au-delà de 3 | dedans | existe ; reprendre le format de LocAgent |
| `ego <symbole>` : appelants et appelés, 1 ou 2 sauts, en arbre | côté | existe |
| `flow <symbole>` : le déroulé dans l'ordre du code, avec conditions et boucles | côté | existe |
| `path <A> <B>` : les chemins d'appel de A jusqu'à B | côté | **à faire** |
| `writes <attribut>` : qui écrit et qui lit une valeur, au-delà de `self` | côté (atteignabilité) | **à faire** (l'état des classes existe déjà dans la lecture) |
| `impact <symbole>` : ce qui dépend, par boîte et par profondeur | côté | **à faire** |
| `trace <point d'entrée>` : ce qui s'exécute vraiment pendant un pas de l'agent, avec les nombres de passages | exécution | **à faire**, et c'est ce que les preuves placent le plus haut |
| `impact --diff [commit]` : un diff replacé dans l'architecture (boîtes, chemins, ce qui dépend des lignes changées) | côté + temps | **à faire** ; sert la relecture du code des agents |
| `cochange <fichier>` : les fichiers qui changent d'habitude avec lui (« n'ai-je rien oublié ? ») | temps | **à faire** |
| `hot` : les zones qui changent le plus, rapporté à leur taille | temps | **à faire** |
| `history <symbole \| boîte>` : les commits qui l'ont touché, avec leur message (le pourquoi) | temps + pourquoi | **à faire** |
| `tests-for <symbole>` : les tests qui l'atteignent, à relancer après un changement | dedans | **à faire** |
| `param <nom>` : qui lit ce paramètre de `config.py`, jusqu'où porte son effet ; les paramètres jamais lus | côté | **à faire** (la v1 lit déjà les paramètres de l'agent) |
| `docs-check` : les docs plus vieilles que le code qu'elles citent, les symboles cités qui n'existent plus | pourquoi + temps | **à faire** ; repérage par dates et noms, sans modèle |

**Pour l'humain** : la carte (vue de dessus) est en bonne voie. La vue de côté et la vue de dedans pour **travailler**
seraient un **ensemble de travail** à la manière de Code Bubbles et Debugger Canvas :
- on part d'une piste (une recherche, une fonction, un fichier, plus tard une trace) ;
- chaque appel cliqué **ajoute** la fonction appelée à côté, reliée à son appelant, rangée dans l'ordre d'exécution
  (gauche → droite, haut → bas) ;
- chaque élément montre son résumé, et son code sur demande ;
- l'ensemble reste là quand on navigue, se retrouve par l'adresse de la page, et garde un « retour » ;
- deux questions s'y posent en un clic : « qui écrit ceci ? » et « comment arrive-t-on ici depuis un point
  d'entrée ? » ;
- plus tard, les nombres de passages et les valeurs d'une vraie trace par-dessus.

La lecture actuelle (déroulé dépliable) en est le début. Ce qui manque : poser plusieurs morceaux côte à côte, le code
réel sur demande, l'ordre d'exécution plutôt que l'ordre du texte, et la trace.

### C4. Seconde phase : ce qui servirait au jour le jour

La plongée dans un code inconnu est faite et marche ; elle sert rarement. Ce qui servirait chaque jour, d'après D, E et
F, s'ouvre sur un **événement** du travail et couvre ce que VS Code ne fait pas :

1. **Relire ce qu'a changé l'agent.** Un commit ou un diff posé sur la carte : boîtes touchées en couleur, chemins
   d'appel touchés, ce qui dépend des lignes changées, les fichiers qui changent d'habitude avec eux mais pas cette
   fois, le message du commit. Côté agent : `impact --diff`. C'est le besoin qui grandit le plus vite (7 relecteurs sur
   10 approuvent du code d'IA sans bien le comprendre).
2. **Comprendre une partie qui a mal tourné.** Une trace de passage (ce dépôt a déjà ses journaux de partie) posée sur
   le graphe : ce qui a tourné, combien de fois, dans quel ordre. Côté agent : `trace`, le plus gros gain mesuré.
3. **Préparer un changement.** Impact transitif, fichiers qui changent ensemble, tests à relancer. Surtout des
   commandes : l'agent les appelle à chaque modification.
4. **Revenir après une absence.** Ce qui a changé depuis une date, par boîte, avec les messages de commit.
5. **Garder les docs et les réglages justes.** Docs périmées, paramètres jamais lus : une vérification qui tourne
   seule, des badges sur la carte.

Ce qu'il ne faut **pas** refaire : la navigation appelant / appelé au quotidien (VS Code la fait), la recherche texte,
l'historique ligne par ligne (GitLens).

### C5. Troisième tour : suivre le nouveau travail

D'après G, le partage est net :
- l'**agent** reçoit l'ancien travail, par les commandes de C3 ;
- la **page** suit le nouveau : voir ce que l'agent va faire, ce qu'il a fait, et garder une image juste du système.

Ce que la page devrait offrir, par ordre d'utilité :

1. **Relire ce qu'a changé l'agent**, en mieux que le point 1 de C4 :
   - les changements groupés par intention, chaque groupe posé sur la carte ;
   - un signal de risque par fichier, tiré de ce que la carte sait déjà : « utilisé par N », zone chaude, code
     rarement touché ;
   - la demande ou le message de commit à côté de chaque groupe.
2. **Suivre plusieurs sessions** : ce que les derniers commits ont touché, par boîte, sur la carte. C'est la deuxième
   difficulté citée (58 %), et l'historique git suffit pour la servir.
3. **Comprendre après coup** : pour un groupe de changements, la lecture actuelle (une ligne par appel) montrée sur
   les fonctions touchées. C'est la façon de faire qui garde la compréhension (86 % au quiz).
4. **Relire un plan** : les fichiers et symboles cités par un plan de l'agent, montrés sur la carte avec leur impact.
   La relecture du plan elle-même se fait dans l'éditeur ou la conversation ; la page sert à juger l'étendue.

Les points 1 et 2 reposent sur la même requête, un ensemble de commits posé sur le graphe, que la CLI rend aussi en
texte (`impact --diff`).

### C6. Théorique ou utile, et la taille des chantiers

Règle : pas d'usine à gaz. Chaque chantier réutilise ce qui existe (le graphe, ses lignes de début et de fin, la page,
la CLI), tient seul, et peut s'arrêter là. Pas de serveur, pas d'extension au départ.

Tailles : **petite** = une séance ; **moyenne** = un à deux jours ; **grande** = plus.

| Chantier | Sert ici ? | Preuves ailleurs | Taille | Verdict |
|---|---|---|---|---|
| Lien « ouvrir dans VS Code » sur chaque case | chaque jour : la carte mène au code, et Claude voit le fichier | — | petite | **utile, en premier** |
| Docs dans le graphe (K) : `docs-for`, `search` élargi, `docs-check`, docs sur la carte | oui : MECANISMES.md n'est cité par aucun code ; 25 docs en 19 jours | Thoughtworks, IBM, ETH, Khan et coll. | moyenne, en petits morceaux | **utile** |
| Skill codegraph pour l'agent, avec la consigne d'écriture des docs (K), puis 5 vraies questions avec et sans | oui : l'agent redécouvre le code à chaque session ; à mesurer, car la recherche texte suffit parfois sur 314 fichiers | LocAgent, RIG ; ETH : consignes minimales | petite | **utile, à tester avant d'ajouter des commandes** |
| Changements récents sur la carte : un commit, une session, depuis une date ; `impact --diff` | chaque jour : ~7 commits par jour, écrits par l'agent | G : relecture, suivi des sessions | moyenne | **utile, le plus gros gain** |
| Fonctions qui ont tourné pendant une partie (comptes d'appels du profileur de `perf/bench.py`) sur la carte | oui : diagnostic d'une partie | debug-gym, Whyline | petite à moyenne | **utile** |
| D'un message de journal à la ligne qui l'écrit | oui : journaux des zones, des replanifications | A2 | petite | utile, petit |
| Les listes « à faire » rassemblées, avec source, date et boîtes citées | oui : une quinzaine d'endroits | SLUMP | petite | utile ; mais c'est d'abord une question d'organisation, à décider par l'utilisateur |
| `cochange`, `hot` | peu : commits mélangés, donc signal bruité ; dépôt jeune | ROSE, Nagappan | petite | plus tard |
| `tests-for` | non : ici, on vérifie par des parties | — | petite | théorique ici |
| Ensemble de travail (à la Code Bubbles) | peu : on lit moins le code | Code Bubbles, Debugger Canvas | grande | théorique pour l'instant |
| Architecture voulue contre réelle | moyen | Murphy et Notkin | moyenne à grande | plus tard |
| Plan de l'agent posé sur la carte (à la Waypoint) | moyen | Waypoint | moyenne à grande | plus tard |
| Diff regroupé par intention (avec un modèle) | oui, mais coûte des appels de modèle | prototypes Meta, CodeRabbit | moyenne | plus tard ; d'abord regrouper par boîte, sans modèle |
| Extension VS Code | oui, si la carte sert chaque jour | — | moyenne | après le lien, s'il ne suffit pas |
| Volet à côté du chat (texte et image) | oui, pour un résumé de session | — | moyenne | après les changements sur la carte |
| Serveur MCP, MCP Apps | non tant que la CLI suffit | — | moyenne | théorique ici |

Ordre proposé :
1. le lien VS Code ;
2. les docs dans le graphe ;
3. la skill, qui passe par les docs et porte la consigne d'écriture, avec son test ;
4. les changements récents sur la carte ;
5. les fonctions qui ont tourné pendant une partie.

Cinq chantiers, petits ou moyens, chacun utile seul.

**Fait le 2026-12-08 (2 et 3, côté CLI).** Commandes `overview -l 1/2/3`, `context`, `impact`, `docs`, `docs-for`,
`search`, `check` (et `path`, `writes`, `history`, `cochange`), skill `.claude/skills/codegraph/SKILL.md` avec la
consigne d'écriture. Test : 5 vraies questions, un sous-agent Haiku avec et un sans.

| | Sans | Avec, 1er tour | Avec, 2e tour (Q1, Q3, Q4) |
|---|---|---|---|
| appels d'outils (Q1 à Q5) | 8, 7, 5, 19, 5 | 10, 7, 6, 10, 3 | 7, –, 5, 12, – |
| jetons (milliers) | 57, 67, 47, 61, 51 | 52, 52, 52, 57, 48 | 53, –, 53, 59, – |
| justesse | bonne | moins complète sur Q3, fausse sur Q4 | égale (Q1, Q4), meilleure (Q3) |

Ce que le 1er tour a appris, corrigé avant le 2e :
- un appel sur un objet de type inconnu (`grid.cost_to()`, un rappel du simulateur) n'est pas dans le graphe. Il
  est maintenant listé à part, « appelé aussi par nom » ;
- `brain._replan` (module.nom) n'était pas reconnu ;
- `impact` coupait sa liste ;
- la ligne « carte en retard » gênait tous les agents : elle ne parle plus que des fichiers liés à l'élément.

Gain modeste en jetons : un sous-agent vide part déjà de ~30 000 jetons de contexte. Le gain est surtout en appels
et en justesse. Reste du chantier 2 : les docs sur la carte.

**Fait le 2026-12-08 (4).** `changes` : le travail non commité (par défaut), un commit, une plage, `-n`, `--since`,
un chemin ou une boîte ; par boîte, fonctions ajoutées, modifiées, supprimées ; « à vérifier » : ce qui utilise le
code changé sans avoir changé, et les docs qui en parlent. `impact --diff` en est l'alias. Sur la carte, l'onglet
« Changements » : préréglages (en cours, dernier commit, aujourd'hui, 7 jours, depuis ma visite), un ensemble ou une
plage (Maj+clic) ; ce qui a changé est cerné de violet, ce qui l'utilise en pointillé. Les commits sont lus une
fois par projet (~35 s, puis en cache) ; le relevé est refait à chaque construction ou par
`python -m codegraph.changes`.

3e série (12 sous-agents Haiku : sans outil, avec la skill, avec la skill et `overview -l 1` donné au départ) :

| appels / milliers de jetons | Q1 retour à la base | Q3 si PlanGrid change | Q6 depuis le 01/12 | Q7 travail en cours |
|---|---|---|---|---|
| sans | 10 / 53 | 7 / 60 | 11 / 103 | 5 / 53 |
| skill | 7 / 52 | 5 / 48 | 9 / 56 | 5 / 50 |
| skill + overview | 8 / 52 | 5 / 49 | 14 / 78 | 5 / 51 |

- Justesse égale sur Q1 et Q7. Sur Q3, la version sans outil, qui lit tout, liste en plus les attributs lus
  directement (`g.free`, `g._dist`) : la carte ne relie pas les lectures d'attributs (limite écrite dans la skill).
- Q6 a montré un défaut : `--since 2026-12-01` prenait l'heure du moment, donc la journée du 01/12 manquait. Corrigé.
  La version sans outil, qui passe par git, a lu deux fois plus de jetons.
- L'overview donné au départ n'apporte rien de mesurable. Donc pas de hook de démarrage : la skill suffit, et
  l'agent lance `overview` quand il en a besoin.

**Fait le 2026-12-09 : 4e série, vraies tâches en cours, Sonnet.** Trois pistes ouvertes de docs/README.md
(sorties après la dépose, retour selon le temps réel, portes), lecture seule, une relance chacune ; plus une revue
ouverte (bugs, incohérences, doc contre code). Trois façons : skill présente sans rien dire, consigne d'une ligne
(« passe d'abord par la skill codegraph »), interdiction.

| appels / milliers de jetons, 1er tour | T1 dépose | T2 temps réel | T3 portes | revue ouverte |
|---|---|---|---|---|
| skill présente, rien dit | 10 / 54 | 9 / 49 | 20 / 62 | – |
| consigne d'une ligne | 8 / 55 | 7 / 47 | 8 / 57 | 40 / 170 |
| sans codegraph | 14 / 59 | 15 / 60 | 14 / 86 | 63 / 316 |

- **Sans consigne, aucun agent n'ouvre la skill** (0 sur 3), alors que sa description est dans leur liste (vérifié
  dans les traces). C'est le constat de Roehm (A1) côté agent.
- Avec la consigne : 30 à 50 % d'appels en moins, justesse égale sur T1 et T2. Mais les agents s'en servent comme
  d'un grep (`search`, un `context`, puis grep) ; sur T3, la recherche rate la doc (piste 9) et l'agent n'en cite
  aucune.
- Revue ouverte : la carte ne sert qu'à s'orienter ; elle ne dit pas ce qui est faux. La version sans outil, deux
  fois plus chère, a trouvé le bug le plus grave (verdict « non sauvé » après la dépose jamais appliqué).
- Corrigé après la série : la skill met `context <nom>` en geste de base ; appels sur un objet local typé
  (`grid: PlanGrid`, `g = PlanGrid()`) ou à nom de méthode unique reliés (les 8 appelants de `frontiers` étaient
  hors du graphe, donc hors d'`impact`) ; homonymes courants (`reset`, `pre_step`) écartés ; `context` sur une doc ou
  une section donne les mêmes liens que la carte (même modèle, `page_model`), et un fichier de code montre les docs
  qu'il nomme.
- Reste à décider : une ligne dans un CLAUDE.md du dépôt, puisque la skill seule n'est pas ouverte.

**Fait le 2026-12-09, suite : 5e série et ce qu'elle a changé.** Sonnet, lecture seule. A = cycle de vie d'un
blessé et contrôle après dépose ; B = tout ce qui dépend de la règle des amas suspects ; C = « explore le multi-agent
et où en est la mise à jour de la com ».

| appels / milliers de jetons | A | B | C | revue ouverte |
|---|---|---|---|---|
| sans codegraph | 9 / 74 | 21 / 64 | 7 / 60 | 63 / 316 (4e série) |
| mini-ligne « le dépôt a une skill codegraph » | 0 sur 2 ouvrent la skill | | | |
| consigne qui pousse, 1er essai | 12 / 77 | 8 / 64 | | 54 / 261 |
| consigne qui pousse, 2e essai (après `refs`, `state`) | 10 / 66 | 7 / 59 | 9 / 60 (consigne dans la demande) | |

- Justesse égale partout : A trouve chaque fois le verdict « non sauvé » inopérant ; B la cascade et l'anneau
  ajouté hors du masque des zones mortelles ; C la même conclusion avec ou sans carte (`docs/paquet_A.md`, priorité
  baissée). La revue avec outil n'a pas retrouvé ce verdict.
- **Ce que font les agents avec la skill** : ils l'ouvrent si on le leur dit, lancent `search` ou `overview`, puis
  reviennent à `grep -n` et `sed -n a,bp`. Aucun n'a lancé `code`, `refs`, `state`, ni suivi « à lire ensuite ».
- **Le blocage est à l'entrée** : ils partent d'un **concept** (« amas suspect », « blessé », « com »), pas d'un nom.
  `search amas suspect` ne sortait qu'une section de doc, pas `PlanGrid.frontiers` : la règle n'est décrite que dans
  des commentaires et dans MECANISMES.md. Sans nom de départ, aucune commande de graphe n'est lancée.

Implémenté ce jour (tests : 51) :
- `code <symbole> [--callers] [--state]` : le vrai code d'un symbole et, découpés, ses appelés courts, ses lignes
  d'appel, l'état qu'il écrit ; `context` finit par « à lire ensuite » (plages exactes) ;
- au format de grep (`chemin:ligne: code  [bloc a-b]`), pour se brancher sur l'habitude grep puis `sed -n` :
  `refs <symbole>` (vraies références puis lignes de doc qui le nomment), `state <attr | Classe.attr>` (écrit, remis
  à zéro, modifié, lu, dans tout le dépôt, y compris `self.world.x` et `getattr`), premier saut d'`impact` ;
- `search` pour un **concept** (concepts.py) : commentaires, docstrings et chaque ligne de doc, ramenés au symbole
  qui les contient ou qu'ils citent ; puis ce que le graphe relie entre ces symboles (appel, état écrit par l'un et
  lu par l'autre) et les noms du code qui vont avec les mots. `search amas suspect` donne maintenant
  `PlanGrid.frontiers`, `_mark_near`, le lien « `_mark_near` écrit `near`, `frontiers` le lit » et `blob_max_cells`,
  `check_near`, `_near_t`.

**Fait le 2026-12-09 : le hook après grep, et sa mesure.** `codegraph/hook.py`, branché dans `.claude/settings.json`
(PostToolUse, Bash, Grep, PowerShell). Après un grep, il ajoute au plus 4 lignes :
- un nom : les vrais appelants, ou les homonymes que grep mélange ;
- un attribut : où il est écrit, remis à zéro, lu ;
- des mots : les symboles reliés par les commentaires et les docs, le lien entre eux, les noms du code qui vont avec.

Il se coupe par `codegraph/out/hook.off`. Mesure : Sonnet, aucune consigne, énoncés A et B mot pour mot ; une grille
d'éléments attendus (15 pour A, 16 pour B), gardée **hors du dépôt**. Un premier passage a été jeté : les agents
avaient trouvé la grille dans le dépôt et la citaient.

| | A sans hook | A avec hook | B sans hook | B avec hook |
|---|---|---|---|---|
| éléments trouvés | 14,5 / 15 | **15 / 15** | 15 / 16 | **16 / 16** |
| appels d'outils | 26 | 20 | 12 | 15 |
| jetons (milliers) | 91 | 100 | 65 | 64 |
| durée | 95 s | **207 s** | 114 s | 98 s |
| interventions du hook | – | 8 | – | 8 |

- Sonnet est déjà presque au plafond sans aide : l'écart de justesse tient en un élément par tâche, sur un seul
  essai par bras. Ce n'est pas une preuve, c'est un signe.
- Un effet se suit dans la trace. Au premier grep de B (« suspect|suspicious|amas »), le hook a donné les noms du
  code liés aux mots, dont `kill_img` et `kill_radius`. Le grep suivant de l'agent les reprend. Son rapport est le seul
  des deux à dire que l'anneau d'un amas échappe au masque des zones mortelles (B4).
- Aucun agent n'a lancé une commande `codegraph`. Ils ont lu ce que le hook ajoutait et sont restés sur grep et
  Read : le graphe sert sans changer leurs habitudes, ce que § M visait.
- Défauts vus :
  - du bruit venu du modèle hors agent (`saved`, `world.near` écrits d'abord dans `perf/modele/partie.py`) et de
    `debug_view` : il faudrait mettre le code de l'agent en tête ;
  - la durée : 1 à 4 s par grep, A avec hook a pris deux fois plus de temps.
  
  Prochain pas : un index d'état calculé à la construction de la carte, et le code central d'abord.
- A avec hook a aussi trouvé deux points nouveaux, que le code confirme :
  - `nearest_own` ne filtre pas l'état à la saisie (world.py:339) ;
  - `FusedObject.t_carried` n'est lu nulle part.

---

## 4. À creuser au prochain tour

- Les zones chaudes de CodeScene et les modifications conjointes : validations publiées au-delà de l'éditeur ; seuil
  utile (combien de commits communs avant de parler de lien).
- La relecture de diff assistée : un diff groupé par intention ou posé sur l'architecture, mesuré à l'usage (G n'a
  trouvé que des prototypes jugés sur vidéo).
- L'intention d'un changement : la tirer des messages de commit de ce dépôt, ou des sessions de l'agent gardées en
  local, et ce que ça coûte.
- Les journaux reliés au code : retrouver la ligne qui a écrit un message de journal, et l'inverse.
- Les visites guidées de code (CodeTour, Balfroid et coll.) : ce qui rend une explication utile ou redondante.
- La vue de dessus côté humain : ce qu'ont mesuré CodeCity, les matrices de dépendances, Structure101.
- Les traces d'exécution données aux agents, au-delà du débogueur : format, taille, gain.
- Tester sur ce dépôt : quelques questions réelles posées à un agent avec et sans les commandes de codegraph.
- « Precedent or Intent? » (2026) : l'agent suit-il les habitudes du dépôt ou l'intention de la demande ? Non lu.
- Les commits de l'agent : peut-on lui faire faire un commit par intention sans le ralentir, et que gagne
  l'historique (modifications conjointes moins bruitées) ?
