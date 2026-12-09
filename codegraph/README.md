# codegraph : cartes du code, pour l'humain et pour les agents

**But** : voir un dépôt d'en haut, puis descendre (architecture → sous-systèmes → fichiers → fonctions) et marcher de
côté (qui appelle ceci, qu'est-ce que ça appelle, qu'est-ce qui en parle), avec des groupes **trouvés automatiquement**
qui ressemblent à ce qu'un humain voit (« l'agent », « l'agent et ses outils de debug », « le simulateur »), et qui
**ne bougent pas** d'un commit à l'autre. Le dossier est la base d'un projet plus large : rien n'y dépend du drone,
sauf la v1.

**Recherche** (ce qui aide l'humain et l'agent, ce qui manque à VS Code, l'ordre des chantiers) :
[le résumé](RECHERCHE_RESUME.md), qui pointe vers le détail dans [RECHERCHE.md](RECHERCHE.md).

| Dossier / fichier | Rôle |
|---|---|
| `extract.py` | graphe du dépôt entier par l'AST (stdlib) : fichiers, symboles ; imports, usages, héritages, lancements, mentions, artefacts de données |
| `cluster.py` | hiérarchie stable (Leiden + ancre douce sur les dossiers), importance (PageRank), noms automatiques, voisins par le texte |
| `exploration/compare_clustering.py` | banc d'essai des méthodes de regroupement (résultats ci-dessous) |
| `exploration/refile.py` | test en aveugle : un regroupement automatique retrouve-t-il les fichiers ? (résultats ci-dessous) |
| `v1/` | l'ancien graphe de l'agent (déplacé de `perf/` et `docs/`) : AST de l'agent + spec écrite à la main ; `python codegraph/v1/agent_graph.py` → `v1/agent_graph.html` |
| `out/` | sorties générées (`graph.json` ; état de stabilité `state.json`) |

Dépendances : `networkx`, `numpy` (déjà là). Recommandé : `pip install igraph leidenalg` (Leiden ; sans eux, repli sur
Louvain, moins bon, voir plus bas). `infomap` seulement pour refaire le banc.

---

## 1. Ce que faisait l'existant (v1)

`v1/agent_graph.py` lit par l'AST **drone.py et swarm/*.py seulement** (303 fonctions, 695 appels résolus, avec les
conditions if/else de chaque appel, les paramètres de `config.py` lus, les missions créées). La structure visible, en
revanche, est **écrite à la main** (`agent_graph_spec.py`, 102 nœuds en 3 vues : flux, décision, pilotage), et l'AST
sert à la vérifier (références mortes, fonctions non couvertes). Vérifié après le déplacement : la page se régénère,
0 écart, le JavaScript est valide.

Forces : la vue « capteurs → commande » a du sens pour un humain, et les conditions exactes viennent du code. Limites :
ne voit pas le reste du dépôt (simulateur, perf, modèle, tests) ; tout ce qui est vue d'ensemble est à maintenir à la
main ; aucun regroupement automatique ; aucune navigation latérale hors de l'agent. → v2 (section 5) ; la v1 reste la
vue fonctionnelle détaillée de l'agent.

## 2. Le texte de référence (RepoGraph, CodexGraph, GraphRAG ...) : à jour ou pas

Le fond est juste et reste l'état de l'art fin 2026 : AST = squelette, graphe d'appels / dépendances = colonne
vertébrale, flux de données = calque à la demande ; zoom hiérarchique + vue locale à k sauts ; stabilité par départ de
la partition précédente. Les références existent ([RepoGraph](https://arxiv.org/abs/2410.14684), ICLR 2025 ;
CodexGraph, NAACL 2025 ; le résumé hiérarchique de bas en haut est
[Code-Craft / HCGS, 2025](https://arxiv.org/abs/2504.08975)). Ce qui est faux, daté ou manquant :

| Point du texte | Statut | Détail |
|---|---|---|
| **KuzuDB** comme base embarquée | **périmé** | projet [abandonné et archivé en octobre 2025](https://www.theregister.com/2025/10/14/kuzudb_abandoned/) ; forks [RyuGraph](https://github.com/predictable-labs/ryugraph) et [Bighorn](https://raw.githubusercontent.com/Kineviz/bighorn/master/README.md), jeunes. À cette taille (300 fichiers, 2 500 symboles), un JSON ou SQLite suffit : pas de base de graphe. |
| leidenalg « gère nativement les partitions initiales » | juste | `initial_membership`, et `is_membership_fixed` pour geler des nœuds ([doc](https://leidenalg.readthedocs.io/en/stable/reference.html)). |
| « clustering hiérarchique (comme Leiden) » | **imprécis** | leidenalg ne rend qu'un niveau. La hiérarchie vient soit de l'agrégation (niveaux de Louvain, ou Leiden relancé sur le graphe des groupes, ce que fait `cluster.py`), soit de la découpe récursive des gros groupes (`hierarchical_leiden` de [graspologic](https://graspologic-org.github.io/graspologic/reference/reference/partition.html), celui de GraphRAG). Infomap, lui, est hiérarchique d'emblée. |
| « pénalité de migration » | **pas dans les bibliothèques** | à construire : départ de l'ancienne partition + gel des nœuds non touchés (c'est ce que fait `cluster.py`). Recherche récente sur ce problème : [maintien de Leiden sur graphes dynamiques, 2026](https://arxiv.org/abs/2601.08554). |
| networkx « très bien pour prototyper » | à nuancer | networkx n'a que **Louvain** ; son `leiden_communities` (3.5+) [n'existe que via un backend](https://networkx.org/documentation/latest/release/release_3.5.html) (cugraph). Mesuré ici : Louvain fusionne trop (section 3). |
| stabilité du rendu, « travaux d'Oracle/KTH » | **source non retrouvée** | la base réelle : le « mental map » (Misue et al., 1995) et les études d'Archambault et Purchase, qui en relativisent l'effet. Côté outil, ELK a bien des modes interactifs qui gardent l'ordre et les positions ([semiInteractive, INTERACTIVE, model order](https://eclipse.dev/elk/blog/posts/2023/23-01-09-constraining-the-model.html)). Le plus simple, fait en v2 : identifiants de groupes stables et ordre d'entrée fixe, donc un ELK déterministe redonne la même image. |
| **FastMCP** = « SDK officiel MCP » | **inexact** | FastMCP 1.0 a été intégré au SDK officiel (`mcp.server.fastmcp`) ; FastMCP 2+ est un projet séparé qui évolue à part, et le SDK v2 a renommé son serveur ([guide de migration](https://gofastmcp.com/docs/getting-started/upgrading/from-mcp-sdk-v2)). Pour un agent comme Claude Code, une **CLI** suffit pour commencer ; MCP ensuite. |
| Tree-sitter + Jedi | juste, mais | pour du Python seul, `ast` (stdlib) est exact et sans dépendance (choix de `extract.py`) ; tree-sitter quand d'autres langages arrivent. Pour résoudre les types : pyright/basedpyright, ou des index SCIP (scip-python). |
| sqlite-vec / HNSW / LlamaIndex | **inutile ici** | HNSW est un index approché pour des centaines de milliers de vecteurs ; 2 500 symboles × 384 dims = 4 Mo, cosinus exact en millisecondes avec numpy. LlamaIndex est un cadre RAG lourd, à l'API mouvante, qui n'apporte ni hiérarchie ni stabilité. Mesuré : même la similarité de texte simple (TF-IDF) **dégrade** le regroupement (sections 3 et 4) ; elle est utile seulement comme « voisins par le texte » dans la vue latérale. |
| Cytoscape.js + ELK | juste | v2 : cytoscape 3.35 + elkjs 0.12 appelé directement (l'adaptateur cytoscape-elk embarque un elkjs plus ancien). |

**Ce qui manque au texte**, et qui compte le plus d'après les mesures :
1. **Les dossiers comme ancre.** La littérature sur la reconstruction d'architecture considère l'arborescence des
   paquets comme une vue fiable de l'architecture d'implémentation, et les techniques automatiques y battent rarement
   des bases simples ([comparaison TSE 2017](https://www.cs.purdue.edu/homes/lintan/publications/archrec-tse17.pdf)).
   Une ancre douce sur les dossiers fait passer les groupes de « bizarres » à « humains » (section 3).
2. **Amortir les moyeux** (un fichier importé par tout le monde ne dit pas que ses importeurs vont ensemble ; pratique
   classique de Bunch / ACDC).
3. **Les liens hors du code** : un script qui lit les journaux d'un autre n'importe rien. Les lier par les **mentions**
   (« journal de perf/record_debug.py » dans la docstring) et les **artefacts** partagés (`log_*.json`) a rattaché
   11 des 16 scripts isolés (hors `__init__.py` vides).
4. **Nommer les groupes** automatiquement (dossiers dominants + fichiers centraux).
5. **Prior art direct** : la [carte du dépôt d'aider](https://deepwiki.com/Aider-AI/aider/4.1-repository-mapping)
   (PageRank personnalisé sur les références tree-sitter) ;
   [Repository Intelligence Graph](https://arxiv.org/abs/2601.10112) (janvier 2026 : une carte d'architecture
   déterministe améliore la justesse des agents de 12 % et réduit leur temps de 54 %) ; des serveurs MCP de graphe de
   code avec Leiden / Louvain sont apparus en 2025-2026 (ex. orgraph-mcp, codebase-memory-mcp), tous en 0.x.

## 3. Regroupement des fichiers : mesures sur ce dépôt

`python -m codegraph.exploration.compare_clustering --libs <dossier igraph/leidenalg/infomap> --detail "<méthode>"`

Graphe : 299 fichiers, 1 216 arêtes (imports, usages remontés au fichier, lancements, mentions, artefacts). « NMI
dir » = accord avec les dossiers ; « graine » = accord entre 5 graines ; « pert. » = accord après retrait de 3 % des
arêtes (comme un commit), recalcul à zéro / en partant de l'ancienne partition.

| méthode | groupes | NMI dir | graine | pert. sans | pert. avec |
|---|---|---|---|---|---|
| Louvain (networkx) | 10 | 0,53 | 0,89 | 0,81 | — |
| Louvain, moyeux amortis | 13 | 0,55 | 0,87 | 0,94 | — |
| Leiden modularité | 12 | 0,55 | 0,90 | 0,86 | 0,88 |
| Leiden, moyeux amortis | 12 | 0,53 | 0,88 | 0,92 | 0,88 |
| Leiden RB γ=0,5, amortis | 10 | 0,53 | 0,93 | 0,89 | **1,00** |
| **Leiden + ancre dossiers α=1** | 9 | 0,66 | 0,83 | 0,76 | **0,95** |
| Leiden + ancre dossiers α=3 | 10 | 0,81 | 0,91 | 0,97 | 1,00 |
| Infomap orienté, amortis (haut) | 13 | 0,49 | 0,98 | 0,94 | — |
| Infomap non orienté (feuilles) | 32 | 0,57 | 0,98 | 0,93 | — |

Lecture :
- **Sur la structure seule, toutes les méthodes se valent** (≈ 0,53 avec les dossiers) : le choix
  Louvain / Leiden / Infomap compte moins que **ce qu'on met dans le graphe** (moyeux, ancre, liens hors code).
- **Ce qu'elles trouvent seules a du sens.** Leiden sans ancre sort par exemple « l'agent + 13 scripts de perf +
  le graphe v1 » (l'agent et son outillage), « perf/modele + 12 scripts d'analyse de journaux », « la chaîne
  d'enregistrement : record_debug, batch, video, report_run ... ». Mais les tests partent avec ce qu'ils testent, et
  les cartes avec les exemples.
- **α=1 donne les groupes les plus humains** : cœur de simulation ; drone et capteurs ; cartes ; **agent** (swarm +
  8 scripts hors ligne qui rejouent ses morceaux) ; **outils de debug de l'agent** (33 scripts de perf + points
  d'entrée) ; rapports ; **modèle** ; TD SLAM ; codegraph. α=3 recopie les dossiers (NMI 0,81) et perd les
  regroupements transverses.
- **Niveau du dessus** (Leiden relancé sur le graphe des groupes) : **agent + outillage** (98 fichiers),
  **simulateur** (193), TD SLAM. C'est la même coupe que le niveau haut d'Infomap : deux méthodes différentes
  s'accordent, bon signe.
- **Stabilité** : à graine fixe c'est déterministe ; d'une graine à l'autre, 10 à 17 % des affectations changent.
  Repartir de l'ancienne partition remonte l'accord après une modification de 0,76 à 0,95 (α=1). Dans `cluster.py`, on
  gèle en plus les fichiers non touchés ; résultat : relance sans changement = 0 déplacement, mêmes identifiants.
- Louvain avec ancre fusionne trop (8 groupes, accord 0,70 avec Leiden) : leidenalg vaut sa dépendance.

## 4. Réorganiser les fichiers automatiquement ? Test en aveugle

`python -m codegraph.exploration.refile --libs <dossier> [--scope src/swarm_rescue/solutions/swarm] [--detail]`

On oublie les fichiers : unités = classes (entières), fonctions, code de script ; liens = usages et héritages ;
on regroupe, puis on compare aux vrais fichiers. Les NMI sont trompeurs ici (le hasard obtient 0,69) : on regarde
l'ARI et la part des fichiers retrouvés (meilleur groupe en Jaccard ≥ 0,5 / ≥ 0,8).

| périmètre | méthode | groupes (vrais : fichiers) | ARI | retrouvés J≥0,5 | J≥0,8 |
|---|---|---|---|---|---|
| dépôt (1 082 unités, 282 fichiers) | hasard, mêmes tailles | 282 | 0,00 | 4 % | 0 % |
| | Leiden modularité | 95 | 0,14 | 25 % | 17 % |
| | Leiden γ=8 (meilleur) | 149 | 0,49 | 39 % | 25 % |
| | Leiden γ=8 + texte | 88 | 0,34 | 15 % | 4 % |
| agent (119 unités, 33 fichiers) | hasard | 33 | 0,01 | 10 % | 0 % |
| | Leiden γ=3 | 25 | 0,41 | 52 % | 14 % |
| | Leiden γ=8 (meilleur) | 41 | 0,44 | 76 % | 33 % |

Verdict :
- **Une redistribution automatique ne retrouverait pas les fichiers** : au mieux un quart des fichiers du dépôt
  (un tiers pour l'agent) reviennent presque tels quels. La raison est structurelle. Les humains rangent **par
  concept** (un fichier de types partagés `schema.py`, un mixin par comportement `brain_*.py`, des fonctions
  utilitaires dans `geom.py`, une carte par fichier), et non par densité d'appels. Les types et utilitaires sont des
  moyeux appelés de partout ; un regroupement par appels les disperse ou les colle à leur premier client. Le résultat
  serait un autre rangement, pas un meilleur.
- **Le texte (noms, docstrings) dégrade** à ce niveau : les mots communs font des ponts.
- **Ce qui est utilisable** : des **propositions** à relire, pas un rangement automatique. Après correction des
  biais (fichiers à une seule classe, moyeux, tests), il reste 30 propositions sur le dépôt. Environ 1 sur 5 se
  défend : `schema.py` à scinder en types du monde (`ObjKind`, `ObjState` → plutôt avec `world.py`) et types de
  missions (`MissionKind`), seul fichier que le test propose de couper en deux blocs ; `LandmarkTracker` près de
  `fusion.py` ; `main` de `night_apres_collision.py` très lié à `night_plan.py` (code dupliqué ?). Le reste est du
  bruit : instancier une classe n'est pas lui appartenir (`add_walls` des cartes → `normal_wall.py`), et une classe de
  base n'appartient pas à son héritier principal.
- Usage réaliste dans l'outil : une liste « peut-être mal rangé / à scinder » dans le panneau d'un fichier, jamais
  une réorganisation appliquée.

## 5. v2 : utilisation

    python -m codegraph.build [--fresh] [--no-git]     # modèle (out/model.json) et page codegraph/carte.html
    python -m codegraph.query overview | box | context | impact | changes ...   # la carte en ligne de commande (liste : section agent)
    python -m codegraph.describe status | next | import | run | show       # noms et résumés par un petit modèle

Leiden demande `igraph` et `leidenalg`. Sans eux, la construction retombe sur Louvain, qui donne une autre partition.
La page charge cytoscape et ELK depuis un CDN, il faut donc internet.

- **Les docs sont sur la carte** ([docmap.py](docmap.py)) : chaque doc est une case grise (jamais la couleur d'une
  boîte de code), dans la boîte où `docs.py` la range. Ses grandes sections (##) sont ses « fonctions » ; une section
  de plus de 60 lignes avec des sous-sections s'ouvre comme une classe. Les liens vont de chaque section au code
  qu'elle cite, donc le voisinage d'une fonction montre les sections qui en parlent. Le bouton « docs » les ôte.
- **L'onglet « Changements »** lit `out/changes.js`, refait à chaque construction (ou par
  `python -m codegraph.changes`, puis « relire »). À gauche, on choisit : préréglages, frise des lignes changées
  (par jour ou par heure ; clic sur un jour, Maj+clic jusqu'à un autre), liste des commits. ← → passent d'un commit
  à l'autre, Maj étend. À droite, le commit en entier (titre court, message), ses fichiers par boîte avec les
  fonctions et sections touchées, et ce qui est à vérifier. Sur la carte, ce qui a changé est cerné de violet, et
  ce qui l'utilise est en pointillé. Noms et résumés : voir `describe_agent.md`.

**Pour l'agent** (skill [.claude/skills/codegraph/SKILL.md](../.claude/skills/codegraph/SKILL.md)), par niveaux de
lecture ; chaque sortie finit par les commandes pour zoomer (`python -m codegraph.query -h` pour tout) :

| Quand | Commande | Ce qu'elle donne |
|---|---|---|
| début de tâche | `overview -l 1` / `-l 2` | parties, docs d'entrée, travail récent (git) ; `-l 2` déplie les parties actives |
| une partie | `box <id>` | contenu, points d'entrée, voisines, docs |
| un élément | `context <fichier \| Classe.méthode \| module.nom \| doc.md \| doc.md::Section>` | où, utilise / utilisé par par boîte, appels par nom non résolus, docs (les mêmes liens que la carte), commits |
| avant de changer | `impact`, `path`, `writes`, `history`, `cochange` | ce qui dépend de x, chemins d'appel, état partagé, le pourquoi |
| à la manière de grep | `refs`, `state`, `impact` (1er saut) | lignes `chemin:ligne: code  [bloc a-b]` : vraies références ; un état écrit / remis à zéro / modifié / lu dans tout le dépôt |
| la doc | `docs`, `docs-for <x>`, `search <mots>`, `check` | docs rangées par boîte, sections qui citent x, vérifications |
| ce qui a changé | `changes [commit \| a..b] [-n N] [--since DATE] [chemin \| boîte]` | par défaut le travail non commité ; par boîte, fonctions + ~ -, et ce qui est à vérifier |

Code : [query.py](query.py) (commandes, lecture locale), [around.py](around.py) (niveaux, contexte, impact),
[timeline.py](timeline.py) (git : fraîcheur, travail récent, historique), [calls.py](calls.py) (appels par nom non
résolus), [docs.py](docs.py) (la doc dans le graphe) et [doccmds.py](doccmds.py) (ses commandes, `search`),
[doclayer.py](doclayer.py) (les docs comme nœuds, même modèle que la page), [localtypes.py](localtypes.py) (appels sur un objet local typé ou à nom unique), [grepview.py](grepview.py) (`refs`, `state` au format de grep),
[changes.py](changes.py) (ce qui a changé ; `python -m codegraph.changes` refait `out/changes.js` pour la page). Caches dans `out/` (docs, renvois, appels par nom, activité), refaits quand un fichier change.

## 6. Deux vues : la carte (vue de haut) et la lecture (vue locale)

**Ce que dit la recherche sur la compréhension du code.**
- On alterne deux façons de lire. Du haut vers le bas, on part d'une hypothèse sur ce que fait le code et on la
  vérifie grâce à des repères (Brooks). Du bas vers le haut, on lit le code pour en construire le sens (Shneiderman,
  Pennington). Les experts mêlent les deux (von Mayrhauser et Vans). La connaissance du domaine pousse vers le haut ;
  un code ou un langage peu connu pousse vers le bas.
- La plupart des développeurs lisent « au besoin » : ils ne suivent que ce qui touche leur tâche, plutôt que tout le
  code de façon systématique (Littman ; Koenemann et Robertson, 1991). Lire au besoin va vite, mais expose à des
  contresens.
- Leurs questions portent sur la structure : qui appelle ceci, d'où vient cette valeur, que se passe-t-il ensuite
  (Sillito, Murphy et De Volder, 44 types de questions, 2006 et 2008).
- Les outils qui aident partagent une idée : montrer des morceaux de code reliés par des chemins d'appel, plutôt que
  des fichiers entiers. C'est le cas de Code Bubbles, Code Canvas et Debugger Canvas (60 à 90 % du temps passé à lire
  et à naviguer). D'autres déroulent des traces d'exécution en diagramme de séquence (EXTRAVIS).
- Les visites guidées générées partent des points d'entrée et suivent les appels en largeur. Rédigées par un modèle,
  leurs explications sont souvent redondantes ou trop terre à terre (Balfroid et coll., 2024-2025).
- Côté agents : des requêtes structurelles exposées en MCP (chemin d'appels, impact, moyeux) coûtent environ dix fois
  moins de jetons que la lecture de fichiers, pour une qualité un peu inférieure (Codebase-Memory, arXiv 2603.27277).

**Ce qu'on en tire : deux vues seulement.**
- **La carte**, vue de haut, comme une image. Elle répond à « où sont les choses, qu'est-ce qui va ensemble » et sert
  à la lecture du haut vers le bas : boîtes, noms, liens.
- **La lecture**, vue de côté, linéaire. Elle répond à « comment ça marche ». C'est le **déroulé** d'une fonction : ses
  appels vers le dépôt, dans l'ordre du code, avec les conditions et boucles qui les entourent ; le reste est omis.
  Chaque appel porte son résumé et se **déplie sur place** (lecture au besoin), aussi profond qu'on veut, sans perdre
  le fil. Une **classe** montre son état : quel attribut est écrit où et lu où, en comptant sa famille, c'est-à-dire
  les mixins assemblés avec elle. Elle montre aussi ses méthodes dans l'**ordre de lecture** : points d'entrée d'abord,
  puis ce qu'ils appellent. Un **fichier** montre ce que lance son module, puis ses définitions dans l'ordre de
  lecture. Une **boîte** montre ses points d'entrée, ce que le reste du dépôt appelle chez elle.
- On passe de l'une à l'autre par le bouton « lire » ou « carte », par un double-clic sur un symbole, et par le fil
  d'Ariane, qui garde la place dans la carte pendant la lecture.
- **Deux arborescences** dans le panneau de gauche : « Boîtes », le sens trouvé d'après le code, et « Dossiers », le
  rangement tel qu'il est.
- Pour les agents : `python -m codegraph.query flow <symbole | fichier | boîte> [-d 2]` donne la même lecture en
  texte.

**Comment c'est extrait.** Le squelette est tiré de l'AST, sans exécuter le code. Les appels `self.x.m()` sont
résolus grâce au type de `self.x`, tiré de `self.x = Classe(...)` ou d'une annotation, dans la classe, ses bases ou
les classes qui l'assemblent. Un appel sur une variable locale dont le type est inconnu n'est pas suivi. C'est la
limite principale.

**Pistes.**
- Une trace réelle d'un pas de l'agent (`sys.setprofile`), pour ne garder que ce qui s'exécute vraiment et compter
  les passages.
- Le suivi d'une valeur : où elle est écrite, où elle est lue, au-delà de `self`.
- Une visite guidée écrite par le petit modèle à partir du déroulé, plutôt que du code brut.

Sources : [Koenemann et Robertson 1991](https://www.cs.kent.edu/~jmaletic/cs69995-PC/papers/koenemann-1991.pdf),
[von Mayrhauser et Vans](https://www.cs.kent.edu/~jmaletic/cs69995-PC/papers/von_mayrhauser97.pdf),
[Storey (éléments cognitifs)](https://dblp.uni-trier.de/rec/journals/jss/StoreyFM99.html),
[Sillito et coll.](https://bibtex.github.io/FSE-2006-SillitoMV.html),
[Code Bubbles](https://www.eecs.ucf.edu/~jjl/pubs/ICSE0289.pdf),
[Debugger Canvas](https://microsoft.com/en-us/research/wp-content/uploads/2016/02/p1064-213-deline.pdf),
[EXTRAVIS](https://repository.tudelft.nl/file/File_ea876e14-005c-4e9b-be0c-eeb32160f3e2?preview=1),
[visites guidées générées](https://researchportal.unamur.be/en/publications/towards-llm-generated-code-tours-for-onboarding),
[Codebase-Memory](https://arxiv.org/abs/2603.27277).
