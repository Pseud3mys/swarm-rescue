# Nommer la carte avec des sous-agents (procédure pour un agent maître)

Pour un agent comme Claude Code, qui peut lancer des sous-agents bon marché (Haiku). Le framework
(`codegraph/describe.py`) garde l'ordre, le contexte, la vérification et le cache. Les sous-agents se contentent de
lire un paquet et d'écrire une réponse.

Boucle, à répéter jusqu'à « rien de prêt » :

1. `python -m codegraph.describe next --tokens 15000 [--scope <boîte>]` écrit `codegraph/out/describe/paquets/paquet_NN.md`. Les
   paquets d'un même tour sont indépendants : lancer **un sous-agent par paquet, en parallèle**.
2. Consigne à donner à chaque sous-agent (modèle Haiku), telle quelle :

   > Lis le fichier "<chemin absolu>/paquet_NN.md". Il contient des consignes puis des tâches. Fais exactement ce
   > que disent les consignes, puis écris ta réponse (uniquement les lignes JSON demandées, rien d'autre) dans le
   > fichier "<chemin absolu>/reponse_NN.txt" avec l'outil Write. Ne lis aucun autre fichier. Termine en disant
   > seulement « fait ».

3. Quand tous sont revenus : `python -m codegraph.describe import`. Les réponses refusées (nom en double, mot vide,
   champ manquant) reviennent au tour suivant avec la raison du refus ; au bout de 3 refus, on garde le nom
   automatique.
4. À la fin : `python -m codegraph.build` reprend les noms et les résumés dans la page et le modèle.

`python -m codegraph.describe status` donne ce qui reste à faire, et le journal (`out/describe/journal.jsonl`) :
jetons réellement envoyés et reçus, prix équivalent par l'API, commit du dépôt au moment du nommage.

**Paquets de 15 000 jetons** : un sous-agent Haiku lit sans peine ~55 Ko ; au-delà l'outil de lecture risque de
couper le fichier. Mesuré sur le dépôt entier (2 381 tâches) : 1er tour 38 paquets, puis quelques paquets par tour.

**Mises à jour partielles.** Chaque réponse garde deux empreintes : celle du contexte envoyé et celle du contenu
propre de la tâche (code de la fonction ou de la classe sans lignes vides ni décalage, texte du fichier, composition
de la boîte). Après une modification du code, seule une tâche dont le contenu propre a changé est redemandée : un
appelant de plus, un résumé voisin reformulé ou des lignes décalées ne suffisent pas. Une fonction modifiée fait donc
redemander la fonction, sa classe et son fichier, pas les boîtes (sauf si des fichiers y entrent ou en sortent).
`--strict` redemande dès que le contexte change. Les autres façons de répondre utilisent le même
format :

- **à la main dans un chat** : coller le paquet, puis copier la réponse dans `reponse_NN.txt` ;
- **par l'API** : `python -m codegraph.describe run --backend api --workers 4`.
