# Nommer la carte avec des sous-agents (procédure pour un agent maître)

Pour un agent comme Claude Code, qui peut lancer des sous-agents bon marché (Haiku). Le framework
(`codegraph/describe.py`) garde l'ordre, le contexte, la vérification et le cache. Les sous-agents se contentent de
lire un paquet et d'écrire une réponse.

Boucle, à répéter jusqu'à « rien de prêt » :

1. `python -m codegraph.describe next [--scope <boîte>]` écrit `codegraph/out/describe/paquets/paquet_NN.md`. Les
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

`python -m codegraph.describe status` donne ce qui reste à faire. Les autres façons de répondre utilisent le même
format :

- **à la main dans un chat** : coller le paquet, puis copier la réponse dans `reponse_NN.txt` ;
- **par l'API** : `python -m codegraph.describe run --backend api --workers 4`.
