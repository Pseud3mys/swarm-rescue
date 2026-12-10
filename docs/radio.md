# La radio du simulateur : diagnostic

Pour ceux qui écrivent la communication entre drones. Ce que fait réellement le simulateur, lu dans le code et vérifié
par des essais le 2026-12-10. En cas de mise à jour du simulateur, revérifier.

## En bref

La radio n'a **aucune physique**. Un message envoyé est un objet Python remis tel quel à tous les drones à moins de
250 px, au même pas.

| Question | Réponse |
|---|---|
| Limite de débit ou de taille ? | **Aucune.** Essai : 200 Mo livrés en un pas. |
| Pertes, bruit, délai aléatoire ? | Aucun. La livraison est certaine si les conditions du § 3 sont remplies. |
| Les murs bloquent ou atténuent ? | Non. Seule la distance compte. |
| Interférences, canal partagé ? | Non. 10 drones qui émettent ensemble ne se gênent pas. |
| Portée | Tout ou rien : distance entre centres **strictement < 250 px** (249,9 passe, 250,0 non). |
| Ce qui coupe | Zone sans radio, drone détruit. |
| La vraie limite | Le temps de calcul (§ 5). |

## 1. L'interface

```python
def define_message_for_all(self):          # envoi : la valeur renvoyée est diffusée
    return (self.identifier, ...)

def control(self):
    for sender, msg in self.communicator.received_messages:   # réception
        ...
```

- **Un seul message par drone et par pas.** Pour envoyer plusieurs choses, les mettre dans le même objet.
- **Diffusion seulement.** Pas d'envoi à un drone précis : le simulateur sait le faire, mais le jeu appelle toujours
  la diffusion. Pour viser un drone, mettre son identifiant dans le message.
- Le contenu est libre (tuple, dataclass, tableau dans un tuple...). Voir les pièges au § 6.
- On ne reçoit jamais son propre message.
- `received_messages` ne contient que le dernier pas. Pas de file d'attente : ce qui n'est pas lu est perdu.

## 2. Ordre dans un pas, et délai

Ordre au pas `k` (`GuiSR.on_update`, `SimulationStepper.step`) :

1. `define_message_for_all()` de tous les drones ;
2. `control()` de tous les drones ;
3. le simulateur vide les réceptions, applique les commandes, calcule la physique et les capteurs ;
4. les messages de l'étape 1 sont livrés (portée jugée sur les positions **après** le mouvement).

Ils sont lisibles au pas `k+1`.

Le message est donc ramassé **avant** `control` : ce qui est préparé dans `control` attend le ramassage du pas suivant.
Les capteurs donnent les mêmes valeurs dans les deux fonctions, mais ce que `control` calcule (pose filtrée, carte,
route) n'est pas encore à jour au ramassage : pour gagner ce pas, il faut faire ces calculs dans
`define_message_for_all`.

| Où le contenu est fabriqué | Lu par le voisin | Âge de l'information |
|---|---|---|
| dans `define_message_for_all` au pas `k` | `control` au pas `k+1` | 1 pas |
| dans `control` au pas `k`, envoyé au pas `k+1` (agent actuel) | `control` au pas `k+2` | 2 pas |

- Relais : 1 pas par saut si le relais est fait dans `define_message_for_all`, 2 s'il passe par `control`.
- Un aller-retour (message, puis accusé de réception) prend 4 pas avec la méthode de l'agent actuel.
- Au tout premier pas de la partie, ni `define_message_for_all` ni `control` ne sont appelés.
- **Piège d'horloge** : dans `define_message_for_all`, `elapsed_timestep` vaut encore le numéro du pas précédent
  (il est mis à jour juste après). Tenir son propre compteur, ou ajouter 1.

## 3. Quand un message passe

Il faut les quatre :

1. distance entre centres < 250 px (`RANGE_COMMUNICATION`) ;
2. l'émetteur n'est pas dans une zone sans radio ;
3. le receveur non plus ;
4. aucun des deux n'est détruit.

Zones sans radio (`NoComZone`) :

- La coupure est totale, dans les deux sens, même entre deux drones à l'intérieur de la zone.
- Elle commence **5 px avant le bord** (rayon de l'antenne simulée) : coupé à 5 px dehors, radio à 6 px.
- `communicator_is_disabled()` dit si **je** suis coupé. Rien ne dit si un voisin silencieux est dans une zone, hors de
  portée ou détruit.
- Ce qui est émis pendant la coupure est perdu, pas mis en attente.

## 4. Ce qui n'existe pas

Débit, taille maximale, perte de paquets, latence variable, bruit, atténuation par la distance ou les murs, collision
de paquets, canal partagé, direction d'antenne, consommation d'énergie.

Le message n'est **ni sérialisé ni copié** : le receveur obtient le même objet Python que l'émetteur.

Le règlement présent dans le dépôt (`README.md`, `API.md`, `submission_guidelines.md`) ne fixe pas de limite non
plus. Le site de la compétition n'a pas été relu pour ce diagnostic.

## 5. La vraie limite : le temps de calcul

- Les parties ont une limite en temps réel. Avec les limites 2025-26 (`perf/COMPETITION.md`) : **0,1 à 0,2 s par pas**
  pour le simulateur et les 10 drones réunis.
- Le transport ne coûte presque rien et ne dépend pas de la taille (environ 8 ms par pas pour 10 drones tous à
  portée).
- Ce qui coûte, c'est notre code : fabriquer, lire, fusionner. Avec 10 drones groupés, il y a **90 lectures de
  message par pas**. À 1 ms de traitement par message, cela fait 90 ms, soit l'essentiel du budget.
- Donc : trier vite (versions, identifiants) et ne traiter que ce qui est nouveau.

## 6. Pièges (tous essayés)

**Un message « faux » en Python n'est pas envoyé.** Le simulateur teste `if not msg`.

| Valeur renvoyée | Effet |
|---|---|
| `None`, `0`, `0.0`, `""`, `[]`, `{}`, `False`, `b""` | jeté sans erreur |
| `np.zeros(1)` | jeté |
| tableau numpy de plusieurs valeurs | **`ValueError`, la partie plante** |
| `(0,)`, `[0]` | livré |

Règle : toujours envoyer un tuple ou un objet à nous, avec les tableaux dedans.

**Le message est partagé, pas copié.** Si l'émetteur le modifie après l'envoi, le receveur voit la modification. Si un
receveur le modifie, tous les autres la voient.

```python
return (self.identifier, tuple(self.route), self.grid_tile.copy())   # figé ou copié
```

Un objet qui marche ici grâce au partage de mémoire ne marcherait pas sur une vraie radio : le traiter comme une
valeur en lecture seule.

**Les épaves sont encore appelées.** `define_message_for_all()` est exécuté pour les drones détruits (le message est
ignoré), pas `control()`. Il ne doit pas planter sur un état figé : toute exception arrête la partie.

**Vérité terrain interdite.** `define_message_for_all` est sous la même protection que `control` : lire
`true_position()` lève une erreur.

## 7. Accessible, mais à ne pas utiliser

- `sender.position` renvoie la **vraie position** de l'émetteur, sans bruit et sans erreur. La protection ne le bloque
  pas. C'est de la triche : envoyer sa position estimée dans le message.
- `sender.agent` donne accès à tout l'objet drone de l'autre. S'en tenir à `sender.agent.identifier`.
- `communicator.comms_in_range` (cité par `API.md`) liste les voisins à portée d'après les positions réelles, calculé
  au début du pas. **Il les liste même quand la radio est coupée** par une zone, d'un côté ou de l'autre. S'appuyer
  là-dessus pour « voir » à travers une zone serait exploiter un défaut du simulateur.

## 8. Conseils de conception

Ce sont des recommandations, pas des contraintes du simulateur.

- Se fixer soi-même une taille par paquet, pour le calcul et pour rester crédible (`agent_slam/README.md`, § 10,
  vise 4 ko).
- Envoyer son état à chaque pas, le reste seulement quand il change (numéro de version par donnée).
- Chaque donnée a un seul propriétaire ; la version la plus haute gagne. Les réceptions en double sont alors sans
  effet.
- Faire relayer : à 250 px, l'essaim est souvent coupé en plusieurs groupes.
- Prévoir le silence : une information a un âge, et un drone muet n'est pas forcément mort.
- Tester avec zones sans radio, pas seulement radio normale.

## 9. L'agent actuel, pour comparer

Protocole : `swarm/comms.py` (résumé de versions, état, tuiles de carte, objets, relais), décrit dans
`swarm/README.md`, section « Radio ». Le paquet est construit dans `control` et envoyé au pas suivant
(`SwarmDrone.define_message_for_all`).

Mesure sur une partie (MapIntermediate02, graine 7, 400 pas, sans zones ; taille = `pickle.dumps` du paquet, à titre
indicatif puisque le simulateur ne sérialise rien) :

| | moyenne | médiane | 99 % | max |
|---|---|---|---|---|
| Taille | 9,9 ko | 9,1 ko | 26 ko | 27 ko |
| Tuiles de carte (plafond 40) | 17 | 13 | 40 | 40 |
| Objets | 5 | 3 | 21 | 26 |

Chaque drone recevait en moyenne 6,6 messages par pas.

## 10. Écarts dans la documentation officielle

- `API.md`, § 9, dit « unicast-per-pair » : c'est une diffusion, le même objet pour tous.
- `API.md` ne dit rien du délai d'un pas, des valeurs « fausses » jetées, ni du partage de l'objet.

## Où c'est dans le code

| Sujet | Fichier |
|---|---|
| Portée, coupure, réception | `simulation/drone/communicator.py` (`in_transmission_range`, `send`, `receive`) |
| Livraison dans le pas | `simulation/simulation_stepper.py` (`step`, `_transmit_messages`) |
| Collecte des messages, ordre | `simulation/gui_map/gui_sr.py` (`on_update`, `collect_all_messages`) |
| Zones sans radio | `simulation/elements/sensor_disablers.py` (`NoComZone`) |
| Portée (250) | `simulation/utils/constants.py` |
| Exemple officiel | `solutions/my_drone_lidar_communication.py` |

Chemins relatifs à `src/swarm_rescue/`.
