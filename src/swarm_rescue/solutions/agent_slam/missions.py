"""Vocabulaire des missions de l'agent (`Body.kind`) : deux missions hors tâches, une couleur chacune sur la vidéo.

  - tâches des enchères : "explore", "wounded", puis (portage, géré par la main) "rescue", "pose" ; plus les cas à part
    "depart" (attendre son tour au départ) et "temoin" (sécurité de bas niveau, zones.py) ;
  - IDLE   : rien à faire pour l'instant. Le drone reste où il est, sauf hors radio : il revient alors au dernier
             point avec radio (Body._leave_nocom). Il ne rentre pas.
  - RETURN : rentrer en zone de retour et s'y garer (Body.go_home). Décidé par le cerveau seul (haut niveau) : budget
             de fin de partie, ou « essaim fini » (plus aucune offre). Seule sortie : une nouvelle tâche.

Seul le cerveau choisit entre tâche / IDLE / RETURN ; l'agent exécute (Body.go_idle, Body.go_home). Les valeurs sont
les chaînes déjà échangées sur la radio (World.comm_out) : ne pas les renommer sans toucher world.py.
"""
IDLE = "idle"
RETURN = "home"
