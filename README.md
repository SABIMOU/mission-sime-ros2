# Mission SIME : système multi-robots ROS 2

Projet de Master SIME (Université de Rouen Normandie). Quatre nœuds ROS 2 en Python coopèrent dans turtlesim :

- **R2-D2** écrit « MASTER SIME » et publie sa position ;
- **C-3PO** le suit à distance et élimine les ennemis à sa portée ;
- un **générateur** fait apparaître des ennemis au hasard ;
- un **superviseur** surveille les nœuds et publie un rapport de mission.

![La simulation en fin de mission](docs/simulation.png)

## Architecture

| Nœud | Rôle | Publie | Services |
|------|------|--------|----------|
| `r2d2_master` | Trace le texte trait par trait | `/r2d2_pose` | |
| `c3po_follower` | Suit R2-D2, combat | `/c3po_pose` | appelle `/remove_robot` |
| `enemy_spawner` | Crée et supprime les ennemis | `/enemy_status` | offre `/spawn_robot`, `/remove_robot` |
| `mission_supervisor` | Détecte les nœuds muets, compte les résultats | `/mission_status` | |

```
src/
├── mission_sime_interfaces/   # messages et services (ament_cmake)
└── mission_sime/              # nœuds Python (ament_python)
    ├── config/params.yaml     # tous les réglages
    ├── launch/mission.launch.py
    ├── mission_sime/
    │   ├── geometrie.py       # calculs sans ROS : lettres, suivi, cible la plus proche
    │   └── *.py               # un fichier par nœud
    └── test/
```

Deux choix à connaître :

- **Deux paquets.** ROS 2 ne génère pas de messages depuis un paquet `ament_python`. Les interfaces ont donc leur propre paquet `ament_cmake`.
- **Appels de service avec `await`.** Un callback qui appelle `spin_until_future_complete` bloque son propre nœud. Ici les callbacks sont asynchrones et les clients sont dans un groupe réentrant.

## Lancer

Avec ROS 2 Jazzy et turtlesim installés :

```bash
git clone https://github.com/SABIMOU/mission-sime-ros2.git
cd mission-sime-ros2
colcon build
source install/setup.bash
ros2 launch mission_sime mission.launch.py
```

Suivre la mission ou ajouter un ennemi depuis un autre terminal :

```bash
ros2 topic echo /mission_status
ros2 service call /spawn_robot mission_sime_interfaces/srv/SpawnRobot "{name: vador, x: 3.0, y: 8.0}"
```

## Tests

```bash
colcon test --packages-select mission_sime && colcon test-result --verbose
```

Les tests couvrent les calculs de `geometrie.py`. L'enchaînement complet se vérifie en lançant la simulation : le rapport doit finir par `Statut : COMPLETED` et `Lettres écrites : 10`.

## Licence

MIT.
