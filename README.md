<div align="center">

[![Made with Python][python-shield]][python-url]
[![Built with Poetry][poetry-shield]][poetry-url]
[![Made for Raspberry Pi][rpi-shield]][rpi-url]


</div>

<div align="center" style="margin: 3rem 0 1rem 0">
  <a href="./">
    <img src="assets/img/landing.png" alt="Project logo" width="140" height="140">
  </a>

  <h1 align="center">
    AvionCargo $\color{#4db7ff}{\text{AUTOLANDER}}$
  </h1>
</div>


**AUTOLANDER** est un projet de vision numérique embarquée visant à faciliter l’atterrissage de précision pour drones
à l’aide de tags ArUco et d’une caméra sur **Raspberry Pi**.  

Le logiciel détecte la cible, estime sa position et son orientation et les transmet au contrôleur de vol via MAVLink.
Il diffuse également la vidéo et la télémétrie dans un navigateur.

Le [contrôleur Lua d’alignement QuadPlane](https://github.com/cia-ulaval/avion-cargo/wiki/Alignement-du-lacet-QLAND) corrige le lacet sur le FC
pendant la descente en `QLAND`. Le script et l'API de lacet sont maintenus ensemble
dans le [dépôt ArduPilot patché](https://github.com/bertrand-awz/ardupilot), que Docker clone
à la révision fixée dans [simulation/versions/ardupilot.version](simulation/versions/ardupilot.version) avant compilation.
Le superviseur de lacet Python a été supprimé.

## Documentation

Le [guide de contrôle du véhicule au sol](docs/controle-vehicule.md) présente l’interface de la machine à états,
le raccordement de la source de position et le test de déplacement autonome dans Gazebo.

Consultez le **[wiki du projet](https://github.com/cia-ulaval/avion-cargo/wiki)** pour l’installation,
la calibration de la caméra, les essais en simulation, l’utilisation sur Raspberry Pi et la configuration.

La [fiche descriptive du projet](https://github.com/cia-ulaval/avion-cargo/wiki/Fiche-descriptive-avion-cargo)
présente les objectifs, les livrables et les profils recherchés.

Les commandes d’installation, d’exécution, de gestion des dépendances, de formatage et de tests sont regroupées dans
**[Commandes pour développeurs](https://github.com/cia-ulaval/avion-cargo/wiki/Commandes-pour-developpeurs)**.

Le [guide des scénarios de simulation](https://github.com/cia-ulaval/avion-cargo/wiki/Scenarios-de-simulation)
fournit les commandes Docker et MAVProxy pour Iris, le QuadPlane et les cinq plans de Paradise Field.
La [référence de simulation](https://github.com/cia-ulaval/avion-cargo/wiki/Reference-de-simulation)
explique le centrage en `QLOITER` et `QLAND`, les paramètres de vol et les résultats du banc.
Le wiki recense aussi les [sources et attributions](https://github.com/cia-ulaval/avion-cargo/wiki/Sources-de-la-simulation)
et décrit la [génération du terrain de Paradise Field](https://github.com/cia-ulaval/avion-cargo/wiki/Terrain-de-Paradise-Field).

## Mission du Raspberry Pi

`poetry run run_vtol --config config/vtol.example.json` exécute la mission du Pi.
Ajoutez `--gz-simulation` pour utiliser la caméra Gazebo ; le lanceur Docker `avion-vtol` le fait automatiquement.
Les deux profils de mission partagent le même moteur de décision.
Avec `mission.dlz_delivery`, le Pi coordonne aussi le transfert et la reprise de la mission sur la DLZ.

### Assistance à l’atterrissage par défaut

En l’absence de `mission.dlz_delivery`, le FC reste responsable du décollage avion,
des waypoints, du redécollage VTOL et du retour avion. Les états du Pi observent
ces phases et décident quand intervenir. Le cycle d’assistance exécute leurs décisions.

| État du Pi | Comportement et transition |
| --- | --- |
| `idle` | Observe le FC pendant le trajet. Un décollage initial observé mène à `plane_takeoff`. Par défaut, 5 secondes continues en vol en `QLOITER` mènent à `landing_activation`. Une entrée directe en `QLAND` ou une étape d’atterrissage `AUTO` reconnue mène à `vtol_land`. |
| `plane_takeoff` | Observe le décollage exécuté par le FC, puis retourne à `idle` pour le trajet vers le marqueur. |
| `landing_activation` | Demande `QLAND` une seule fois, uniquement si le FC est encore en `QLOITER`, puis attend sa confirmation par télémétrie. |
| `vtol_land` | Ouvre la caméra, démarre la détection et WebRTC, et publie les mesures `LANDING_TARGET`. Une confirmation récente `ON_GROUND` mène à `payload_transfer`. |
| `payload_transfer` | Attend le redécollage observé du FC sans commander la charge ni le redécollage. |
| `vtol_takeoff` | Observe le redécollage du FC et attend la transition vers le vol avion. |
| `return_home` | Observe le retour avion exécuté par le FC. Aucun atterrissage final n'est ajouté au plan. |
| `mission_failed` | Conserve les communications et rapporte une erreur de démarrage, d'exécution ou de confirmation de mode. Un redémarrage de l'application est nécessaire pour réessayer. |

Une sortie de `QLOITER`, un désarmement ou une perte de connexion remet le délai d'attente à zéro.
Une sortie de la phase d'atterrissage arrête et ferme la vision avant l'exécution de l'état suivant.
Les communications MAVLink et les réceptions D3K restent disponibles dans tous les états.
Le polling MAVLink appartient à un seul runtime : le service de vision reçoit ses observations
et ne reconnecte ni ne ferme le FC. Ce partage permet de réutiliser l'algorithme de précision existant
sans lancer une seconde boucle de lecture MAVLink. La commande autonome `precision_landing` reste disponible.

La section optionnelle `mission` du fichier combiné règle les délais :

```json
"mission": {
  "landing_mode_hold_s": 5.0,
  "mode_change_timeout_s": 5.0,
  "landed_status_timeout_s": 2.0,
  "precision_landing_item_seq": null
}
```

Pour un atterrissage VTOL exécuté directement en mission `AUTO`, renseignez
`precision_landing_item_seq` avec le numéro réel de l'item d'atterrissage sur le FC.
Le Pi active alors la précision lorsque cet item est courant et que le FC confirme sa configuration multicoptère,
sans demander de changement de mode. `AUTO` seul ne permet pas d'identifier la phase de la mission.
Ce chemin correspond aux [missions VTOL AUTO d'ArduPilot](https://ardupilot.org/plane/docs/quadplane-auto-mode.html).
La valeur `null` conserve l'activation par `QLOITER`/`QLAND` uniquement.
La configuration du FC et de sa mission doit prévoir le redécollage ; le dépôt physique reste à implémenter.

## Type de marqueur

Le champ `vision.targeted_marker.type` accepte `aruco` (valeur par défaut pour les anciens fichiers de configuration) ou `faruco`.
Pour ArUco, configurez `id` et `aruco_dictionary` comme auparavant. Pour FArUco, configurez `fractal_id` et `fractal_type` (`FRACTAL_2L_6`, `FRACTAL_3L_6`, `FRACTAL_4L_6` ou `FRACTAL_5L_6`). Le champ `length` indique dans les deux cas le côté physique du marqueur extérieur, en mètres.

FArUco est une dépendance optionnelle. Sur la machine cible, installez d’abord les dépendances système de compilation et OpenCV requises par [FArUco Bridge](https://github.com/PladsElsker/faruco-bridge), puis exécutez `poetry lock` et `poetry install --with faruco`. Le générateur amont ne prend actuellement en charge qu’un seul ID fractal intégré; configurez `fractal_id` avec l’ID réellement renvoyé par le bridge.

------------------------------------------------------------------------------------------------------------------------

> Équipe Avion Cargo  
>
> Département de génie mécanique et génie industriel  
> Département d'informatique et de génie logiciel  
> Faculté des sciences et de génie  
> Université Laval  
>
> Hiver 2026
> 
------------------------------------------------------------------------------------------------------------------------

<div align="center" style="margin: 3rem 0 1rem 0; display:flex; justify-content: center; align-items: center; gap: 1rem">
  <a href="https://github.com/cia-ulaval">
    <img src="assets/img/CIA_LOGO.webp" alt="Project logo" width="140" height="140">
  </a>

  <a href="https://www.facebook.com/ULavalCargo/">
    <img src="assets/img/ula_cropped.png" alt="Project logo" width="140" height="140">
  </a>
  
</div>

<!-- BADGES LINKS -->

[python-shield]: https://img.shields.io/badge/Made%20with-Python-3776AB?style=for-the-badge&logo=python&logoColor=yellow
[python-url]: https://www.python.org/

[poetry-shield]: https://img.shields.io/badge/Built%20with-Poetry-60A5FA?style=for-the-badge&logo=poetry&logoColor=1A2CA3
[poetry-url]: https://python-poetry.org/

[rpi-shield]: https://img.shields.io/badge/Made%20for-Raspberry%20Pi-C51A4A?style=for-the-badge&logo=raspberrypi&logoColor=red
[rpi-url]: https://www.raspberrypi.com/
