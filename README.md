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

Consultez le **[wiki du projet](https://github.com/cia-ulaval/avion-cargo/wiki)** pour l’installation,
la calibration de la caméra, les essais en simulation, l’utilisation sur Raspberry Pi et la configuration.

La [fiche descriptive du projet](https://github.com/cia-ulaval/avion-cargo/wiki/Fiche-descriptive-avion-cargo)
présente les objectifs, les livrables et les profils recherchés.

Les commandes d’installation, d’exécution, de gestion des dépendances, de formatage et de tests sont regroupées dans
**[Commandes pour développeurs](https://github.com/cia-ulaval/avion-cargo/wiki/Commandes-pour-developpeurs)**.

Le [guide de simulation Gazebo](https://github.com/cia-ulaval/avion-cargo/wiki/Reference-de-simulation#essais-sans-gestion-de-mission-par-le-pi)
décrit le lancement Docker, le centrage du QuadPlane sur le marqueur et les essais sur la piste de Paradise Field.
Le wiki recense aussi les [sources et attributions](https://github.com/cia-ulaval/avion-cargo/wiki/Sources-de-la-simulation)
et décrit la [génération du terrain de Paradise Field](https://github.com/cia-ulaval/avion-cargo/wiki/Terrain-de-Paradise-Field).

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
