# Origine des fichiers

Ce scénario rassemble les fichiers utilisés localement avec Autolander.

- `worlds/runway_iris_aruco.sdf` adapte le monde `worlds/iris_runway.sdf` du [plugin ArduPilot pour Gazebo](https://github.com/ArduPilot/ardupilot_gazebo) en ajoutant la cible d'atterrissage. Le chemin de sa texture est rendu relatif dans cette copie.
- `models/gimbal_small_3d/` provient du même dépôt, avec les réglages locaux de la caméra conservés dans `model.sdf`. Les autres fichiers du modèle sont copiés sans modification.
- `config/gazebo_iris.parm` provient du même dépôt et est conservé sans modification.
- La licence du dépôt source est reproduite dans [LICENSE.ardupilot_gazebo.md](LICENSE.ardupilot_gazebo.md). Sa révision figure dans [versions/ardupilot_gazebo_plugin.version](versions/ardupilot_gazebo_plugin.version).
- Le fichier `models/gimbal_small_3d/model.config` conserve les attributions d'origine : modèle Gazebo de Rhys Mainwaring et géométrie MotorPixie, avec les références du modèle 3D.
- La texture ArUco, la configuration Autolander et la calibration proviennent de l'installation locale utilisée pour l'essai. Le chemin de calibration dans le JSON est adapté à ce dossier.
- Le [correctif Pitot](patches/ardupilot-gazebo-pitot.patch) s'applique à la révision épinglée du connecteur ArduPilot Gazebo. Il reprend les champs prévus par le [protocole JSON SITL](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/examples/JSON/readme.md).
- L'orthophoto NAIP de l'USDA et le relief 3DEP de l'USGS sont dans le domaine public. Les tuiles exactes et la méthode de projection de Paradise Field sont indiquées dans [les sources du terrain](models/paradise_field/SOURCES.md).
