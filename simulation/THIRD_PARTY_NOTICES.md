# Origine des fichiers

Ce scénario rassemble les fichiers utilisés localement avec Autolander.

- `worlds/runway_iris_aruco.sdf` adapte le monde `worlds/iris_runway.sdf` du [plugin ArduPilot pour Gazebo à la révision `65937b7`](https://github.com/ArduPilot/ardupilot_gazebo/tree/65937b77aace16735df6f192badb0e6b4eddd056) en ajoutant la cible d'atterrissage. Le chemin de sa texture est rendu relatif dans cette copie.
- `models/gimbal_small_3d/` provient du même dépôt, avec les réglages locaux de la caméra conservés dans `model.sdf`.
- `config/gazebo_iris.parm` reprend sans modification le fichier `config/gazebo-iris-gimbal.parm` du même dépôt.
- La licence du dépôt source est reproduite dans [LICENSE.ardupilot_gazebo.md](LICENSE.ardupilot_gazebo.md).
- Le fichier `models/gimbal_small_3d/model.config` conserve les attributions d'origine : modèle Gazebo de Rhys Mainwaring et géométrie MotorPixie, avec les références du modèle 3D.
- La texture ArUco, la configuration Autolander et la calibration proviennent de l'installation locale utilisée pour l'essai. Le chemin de calibration dans le JSON est adapté à ce dossier.
- Le [commit `2d546f7` du fork du plugin Gazebo](https://github.com/bertrand-awz/ardupilot_gazebo/commit/2d546f747fc08cf4e8dec9dc4328c605a95e51e1) ajoute la simulation du Pitot avec les champs `airspeed` et `velocity_wind` du [protocole JSON SITL](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/examples/JSON/readme.md). La révision compilée figure dans [versions/ardupilot_gazebo_plugin.version](versions/ardupilot_gazebo_plugin.version).
- L'orthophoto NAIP de l'USDA et le relief 3DEP de l'USGS sont dans le domaine public. Les tuiles exactes et la méthode de projection de Paradise Field sont indiquées dans [les sources du terrain](models/paradise_field/SOURCES.md).
