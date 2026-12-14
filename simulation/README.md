# Simulation complète d'Autolander

Ce dossier fournit les mondes Iris et tricopter, la caméra modifiée, les paramètres SITL
et la configuration d'Autolander. La simulation utilise une cible FArUco `FRACTAL_5L_6`
de **8 pieds de côté (2,4384 m)**, mesurés sur le marqueur extérieur hors marge blanche.

La procédure suit les quatre terminaux de l'essai. Elle démarre le contrôleur et le monde, relaie les images vers ROS 2, puis lance Autolander lorsque les deux flux sont disponibles.

## Ce qu'il vous faut

Installez Autolander, ArduPilot SITL, ROS 2 Jazzy, Gazebo Harmonic et le plugin ArduPilot en suivant le wiki. Pour le pont d'images utilisé ici, installez également :

```bash
sudo apt install ros-jazzy-ros-gz-image
poetry install --with faruco
```

La commande `image_bridge` est décrite dans la [documentation de ros_gz_image](https://docs.ros.org/en/jazzy/p/ros_gz_image/). Les révisions présentes lors de la copie sont conservées dans les fichiers `versions/*.version` et `versions/*.distribution`. Utilisez ces révisions d'ArduPilot et du plugin pour retrouver la même base de simulation. Docker clone et compile le [dépôt ArduPilot patché](https://github.com/bertrand-awz/ardupilot), avec son API de lacet QLAND, et utilise la révision fixée du plugin ArduPilot Gazebo.

Les modèles standards `runway`, `iris_with_gimbal` et `iris_with_standoffs` restent fournis par le plugin ArduPilot. Le dossier `models/gimbal_small_3d` contient la caméra modifiée et doit être recherché avant les modèles standards.

## Les fichiers de l'essai

| Fichier                                                                         | Utilisation                                                                                |
| ------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------ |
| [worlds/runway_iris_faruco.sdf](worlds/runway_iris_faruco.sdf)                   | Monde Iris avec une cible FArUco au sol ; son nom interne reste `iris_runway`.           |
| [worlds/markers/faruco.png](worlds/markers/faruco.png)                           | Texture fractale à cinq niveaux, référencée par un chemin relatif.                     |
| [models/gimbal_small_3d/model.sdf](models/gimbal_small_3d/model.sdf)             | Caméra de 640 × 480 pixels, cadence demandée de 30 Hz et réglages optiques de l'essai. |
| [config/gazebo_iris.parm](config/gazebo_iris.parm)                               | Paramètres du véhicule et de la nacelle pour SITL.                                       |
| [config/autolanding_iris_config.json](config/autolanding_iris_config.json)       | Configuration d'Autolander pour le iris.                                                   |
| [config/autolanding_vtol_config.json](config/autolanding_vtol_config.json)       | Configuration d'Autolander pour le vtol.                                                   |
| [calibration/pi_camera_calibration.yaml](calibration/pi_camera_calibration.yaml) | Calibration référencée lors de l'essai, conservée avec ses valeurs d'origine.          |

Les sources et attributions des fichiers sont indiquées dans [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

La texture de 1440 pixels contient un marqueur extérieur de 1248 pixels et une marge
blanche de 96 pixels de chaque côté. Les surfaces Gazebo mesurent donc 2,8135384615 m
de côté, afin que le marqueur lui-même mesure exactement 2,4384 m, comme `targeted_marker.length`.
Le niveau fractal est choisi automatiquement par le détecteur selon la portion visible.
L'ancien monde `runway_iris_aruco.sdf` reste disponible pour des essais ArUco avec une configuration adaptée.

## Tricopter QuadPlane avec Docker

Le diagnostic des retournements au décollage, les collisions simplifiées, le réglage
des roues et les tests physiques sont documentés dans le
[guide de stabilité QuadPlane du wiki](https://github.com/cia-ulaval/avion-cargo/wiki/Stabilite-du-QuadPlane-dans-Gazebo).

### Paradise Field, Lakeland (Advanced)

`compose-full-mission.yaml` représente le terrain de compétition du 4999 Air Show Road.
La piste visible mesure environ 215 × 15 m, sur un axe de **88,34° vrai** vers l'est.
L'avion démarre 20 m après le bord ouest, à **27,9776487° N, 82,0256148° O**.
Le lanceur SITL lit ces coordonnées et le cap dans le monde SDF. Il utilise
**39,56 m NAVD88** comme altitude sol de référence.

L'orthophoto USDA NAIP (20 juillet 2025, 30 cm source) et le relief USGS 3DEP
(LiDAR de sol à 1 m source) couvrent 1,4 × 1,4 km au premier plan. Le paysage
alentour s'étend sur 4,6 × 4,6 km. Les bâtiments et les arbres projettent des
ombres sous le soleil oblique. La canopée comporte des arbres individuels
avec des troncs et un feuillage texturé. Les positions et les hauteurs des
arbres sont estimées avec le LiDAR et l'orthophoto.
Une surface de contact continue remplace les triangles sous la piste pour
stabiliser le roulement. Les volumes des bâtiments et des arbres sont visuels.
[Sources et génération du terrain](models/paradise_field/SOURCES.md).

Avec le monde Paradise Field ouvert, placez la caméra Gazebo en vue aérienne
oblique depuis le sud-ouest. Faites ensuite pivoter la vue autour de la piste
pour observer la parallaxe des toits et de la canopée.

```bash
docker compose exec dev gz service -s /gui/move_to/pose \
  --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'pose: {position: {x: -330, y: -250, z: 265}, orientation: {x: -0.09065267, y: 0.23448282, z: 0.34901584, w: 0.90276677}}'
```

Les traits orange et rouge matérialisent le départ d'entraînement et le repère de
premier virage à **400 pi (121,92 m)**. Au nord de la piste se trouvent la charge
et la DLZ d'entraînement, qui mesure 8 pi de côté et 4 mm d'épaisseur. Le détecteur
est réglé pour le motif FArUco `FRACTAL_5L_6` de 1,780 m, mesuré hors marge blanche.
Le scénario Advanced utilise la [calibration de la caméra Gazebo](calibration/gazebo_vtol_camera.yaml)
avec la position du capteur dans le modèle VTOL.
La position de la DLZ et les marquages officiels sont déterminés sur place.
Le trait de départ reprend le schéma d'entraînement 2025. La distance du trait
rouge correspond à la règle de premier virage Advanced 2027.
[Calendrier et site SAE Aero Design](https://www.saeaerodesign.com/cdsweb/reg/UpcomingCompList.aspx).

Le monde utilise **19,6 °C** au sol et un vent régulier de **3,3 m/s venant du
090° vrai**. La température correspond aux normales NOAA 1991–2020 du 5 au 7 mars
à Lakeland. La vitesse est la moyenne des observations horaires de mars 2023–2026
à KLAL, calmes inclus. L'est est le secteur de provenance le plus fréquent.
La pression de référence ISA est de 1 013,25 hPa au niveau de la mer.
[Normales NOAA](https://www.weather.gov/media/tbw/climate/normals/LLDF1DailyTable.pdf#page=3),
[archives horaires KLAL](https://mesonet.agron.iastate.edu/request/download.phtml?network=FL_ASOS).

Pour simuler le vent moyen de jour (4,3 m/s) pendant un essai, publiez la nouvelle
vitesse dans le repère est–nord–haut. Utilisez `x: 0` pour un essai sans vent.

```bash
docker compose exec dev gz topic -t /world/iris_runway/wind -m gz.msgs.Wind \
  -p 'linear_velocity: {x: -4.3, y: 0, z: 0}, enable_wind: true'
```

Les flux Gazebo `/model/vtol/gnss`, `/model/vtol/air_pressure` et
`/model/vtol/altimeter` servent de références de diagnostic. Le baromètre Gazebo
utilise l'ISA en altitude locale. ArduPilot reçoit le mouvement, l'IMU et le
télémètre inférieur du monde. Le correctif du connecteur JSON ajouté à l'image
Docker lui fournit aussi le vent NED et une mesure de vitesse air qui tient
compte de l'orientation du Pitot. Le GNSS et le baromètre de l'EKF sont émulés
dans SITL, avec un GNSS à 5 Hz et 100 ms de latence.

Avec un stockage SITL déjà utilisé, chargez `gazebo_vtol.parm` puis redémarrez
SITL pour appliquer le type de Pitot simulé et son offset nul. Les paramètres
enregistrés ont priorité sur les valeurs par défaut de `--add-param-file`.

### Mission Advanced avec arrêt sur la DLZ

Importez [paradise_advanced.waypoints](missions/paradise_advanced.waypoints) dans
QGroundControl ou chargez le fichier avec MAVProxy. Le parcours utilise le scénario
`compose-full-mission.yaml`. Les altitudes de navigation sont relatives au départ
sur la piste. Le redécollage monte de 20 m au-dessus de la DLZ.

| Items  | Phase                                                                                                                            |
| ------ | -------------------------------------------------------------------------------------------------------------------------------- |
| 1–2   | Décollage conventionnel vers l'est et prolongement dans l'axe jusqu'à environ 225 m du départ.                                |
| 3–12  | Dix waypoints tous les 24° sur un arc à gauche de 114 m de rayon, au nord de la piste.                                         |
| 13–14 | Sortie tangente vers le sud-ouest, alignée sur la DLZ.                                                                          |
| 15     | `Loiter Unlimited` à 7 m au-dessus de la DLZ (`27.9780703, -82.0250184`), suivi de `QLOITER` de précision puis du posé. |
| 16–19 | Redécollage VTOL automatique à 20 m après le dépôt, transition et retour en avion.                                          |
| 20–23 | Mise en axe à l'ouest, finale et atterrissage conventionnel vers l'est.                                                         |

Les points de l'arc de 240° sont espacés d'environ 47 m et directement visibles
dans le plan QGroundControl. Leur rayon d'acceptation de 18 m permet à ArduPilot
d'amorcer le virage vers le point suivant avant de passer sur le point courant.
Le profil Advanced plafonne la commande de gaz au décollage à 70 % pour limiter
l'accélération avant l'entrée dans l'arc.
[Navigation entre waypoints dans ArduPlane](https://ardupilot.org/plane/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-waypoint).

Dans ce plan, l'item 15 est un stationnaire de mission. Le Pi lit le plan sur
sa connexion MAVLink et recherche un seul `Loiter Unlimited` à moins de 5 m de
la DLZ suivi d'un redécollage VTOL. Une renumérotation est donc possible.
Si la correspondance est absente ou ambiguë, le Pi suspend l'intervention.
À l'approche, les seuils `vision_entry_m` et `vision_exit_m` valent 30 et 40 m.
La proximité déclenche la caméra, la recherche du motif et la diffusion vidéo.
L'envoi des mesures au FC attend l'autorisation de guidage.

`Q_GUIDED_MODE=1` permet à ArduPilot
de freiner et de rejoindre ce point en VTOL. Le compagnon transmet les mesures
FArUco, active l'auxiliaire PrecLoiter et passe en `QLOITER` à l'approche du
stationnaire. Il maintient les gaz au neutre pendant le centrage. Dans MAVProxy
ou QGroundControl, `PLND: PrecLoiter enabled` et `PLND: Target Acquired`
indiquent l'activation et l'acquisition de la cible.
Le profil Paradise attend que l'estimation GPS soit à moins de 1,25 m du
centre de la DLZ avant de passer en `QLOITER`. Cela garde le motif plus près
du centre de l'image lorsque le contrôleur prend le relais.

Une fois la cible acquise par ArduPilot et centrée à moins de 0,65 m pendant
deux secondes, le compagnon attend une vitesse sol inférieure à 0,20 m/s
pour demander `QLAND`. Le profil Advanced fixe les
vitesses de descente à 0,65 m/s en hauteur et 0,25 m/s en finale, sous 4 m.
Au-dessus de 3 m, le compagnon revient en `QLOITER` si ArduPilot perd le
verrouillage ou si la vision reste muette pendant 1,5 s. Un `QLAND` sélectionné
directement permet aussi d'observer la correction et termine la manœuvre au posé.
[Missions AUTO QuadPlane](https://ardupilot.org/plane/docs/quadplane-auto-mode.html).

Le posé confirmé ferme la caméra et coupe le flux vidéo, même si l'avion est
encore armé. Après l'arrêt et le désarmement sur la DLZ, `avion-vtol` demande le dépôt
à `payload-1` par D3K. `avion-payload` accepte la demande, puis envoie le résultat
simulé `ParkingCompleted` après 10 s. La maquette de la charge est garée à côté de
la DLZ pour dégager le motif.

Les 45 s commencent au posé confirmé. À l'échéance, si la confirmation du dépôt
manque, le compagnon abandonne le dépôt et lance la reprise dès qu'ArduPilot est
désarmé et que la télémétrie au sol est valide. Il demande `QLOITER`, sélectionne
l'item 16, attend l'armement normal et rend la navigation à ArduPilot en `AUTO`.
Le délai et l'identité du payload se règlent dans le
[profil du compagnon](config/main_vtol_config.json). Pour tester le retour sans
confirmation, gardez `avion-payload` arrêté pendant le vol. Le
[profil du payload](config/main_payload_config.json) définit son délai de réponse.
Les journaux `avion-vtol.log` et `avion-payload.log` se trouvent dans le répertoire
`logs/simulation` horodaté affiché par le lanceur.

#### Rejouer un dépôt ou une récupération

Le [profil de simulation](config/main_vtol_config.json) utilise
`mission.dlz_delivery.simulated_operation`. La valeur `deposit` demande un dépôt.
La valeur `recovery` demande une récupération, avec une réponse simulée après
`simulated_dock_confirmation_s` côté charge. La valeur `unknown`, utilisée par
défaut si le champ est absent, bloque le transfert et le départ automatiques.
Ce sélecteur simule la décision en attendant le capteur d'arrimage.

Les applications utilisent `data/interventions.sqlite3` sur le Pi et
`data/simulated-transfers.sqlite3` pour la charge simulée. Pour isoler un
scénario, choisir des chemins dédiés avec `VTOL_INTERVENTION_DB` et
`PAYLOAD_SIMULATION_DB`. Conserver les mêmes fichiers lors d'un redémarrage
ou entre les deux sorties d'un même scénario. Le Pi attend une preuve de
nouvelle sortie avant d'autoriser une autre intervention.
Le [banc de comparaison](#comparer-les-circuits-advanced-chronométrés)
utilise un journal temporaire et une charge de test pour chaque essai de dépôt.

Le lanceur `avion-vtol` charge ROS 2 Jazzy et utilise le Python de `.venv`.
Pour lancer le compagnon seul depuis le conteneur déjà démarré, le script
monté dans le dépôt est disponible directement.

```bash
docker compose exec dev bash docker/avion-vtol.sh
```

Avec les services démarrés séparément, lancez aussi le payload dans un autre
terminal pour recevoir la confirmation.

```bash
docker compose exec dev .venv/bin/python -m payload.main --config simulation/config/main_payload_config.json
```

Le règlement SAE 2027 demande un déchargement en moins d'une minute et limite
la mission complète à quatre minutes (p. 38–39). Les 45 s correspondent au délai
choisi pour ce scénario.

Pour sélectionner le plan et démarrer la première branche dans MAVProxy,
attendez que le GPS et l'EKF soient prêts sur la piste.

```text
param load /workspace/avion-cargo/simulation/config/gazebo_vtol.parm
param load /workspace/avion-cargo/simulation/config/gazebo_fixed_wing_landing.parm
param load /workspace/avion-cargo/simulation/config/gazebo_advanced.parm
wp load /workspace/avion-cargo/simulation/missions/paradise_advanced.waypoints
rc 1 1500
rc 2 1500
rc 3 1000
rc 4 1500
mode FBWA
wp set 1
arm throttle
mode AUTO
```

Pour reprendre manuellement depuis la DLZ après un posé et un désarmement
confirmés en `QLAND`, sélectionnez l'item 16 avant de reprendre `AUTO`.

```text
mode QLOITER
wp set 16
arm throttle
mode AUTO
```

### Comparer les circuits Advanced chronométrés

Les plans de livraison conservent le `Loiter Unlimited` en item 15, le
redécollage VTOL en item 16 et l'arrivée conventionnelle dans le sens du
décollage. Chargez les trois fichiers de paramètres du plan de référence,
puis le complément du plan choisi, avant de charger les waypoints.

| Plan QGroundControl                                                              | Dernier fichier SITL à charger                                                      | Temps mesuré | Distance horizontale | Distance 3D |
| -------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------ | ------------: | -------------------: | ----------: |
| [Référence](missions/paradise_advanced.waypoints)                               | [gazebo_advanced.parm](config/gazebo_advanced.parm)                                   |       250,9 s |              2 135 m |     2 182 m |
| [Retour compact](missions/paradise_advanced_retour_compact.waypoints)             | [gazebo_advanced_retour_compact.parm](config/gazebo_advanced_retour_compact.parm)     |       212,6 s |              1 694 m |     1 736 m |
| [Circuit VTOL bas](missions/paradise_advanced_circuit_compact_vtol_bas.waypoints) | [gazebo_advanced_vtol_bas.parm](config/gazebo_advanced_vtol_bas.parm)                 |       183,7 s |              1 426 m |     1 457 m |
| [Livraison rapide](missions/paradise_advanced_livraison_rapide.waypoints)         | [gazebo_advanced_livraison_rapide.parm](config/gazebo_advanced_livraison_rapide.parm) |       177,4 s |              1 346 m |     1 381 m |

#### Paramètres ArduPlane des quatre vols

Les valeurs viennent de l'ordre de chargement des fichiers `.parm` et des
valeurs par défaut du [firmware épinglé pour les essais](versions/ardupilot.version).

| Paramètre                           | Référence | Retour compact | Circuit VTOL bas | Livraison rapide | Action                                                                         |
| ------------------------------------ | ----------: | -------------: | ---------------: | ---------------: | ------------------------------------------------------------------------------ |
| `TKOFF_THR_MAX` (%)                |          70 |             55 |               55 |               55 | Plafond des gaz au décollage conventionnel.                                   |
| `TKOFF_ROTATE_SPD` (m/s)           |           0 |             13 |               13 |               13 | Seuil de vitesse air pour engager la rotation. Zéro désactive le seuil.      |
| `STEER2SRV_DRTSPD` (m/s)           |           2 |              1 |                2 |                1 | Vitesse sol à partir de laquelle la commande de direction est limitée.       |
| `STEER2SRV_DRTFCT` (° par m/s)    |          20 |             50 |               20 |               50 | Réduction du débattement autorisé par unité de vitesse au-dessus du seuil. |
| `STEER2SRV_DRTMIN` (centi-degrés) |          50 |              0 |               50 |                0 | Minimum du débattement maximal après réduction.                             |
| `NAVL1_PERIOD` (s)                 |          17 |             17 |               17 |               15 | Période de guidage latéral en mode avion.                                    |
| `Q_PILOT_SPD_UP` (m/s)             |         2,5 |            2,5 |              2,5 |              3,2 | Limite de vitesse de montée utilisée au redécollage VTOL, item 16.          |
| `Q_WP_SPD_DN` (m/s)                |        0,65 |           0,65 |             0,90 |             0,90 | Consigne de descente VTOL en hauteur.                                          |
| `Q_LAND_FINAL_ALT` (m)             |           4 |              4 |                3 |              2,5 | Hauteur sous laquelle la descente finale utilise `Q_LAND_FINAL_SPD`.         |
| `QYAW_MIN_HGT` (m)                 |           4 |              4 |                4 |              2,5 | Hauteur minimale au-dessus du marqueur pour corriger le lacet.                 |
| `QYAW_FORWARD` (°)                |           0 |              0 |                0 |              180 | Décalage de lacet par rapport à l'axe du marqueur.                           |

Le calcul de direction du Retour compact et de la Livraison rapide ramène
la borne de commande automatique à zéro à 1,9 m/s. ArduPlane interpole la
descente entre `Q_WP_SPD_DN` en hauteur et la vitesse finale commune de 0,25 m/s
dans les 6 m au-dessus de `Q_LAND_FINAL_ALT`.
[Référence des paramètres ArduPlane](https://ardupilot.org/plane/docs/parameters.html).

`Q_WP_SPEED_UP` est un nom historique, inscrit à 250 dans les fichiers de
base et à 320 dans le complément du Circuit VTOL bas. Le chargeur des
fichiers par défaut du firmware épinglé ignore ce nom. Le paramètre actuel
`Q_WP_SPD_UP` vaut 2,5 m/s dans les quatre essais. L'item 16 utilise
`Q_PILOT_SPD_UP` pour la montée au redécollage.
[Consigne de montée des waypoints VTOL](https://ardupilot.org/plane/docs/parameters.html#q-wp-spd-up-waypoint-climb-speed-target).

#### Réglages dans les plans QGroundControl

Les stations sont comptées sur l'axe de la piste depuis le repère de départ.
Les hauteurs des waypoints sont relatives à l'origine, avec la hauteur de
l'item 16 comptée depuis la position du redécollage.

| Réglage du plan                                                                 | Référence            | Retour compact         | Circuit VTOL bas      | Livraison rapide      |
| -------------------------------------------------------------------------------- | ---------------------- | ---------------------- | --------------------- | --------------------- |
| Décollage avion, item 1 (tangage minimal / altitude cible)                      | 10° / 26 m            | 8° / 12 m             | 8° / 12 m            | 8° / 12 m            |
| Prolongement dans l'axe, item 2 (station / altitude / rayon d'acceptation)       | +225 / 28 / 14 m       | +225 / 12 / 14 m       | +168 / 12 / 8 m       | +168 / 12 / 8 m       |
| Arc aller, items 3 à 12 (rayon géométrique / altitudes / rayon d'acceptation) | 114 / 22–27 / 18 m    | 114 / 20–22 / 18 m    | 58 / 14–15 / 7 m     | 58 / 14–15 / 7 m     |
| Approche DLZ, items 13 et 14 (altitudes / rayons d'acceptation)                  | 20 et 20 m / 8 et 12 m | 20 et 20 m / 8 et 12 m | 13 et 12 m / 7 et 7 m | 14 et 14 m / 2 et 7 m |
| Distances des waypoints 13 et 14 au stationnaire                                 | 100 et 74 m            | 100 et 74 m            | 75 et 58 m            | 82 et 66 m            |
| Stationnaire DLZ, item 15                                                        | 7 m                    | 7 m                    | 6,3 m                 | 6,3 m                 |
| Hauteur de redécollage, item 16                                                 | 20 m                   | 20 m                   | 12 m                  | 10 m                  |
| Retour avion avant la mise en axe (altitudes / rayon d'acceptation)              | 30–33 / 30 m          | 14–22 / 12 puis 9 m   | 12–16 / 12 puis 9 m  | 14–22 / 12 puis 9 m  |
| Mise en axe (station / altitude / rayon d'acceptation)                           | −454 / 34 / 30 m      | −153 / 12 / 9 m       | −153 / 12 / 9 m      | −153 / 12 / 9 m      |
| Dernier waypoint avant `NAV_LAND` (station / altitude / rayon d'acceptation)   | −255 / 20 / 30 m      | −85 / 9 / 12 m        | −85 / 9 / 12 m       | −85 / 9 / 12 m       |
| Station de toucher visée par `NAV_LAND`                                       | +50 m                  | +53 m                  | +53 m                 | +53 m                 |

Les quatre essais visent 15 m/s en croisière avion (`AIRSPEED_CRUISE`) et
12 m/s en finale (`TECS_LAND_ARSPD`), avec `LAND_PITCH_DEG=3`,
`WP_RADIUS=30` m, `Q_OPTIONS=1030` et `Q_ASSIST_SPEED=-1`. Ils utilisent aussi
`Q_GUIDED_MODE=1`, `WP_LOITER_RAD=85` m et `PLND_XY_DIST_MAX=0.7` m pour
l'approche DLZ. Le compagnon applique le rayon d'entrée en `QLOITER` de
1,25 m. Le banc simule une confirmation de dépôt après 10 s, avec un délai
d'abandon de 45 s. Le vent du monde Gazebo vient de l'est à 3,3 m/s.
[Profil avion](config/gazebo_fixed_wing_landing.parm) ·
[Profil Advanced](config/gazebo_advanced.parm) ·
[Compagnon](config/main_vtol_config.json) · [Monde Gazebo](worlds/paradise_vtol_payload_faruco.sdf).

Les trois premiers vols reçoivent une mesure de position de cible produite
par le banc d'essai. La Livraison rapide utilise la caméra Gazebo à 12 Hz
et le détecteur FArUco du compagnon. Cette chaîne fournit l'orientation
nécessaire à l'alignement en lacet. Pour ce test à caméra, le délai
d'expiration du heartbeat passe de 3 à 8 s afin de tolérer le rendu
logiciel. Les temps mesurent chaque combinaison complète de trajectoire,
réglages et données de guidage.
[Banc d&#39;essai Gazebo et SITL](../tests/vtol/integration/test_gazebo_takeoff.py).

#### Comparer les circuits Advanced

Le [banc de simulation](benchmark_gazebo_missions.sh) lance un seul profil ou compare
plusieurs profils dans les mêmes conditions. Depuis la racine du dépôt, avec
le conteneur de développement démarré, ouvrez le menu et entrez par exemple
`1 2` pour comparer Livraison rapide et Retour compact.

```bash
docker compose exec dev bash simulation/benchmark_gazebo_missions.sh --interactive
```

Si le service est arrêté et que son image et son environnement Python sont
déjà préparés, le menu fonctionne aussi dans un conteneur éphémère.

```bash
docker compose run --rm --no-deps --entrypoint bash dev simulation/benchmark_gazebo_missions.sh --interactive
```

Pour automatiser les essais, indiquez les profils et le nombre de vols **par
profil**. La deuxième commande ci-dessous lance six vols au total.

```bash
# Cinq vols de Livraison rapide
docker compose exec -T dev bash simulation/benchmark_gazebo_missions.sh livraison-rapide -n 5

# Trois vols de chaque profil, avec la caméra FArUco
docker compose exec -T dev bash simulation/benchmark_gazebo_missions.sh livraison-rapide retour-compact -n 3

# Deux vols par profil sans rendu caméra, sans confirmation de dépôt
docker compose exec -T dev bash simulation/benchmark_gazebo_missions.sh --all -n 2 --guidance pose --deposit timeout

# Vérifier les fichiers et l'ordre de passage sans démarrer Gazebo
bash simulation/benchmark_gazebo_missions.sh reference vtol-bas -n 2 --dry-run
```

- `--list` affiche les quatre profils. `--all` les sélectionne tous. Le banc
  exécute les vols en série et inverse l'ordre des profils à chaque tour.
  Chaque vol a sa propre instance Gazebo et un stockage SITL neuf.
- `-n` ou `--runs` fixe le nombre d'essais par profil, trois par défaut.
  Un vol rejeté compte comme un essai et reste dans le rapport.
- `--guidance camera` utilise la caméra Gazebo à 12 Hz et FArUco par défaut.
  `--guidance pose` calcule la position relative de la cible à partir de la
  pose simulée de l'avion. Les deux modes visent le centre de `faruco_dlz`
  défini dans le [monde Gazebo](worlds/paradise_vtol_payload_faruco.sdf)
  et utilisent la taille du marqueur du [profil du compagnon](config/main_vtol_config.json).
  Le réglage choisi s'applique à toute la campagne.
- `--deposit confirmed` simule par défaut la confirmation après 10 s sur
  l'horloge Gazebo. `--deposit timeout` teste la reprise sans réponse de
  la charge. Le délai d'abandon du compagnon utilise son horloge monotone.
- Pour tester un autre fichier de paramètres, passez `--parameters chemin.parm`
  avec un seul profil. Il remplace le complément chargé après les trois
  fichiers de base. Le profil `reference` utilise seulement les fichiers de base.
- La commande historique `bash simulation/benchmark_livraison_rapide.sh 3`
  conserve le guidage caméra et accepte toujours `GAZEBO_ADVANCED_PARAMETERS`.
  Les deux scripts acceptent les nouvelles options. Pour changer de domaine
  ROS, réglez `GAZEBO_BENCHMARK_ROS_DOMAIN_ID` (74 par défaut).

#### Lire les résultats

Chaque campagne crée un dossier unique sous `logs/paradise-advanced-chrono/`
ou sous le dossier parent choisi avec `--output`. Le terminal affiche son chemin.
Le premier profil indiqué sert de référence pour les différences de médiane.
Le terminal rappelle le temps réel écoulé chaque minute. Les graphiques
utilisent le temps simulé, du début du roulage à l'arrêt au retour.

| Fichier | Contenu |
| --- | --- |
| `campagne.json` | Profils, nombre d'essais, guidage, dépôt et fichiers utilisés pour lancer les vols. |
| `essais.csv` | Verdict pytest, bilan, motif, mesures et chemins vers le journal et la trace de chaque essai. |
| `synthese.csv` | Validations, taux de réussite, temps moyen, médiane, écart-type, extrêmes et écart au premier profil. |
| `synthese.png` | Réussite, temps simulé, écart au centre de la DLZ, marge des roues et écart de cap maximal au roulage. |
| `comparatif.png` | Durée par phase et trajectoire de chaque vol mesurable. |
| `roulage.png` | Trajectoire au sol et évolution de l'écart de cap entre le toucher et l'arrêt. Les pointillés indiquent les limites de 6 m et 20°. |
| `mesures.json`, `sections.csv`, `trajectoire_*.csv` | Mesures détaillées, chronologie et coordonnées des vols mesurables. |

Le rapport distingue deux mesures prises au même arrêt sur la DLZ, lorsque
l'avion reste au sol à moins de 0,15 m/s pendant au moins 0,8 s.

- `dlz_ecart_centre_m` mesure la distance horizontale entre l'origine du
  modèle de l'avion et le centre du marqueur. Une valeur proche de zéro
  indique un bon centrage.
- `dlz_marge_roues_m` mesure la plus petite marge entre les centres des roues
  projetés au sol et les bords de la DLZ. Une marge négative indique qu'au
  moins un centre de roue dépasse un bord. La synthèse indique la moyenne
  et le minimum des marges des vols validés.

Les anciennes campagnes en mode `pose` visaient un point situé 75 cm au nord
du centre. La relecture conserve les trajectoires enregistrées. Pour comparer
les deux guidages sur la même cible, relancez les vols en mode `pose`.

Les statistiques de performance utilisent uniquement les vols validés par
pytest avec une trace exploitable. Le dénominateur du taux de réussite
comprend tous les essais. Les graphiques conservent les vols rejetés lorsque
leur trace est complète. Les graphiques détaillés sont paginés par dix vols.
Un écart de cap de 20° ou plus ou un franchissement des limites de roulage
invalide toujours le vol. Les journaux restent accessibles dans
`<profil>/essai-N/`, y compris quand l'analyse échoue.

Le code de sortie est `0` si tous les essais sont validés et mesurés, `1` si
un essai est rejeté, incomplet ou en erreur, `2` en cas de problème de
configuration ou de lancement du banc et `130` pour une interruption clavier.

Pour régénérer les graphiques sans relancer Gazebo, passez à `--replay` le
dossier de la campagne. La relecture crée un dossier distinct et accepte
aussi les anciennes campagnes `livraison-rapide.*`. Elle conserve le verdict
des vols d'origine. Dans le conteneur, remplacez `comparaison.XXXXXXXX`
par le nom affiché à la fin du benchmark.

```bash
bash simulation/benchmark_gazebo_missions.sh --replay logs/paradise-advanced-chrono/comparaison.XXXXXXXX
```

Dans le vol publié de **177,4 s**, l'avion franchit l'entrée du retour sur
piste à **137,2 s**. La finale et le roulage occupent encore **40,3 s**.
Pour comparer deux essais, utilisez l'horloge de simulation du premier
mouvement à l'arrêt sur piste. Le délai avant le désarmement final et
la cadence du simulateur font varier le temps mesuré à la montre.

#### Exécuter directement le test Gazebo et analyser une trace

Le test opt-in suivant crée son instance Gazebo et ArduPlane dans un répertoire
temporaire, avec ses propres ports. Exécutez-le depuis la racine du dépôt
dans le conteneur de développement. Pour mesurer avec la caméra, chargez
aussi l'environnement ROS 2 Jazzy et exportez `GAZEBO_ADVANCED_CAMERA=1`.

```bash
GAZEBO_SITL_TESTS=1 \
GAZEBO_ADVANCED_MISSION=simulation/missions/paradise_advanced_retour_compact.waypoints \
GAZEBO_ADVANCED_PARAMETERS=simulation/config/gazebo_advanced_retour_compact.parm \
.venv/bin/python -m pytest \
  --basetemp=/tmp/paradise-advanced-chrono \
  'tests/vtol/integration/test_gazebo_takeoff.py::test_gazebo_advanced_lands_at_dlz_and_returns_to_runway[confirmed]'

.venv/bin/python simulation/analyze_gazebo_trace.py --output logs/paradise-advanced-chrono/retour-compact-rejoue \
  "Retour compact=$(find /tmp/paradise-advanced-chrono -name trace.json -print -quit)"
```

Le chronomètre suit Gazebo du premier mouvement sur la piste à l'arrêt
après le retour. Il fournit les distances horizontales et 3D à partir
des positions du modèle et chronomètre séparément la descente, la livraison,
le redécollage, la finale et le roulage. Le test transmet la confirmation du
dépôt 10 s après la demande sur l'horloge de simulation. Les conditions de
vol se vérifient sur le tracé d'entraînement, avec le repère de 400 pi et le
retour vers le trait orange. Les essais couvrent le cycle de livraison.
La maquette de charge reste garée et la confirmation simule le dépôt.
La référence XFLR5 et le modèle VTOL hors antennes D3K totalisent 1,590 kg.
Les trois antennes D3K ajoutent 1 g chacune dans Gazebo, pour une masse
simulée de 1,593 kg. Le plafond Advanced de 3,50 lb correspond à environ
1,58757 kg. Les circuits servent à l'entraînement.
[Bilan de masse XFLR5](config/real_plane_sim_aero_params/cog_inertia.png).
La pesée avec la charge, sa séparation physique sur la DLZ et les limites
de vol officielles restent à vérifier pour la compétition.
[Règlement SAE Aero Design 2027, §§ 3.8, 3.9 et 8.4 à 8.11](https://www.saeaerodesign.com/cdsweb/reg/CompInfo.aspx?CompetitionID=4d57fab5-e997-4880-8ab2-526076c8c643).

### Atterrir en avion sur la piste

Le scénario Paradise fournit une mission complète de décollage, circuit et atterrissage
conventionnel : [missions/paradise_fixed_wing.waypoints](missions/paradise_fixed_wing.waypoints).
Dans la console MAVProxy de `launch-simulation.sh`, appareil posé et désarmé au point
de départ, charger ses paramètres complémentaires puis la mission :

```text
param load /workspace/avion-cargo/simulation/config/gazebo_vtol.parm
param load /workspace/avion-cargo/simulation/config/gazebo_fixed_wing_landing.parm
wp load /workspace/avion-cargo/simulation/missions/paradise_fixed_wing.waypoints
wp list
rc 1 1500
rc 2 1500
rc 3 1000
rc 4 1500
mode FBWA
wp set 1
arm throttle
mode AUTO
```

Attendre la confirmation du chargement et que GPS/EKF soit prêt avant d'armer.
La mission se termine par `NAV_LAND` en `AUTO`. Le complément désactive l'assistance
automatique VTOL (`Q_ASSIST_SPEED=-1`) pour permettre l'essai avion, et configure
`RTL_AUTOLAND=2` pour son marqueur `DO_LAND_START`. Ces réglages sont mémorisés par
SITL. Le guide du wiki détaille les réglages QuadPlane et le protocole d'essai.
[Atterrissage avion sur piste](https://github.com/cia-ulaval/avion-cargo/wiki/Atterrissage-avion-sur-piste).

Le circuit décolle vers l'est. Il prévoit une finale alignée de 305 m depuis
20 m de hauteur (pente de 6,6 %). La cible de toucher `27.9776618, -82.0251068`
se trouve 50 m après le trait orange et laisse environ 145 m de piste
pour le roulage.

Charger explicitement le complément de paramètres avant chaque essai : il restaure
`AIRSPEED_CRUISE=15`, `WP_RADIUS=30` et `TECS_LAND_ARSPD=12`, même après des modifications
dans QGC. Les fichiers `--add-param-file` fournissent des valeurs par défaut et
ne remplacent pas les valeurs déjà mémorisées dans l'EEPROM SITL.

Pour vérifier la géolocalisation et les instruments puis rejouer le circuit
d'essai dans le conteneur :

```bash
docker compose exec -e GAZEBO_SITL_TESTS=1 dev poetry run pytest \
  tests/vtol/integration/test_gazebo_takeoff.py::test_paradise_geolocation_and_instruments \
  tests/vtol/integration/test_gazebo_takeoff.py::test_gazebo_fixed_wing_runway_landing -v
```

### Démarrer le scénario tricopter

Docker clone `https://github.com/bertrand-awz/ardupilot.git` à la révision
`ardupilot=` de [versions/ardupilot.version](versions/ardupilot.version), qui contient l'API de lacet et
l'applet `qland_yaw_alignment.lua`. Aucune copie locale d'ArduPilot n'est requise.
Depuis la racine d'Autolander, activez le scénario tricopter puis lancez la simulation :

```bash
docker compose -f compose.yaml -f compose-full-mission.yaml up --build --force-recreate -d dev
COMPOSE_FILE=compose.yaml:compose-full-mission.yaml bash scripts/launch-simulation.sh
```

Ajoutez vos fichiers Compose habituels pour l'affichage ou le GPU aux deux commandes.
La préparation Docker installe le groupe optionnel `faruco`. Pour un conteneur existant
dont les dépendances ont déjà été préparées, exécutez `docker compose exec dev poetry install --with dev,faruco`.
Après un changement de cible ou de dimensions, relancez Gazebo et Autolander pour charger
à la fois le monde et les paramètres de détection.
Le [Dockerfile](../Dockerfile) définit directement le script `/usr/local/bin/avion-sitl`
dans son bloc `CREATE_LAUNCHERS`, comme les autres lanceurs du conteneur.
Le lancement complet et le raccourci `avion-sitl` exécutent cette même version,
figée lors de la construction de l'image. Les paramètres de simulation sont lus
dans le dépôt monté sous `/workspace/avion-cargo`.

Après une modification du lanceur ou du Dockerfile, arrêtez la simulation puis
reconstruisez et recréez le conteneur avec la commande ci-dessus. Si seules les
variables d'environnement ou les publications de ports de Compose ont changé,
utilisez `docker compose -f compose.yaml -f compose-full-mission.yaml up --force-recreate -d dev`,
avec les mêmes fichiers Compose X11/NVIDIA éventuels. Un simple `restart` n'applique
pas ces changements. Voir les [options de `docker compose up`](https://docs.docker.com/reference/cli/docker/compose/up/).

Avant chaque démarrage d'ArduPlane, le lanceur vérifie et installe
`scripts/plane_precland.lua` et `scripts/qland_yaw_alignment.lua` dans le dossier ArduPilot utilisé comme répertoire de travail
de SITL. Les deux applets proviennent de `libraries/AP_Scripting/applets/`
dans le dépôt patché cloné dans l'image. Le lanceur répare un lien
absent ou cassé et refuse de démarrer si la source manque. Un script personnalisé déjà
présent est préservé et signalé pour inspection s'il diffère de l'applet fournie.

Pour démarrer uniquement SITL dans le conteneur configuré pour le scénario tricopter :

```bash
docker compose exec dev /usr/local/bin/avion-sitl
```

Si `avion-sitl` affiche directement `SIM_VEHICLE: Start` sans le message
`QuadPlane precision landing script ready`, l'ancien lanceur est encore installé dans
le conteneur. Reconstruisez l'image et recréez le conteneur avec `up --build --force-recreate -d dev`,
en conservant vos fichiers Compose. Une recréation seule conserve le lanceur de
l'image existante ; une modification du dépôt n'actualise pas cette copie.

Le terminal doit afficher `QuadPlane precision landing script ready`, puis MAVProxy
doit recevoir `PLND: Loaded`. Le profil [gazebo_vtol.parm](config/gazebo_vtol.parm)
active `SCR_ENABLE=1`, `PLND_ENABLED=1`, `PLND_TYPE=1` et affecte `RC7_OPTION=39`.
En `QLOITER`, activez RC7 avec `rc 7 1900` et vérifiez `PLND: PrecLoiter enabled`.
En `QLAND`, l'applet applique automatiquement les corrections lorsque la cible est acquise.

Le script de lacet doit également annoncer `QYAW: loaded; QLAND yaw controller`.
Après ce message, activez-le dans MAVProxy avec `param set QYAW_ENABLE 1`.
Ce paramètre Lua n'est disponible qu'après chargement du script et n'est pas
initialisé par le fichier de valeurs par défaut de SITL sur cette révision.
`QYAW_MIN_HGT=4` l'arrête sous quatre mètres au-dessus de la cible.
Le Dockerfile compile le firmware et inclut les applets depuis le dépôt patché.
Pour intégrer une modification du Lua ou des sources ArduPilot, la pousser dans
ce dépôt, actualiser le commit `ardupilot=` de [versions/ardupilot.version](versions/ardupilot.version),
puis exécuter `up --build --force-recreate -d dev`.
Les paramètres, le protocole et l'installation sur un FC sont décrits dans le
[guide d&#39;alignement Lua](https://github.com/cia-ulaval/avion-cargo/wiki/Alignement-du-lacet-QLAND).

Le profil tricopter vise une descente nominale de 20 m en moins de 45 secondes
jusqu'au contact : 1,5 m/s en hauteur, ralentissement entre 14 et 8 m, puis
0,3 m/s sous 8 m. Le calcul idéal donne 38,7 s, dont 26,7 s à basse vitesse.
Le centrage reste prioritaire et peut prolonger la descente au-delà de 45 s.
Voir le [profil détaillé](https://github.com/cia-ulaval/avion-cargo/wiki/Alignement-du-lacet-QLAND#descente-de-20-m-avec-un-objectif-de-45-secondes).

`PrecLand: Init Complete` confirme seulement l'initialisation de l'estimateur : ce message
ne prouve pas que l'applet de commande est chargée. Sans elle, la vision peut détecter le
marqueur et transmettre `LANDING_TARGET` sans que le QuadPlane se recentre.
Si `PLND: Loaded` manque malgré l'installation, vérifiez les paramètres effectivement
chargés par SITL, notamment `SCR_ENABLE` et `PLND_ENABLED`, ainsi que les erreurs Lua.
Redémarrez SITL après la restauration du script; un processus déjà lancé ne constitue
pas une validation de son chargement au démarrage.

### QGroundControl sur l'hôte avec Docker

Le service `dev` publie une sortie MAVLink TCP de MAVProxy sur
`127.0.0.1:5761` de l'hôte. Le lanceur lit `AVION_SITL_GCS_OUT`, défini par Compose
à `tcpin:0.0.0.0:5761`, et ajoute cette sortie au démarrage. La liaison TCP `5760`
reste utilisée par MAVProxy pour communiquer avec ArduPlane ; la sortie UDP
`127.0.0.1:14550` reste destinée à Autolander dans le conteneur.

Après cette mise à jour, arrêtez la simulation avec `Ctrl+C`, puis appliquez les
ports et l'environnement au conteneur depuis la racine du dépôt sur l'hôte :

```bash
export COMPOSE_FILE=compose.yaml:compose-full-mission.yaml
docker compose up --force-recreate -d dev
bash scripts/launch-simulation.sh
```

Conservez vos fichiers Compose X11/NVIDIA éventuels dans `COMPOSE_FILE` ; pour Iris,
omettez `compose-full-mission.yaml`. Si le lanceur embarqué dans l'image a aussi changé,
ajoutez `--build`. `restart` seul n'applique pas les nouveaux ports ni les nouvelles
variables d'environnement.

Dans QGroundControl sur le même hôte, ouvrez **Settings → Comm Links → Add New Link** :

- Nom : `SITL Docker`.
- Type : **TCP**.
- Adresse du serveur : `127.0.0.1`.
- Port : `5761`.

Enregistrez, puis sélectionnez la liaison et cliquez sur **Connect**. Le journal
de lancement de MAVProxy doit contenir `--out tcpin:0.0.0.0:5761`, en plus de sa sortie
UDP habituelle. Dans la console MAVProxy, `output` permet de vérifier les sorties.
Depuis l'hôte, `docker compose port dev 5761` doit afficher `127.0.0.1:5761`.

L'adresse `0.0.0.0` fait écouter MAVProxy sur les interfaces du conteneur, ce qui
permet la publication Docker. Côté hôte, le port est limité à la boucle locale.
La sortie est ajoutée automatiquement à chaque lancement ; il n'est pas nécessaire
de saisir `output add` à la main. Cette sortie reste optionnelle : le lanceur ne
l'ajoute que si `AVION_SITL_GCS_OUT` est défini et non vide dans le conteneur.
Voir la [gestion des liaisons QGroundControl](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_view/comm_links.html).

## Démarrer avec quatre terminaux

Ouvrez chaque terminal à la racine du dépôt Autolander, là où se trouve `pyproject.toml`. Les exemples supposent qu'ArduPilot est installé dans `~/ardupilot` et son environnement Python dans `~/venv-ardupilot` ; adaptez ces chemins à votre installation.

### Terminal 1 : ArduPilot SITL

```bash
AUTOLANDER_ROOT="$PWD"
source "$HOME/venv-ardupilot/bin/activate"
cd "$HOME/ardupilot"
sim_vehicle.py -D -v ArduCopter -f JSON \
  --add-param-file="$AUTOLANDER_ROOT/simulation/config/gazebo_iris.parm"
```

Cette commande reprend celle de l'essai. Le message `no config for frame (JSON)` peut apparaître avec cette révision ; le fichier de paramètres est fourni explicitement. SITL attend les échanges avec Gazebo. Attendez le heartbeat dans MAVProxy et laissez ce terminal ouvert. MAVProxy transmet sa sortie à `127.0.0.1:14550`, comme attendu dans le JSON. Réservez ce port à Autolander si vous ajoutez une station sol.

### Terminal 2 : Gazebo

Chargez ROS 2 avec `source /opt/ros/jazzy/setup.zsh` sous Zsh, ou `source /opt/ros/jazzy/setup.bash` sous Bash. Depuis la racine d'Autolander :

```bash
ARDUPILOT_GAZEBO_DIR="$HOME/gz_ws/src/ardupilot_gazebo"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO_DIR/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$PWD/simulation/models:$PWD/simulation/worlds:$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -v4 -r simulation/worlds/runway_iris_faruco.sdf
```

Si vous avez suivi l'installation du wiki dans `~/ardupilot_gazebo`, utilisez `ARDUPILOT_GAZEBO_DIR="$HOME/ardupilot_gazebo"`. Gardez les deux dossiers du scénario en tête de `GZ_SIM_RESOURCE_PATH` : Gazebo doit charger la caméra fournie ici. La simulation doit rester en lecture pour publier les images. Le topic attendu est `/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image`.

### Terminal 3 : pont d'images ROS 2

Chargez ROS 2 dans ce terminal avec le fichier `setup.zsh` ou `setup.bash` correspondant à votre shell, puis lancez :

```bash
ros2 run ros_gz_image image_bridge \
  /world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image
```

Dans un autre terminal où ROS 2 est chargé, vérifiez que le pont publie bien un message `sensor_msgs/msg/Image` :

```bash
ros2 topic list -t
ros2 topic info /world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image --verbose
ros2 topic hz /world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image
```

Arrêtez `ros2 topic hz` avec `Ctrl+C`, mais laissez `image_bridge` fonctionner.

### Terminal 4 : Autolander

Si l'environnement ArduPilot est actif dans ce terminal, quittez-le avec `deactivate` avant d'utiliser Poetry. Chargez ROS 2 avec le fichier `setup.zsh` ou `setup.bash`, puis, depuis la racine du dépôt :

```bash
poetry run precision_landing simulation/config/autolanding_iris_config.json --gz-simulation
```

Le JSON trouve la calibration à partir de son propre dossier. Le journal doit confirmer la connexion MAVLink, `ROS camera ready`, le démarrage du suivi et le serveur WebRTC sur `http://127.0.0.1:8085`. Ouvrez cette adresse et cliquez sur **Start stream**. Vérifiez le renouvellement de l'image, la présence de la cible et les valeurs de pose.

Si l'état reste `NOT_FOUND`, vérifiez que la cible est visible, que `faruco-bridge` est installé,
puis le type `faruco`, le preset `FRACTAL_5L_6`, la taille `2.4384` et la texture chargée par Gazebo.

Pour terminer, arrêtez Autolander avec `Ctrl+C`, puis le pont d'images, SITL et Gazebo dans leurs terminaux.

## Tester l'atterrissage dans SITL

Le lancement d'Autolander ne déclenche pas l'atterrissage. Après avoir vérifié l'image, la détection et MAVLink, configurez ArduCopter dans la console MAVProxy du terminal 1 :

```text
param set PLND_ENABLED 1
param set PLND_TYPE 1
```

Redémarrez SITL si ArduPilot le demande, puis reproduisez la procédure de vol simulé prévue par votre configuration. Par exemple, seulement lorsque SITL est prêt :

```text
mode guided
arm throttle
takeoff 5
mode land
```

MAVProxy ou la station sol restent responsables de l'armement, du décollage, du mode `LAND` et de l'arrêt d'urgence. Autolander transmet la position de la cible ; il ne commande pas ces actions.

## État du scénario conservé

L'essai fourni montrait une connexion MAVLink et la réception des images, avec l'état de détection `NOT_FOUND`. Il ne valide donc pas encore un atterrissage ni la précision des distances.

La calibration copiée est celle utilisée lors de cet essai. Ses paramètres ne correspondent pas à ceux du modèle de caméra : par exemple, `fx` vaut environ 622,94 dans le YAML et 599,86 dans le SDF. De plus, Gazebo signalait que le modèle de distorsion Brown demandé n'était pas pris en charge par le moteur Ogre2. Avant d'utiliser les distances, établissez une calibration correspondant aux images réellement produites par Gazebo. Le guide de simulation du wiki décrit les formats attendus.

Les paramètres SITL locaux sauvegardés dans `~/ardupilot` ne sont pas inclus ; seul le fichier `.parm` passé à la commande est conservé. Si vous avez changé des paramètres dans MAVProxy, conservez aussi ces valeurs pour reproduire cet état.
