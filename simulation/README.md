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

| Fichier | Utilisation |
| --- | --- |
| [worlds/runway_iris_faruco.sdf](worlds/runway_iris_faruco.sdf) | Monde Iris avec une cible FArUco au sol ; son nom interne reste `iris_runway`. |
| [worlds/markers/faruco.png](worlds/markers/faruco.png) | Texture fractale à cinq niveaux, référencée par un chemin relatif. |
| [models/gimbal_small_3d/model.sdf](models/gimbal_small_3d/model.sdf) | Caméra de 640 × 480 pixels, cadence demandée de 30 Hz et réglages optiques de l'essai. |
| [config/gazebo_iris.parm](config/gazebo_iris.parm) | Paramètres du véhicule et de la nacelle pour SITL. |
| [config/autolanding_iris_config.json](config/autolanding_iris_config.json) | Configuration d'Autolander pour le iris. |
| [config/autolanding_vtol_config.json](config/autolanding_vtol_config.json) | Configuration d'Autolander pour le vtol. |
| [calibration/pi_camera_calibration.yaml](calibration/pi_camera_calibration.yaml) | Calibration référencée lors de l'essai, conservée avec ses valeurs d'origine. |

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
(LiDAR de sol à 1 m source) couvrent 1,4 × 1,4 km. Le relief visible et les
collisions suivent les mêmes altitudes. Une surface de contact continue remplace
les triangles sous la piste pour stabiliser le roulement. Les données et la
génération du maillage sont décrites dans [les sources du terrain](models/paradise_field/SOURCES.md).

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

| Items | Phase |
| --- | --- |
| 1–2 | Décollage conventionnel vers l'est et prolongement dans l'axe jusqu'à environ 225 m du départ. |
| 3–12 | Dix waypoints tous les 24° sur un arc à gauche de 114 m de rayon, au nord de la piste. |
| 13–14 | Sortie tangente vers le sud-ouest, alignée sur la DLZ. |
| 15 | `Loiter Unlimited` à 7 m au-dessus de la DLZ (`27.9780703, -82.0250184`), suivi de `QLOITER` de précision puis du posé. |
| 16–19 | Redécollage VTOL automatique à 20 m après le dépôt, transition et retour en avion. |
| 20–23 | Mise en axe à l'ouest, finale et atterrissage conventionnel vers l'est. |

Les points de l'arc de 240° sont espacés d'environ 47 m et directement visibles
dans le plan QGroundControl. Leur rayon d'acceptation de 18 m permet à ArduPilot
d'amorcer le virage vers le point suivant avant de passer sur le point courant.
Le profil Advanced plafonne la commande de gaz au décollage à 70 % pour limiter
l'accélération avant l'entrée dans l'arc.
[Navigation entre waypoints dans ArduPlane](https://ardupilot.org/plane/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-waypoint).

L'item 15 est un stationnaire de mission. `Q_GUIDED_MODE=1` permet à ArduPilot
de freiner et de rejoindre ce point en VTOL. Le compagnon transmet les mesures
FArUco, active l'auxiliaire PrecLoiter et passe en `QLOITER` à l'approche du
stationnaire. Il maintient les gaz au neutre pendant le centrage. Dans MAVProxy
ou QGroundControl, `PLND: PrecLoiter enabled` et `PLND: Target Acquired`
indiquent l'activation et l'acquisition de la cible.

Une fois la cible acquise par ArduPilot et centrée à moins de 0,65 m pendant
deux secondes, le compagnon demande `QLAND`. Le profil Advanced fixe les
vitesses de descente à 0,65 m/s en hauteur et 0,25 m/s en finale, sous 4 m.
Au-dessus de 3 m, le compagnon revient en `QLOITER` si ArduPilot perd le
verrouillage ou si la vision reste muette pendant 1,5 s. Un `QLAND` sélectionné
directement permet aussi d'observer la correction et termine la manœuvre au posé.
[Missions AUTO QuadPlane](https://ardupilot.org/plane/docs/quadplane-auto-mode.html).

Après le posé, l'arrêt et le désarmement sur la DLZ, `avion-vtol` demande le dépôt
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
doit recevoir `PLND: Loaded`. Le fichier [tricopter-vtol.parm](config/tricopter-vtol.parm)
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
[guide d'alignement Lua](https://github.com/cia-ulaval/avion-cargo/wiki/Alignement-du-lacet-QLAND).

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
poetry run precision_landing simulation/config/autolanding_config.json --gz-simulation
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
