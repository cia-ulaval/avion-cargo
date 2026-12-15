# Lancer une simulation de vol

Exécutez les blocs **Bash sur l’hôte**, à la racine du dépôt. Les blocs
**MAVProxy** se saisissent ligne par ligne dans la console du véhicule simulé.
Les commandes de vol et les paramètres de ce guide sont réservés à SITL.

| Essai | Valeur de `SCENARIO` | Après la préparation de Docker |
| --- | --- | --- |
| [Circuit avion à Paradise Field](#circuit-avion) | `compose-full-mission.yaml` | Décollage, tour de piste et atterrissage en avion |
| [Advanced à Paradise Field](#circuits-advanced) | `compose-full-mission.yaml` | Référence, Retour compact, Circuit VTOL bas ou Livraison rapide |
| [Dépôt, récupération ou absence de réponse](#variantes-du-transfert) | `compose-full-mission.yaml` | Choisir l’opération avant de lancer un circuit Advanced |
| [QuadPlane sur marqueur](#quadplane-sur-marqueur) | `compose-autolander-vtol.yaml` | Décollage vertical, centrage et descente commandée dans MAVProxy |
| [Assistance du Pi](#assistance-du-pi) | `compose-full-mission.yaml` | Demande de `QLAND` après 5 s de stationnaire |
| [Iris sur marqueur](#iris-sur-marqueur) | `compose-autolander-iris.yaml` | Montée à 5 m et atterrissage ArduCopter |
| [Vols automatiques et chronométrage](#essais-automatiques) | `compose-full-mission.yaml` | Lancer le banc ou pytest directement dans `dev` |
| [Charge au sol](#charge-au-sol) | `compose-payload-manual.yaml` | Piloter la maquette dans la fenêtre Tauri |
| [Diagnostic D3K](#diagnostic-d3k) | `compose-d3k-simple.yaml` | Suivre les trois nœuds simulés dans le journal |

Pour un premier vol complet sans saisie dans MAVProxy, préparez Docker avec
la sélection ci-dessous puis lancez [Livraison rapide](#chronométrer-les-circuits-advanced).
Pour suivre le vol dans la fenêtre Gazebo, utilisez le [lanceur interactif](#lancement-interactif).

## Préparer Docker

Sur un poste Linux avec Docker Compose, Git LFS et `xauth`, ouvrez un terminal
dans la session graphique X11 ou XWayland. Au premier clonage, récupérez les
textures et maillages avec `git lfs pull`. Le terrain est livré prêt à charger.
L’image fournit ArduPilot, Gazebo et ROS 2. Le conteneur installe les
dépendances Python au démarrage.

Choisissez **un** fichier du tableau pour `SCENARIO`. Gardez le même terminal
pour la suite. Le fichier de base monte aussi le fichier Xauthority de l’hôte.
Pour tester la récupération ou l’assistance seule, créez d’abord le
[profil local](#profil-local-du-compagnon), puis décommentez la ligne correspondante.

```bash
SCENARIO=compose-full-mission.yaml
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
bash scripts/prepare-x11.sh
export COMPOSE_FILE="compose.yaml:$SCENARIO:compose-x11-auth.yaml"
# Sur un portable NVIDIA PRIME configuré pour Docker, décommenter la ligne suivante
# export COMPOSE_FILE="$COMPOSE_FILE:compose-nvidia-prime.yaml"
# Profil local du compagnon sur Paradise Field
# export COMPOSE_FILE="$COMPOSE_FILE:simulation/.cache/compagnon.yaml"
docker compose config --quiet
docker compose up --build -d dev
docker compose logs -f dev
```

Attendez **`Development container ready.`**, puis quittez la lecture des
journaux avec `Ctrl+C`. Le conteneur reste actif. Si `dev` est déjà prêt avec
le bon scénario, passez directement au lancement. Pour une carte NVIDIA dédiée,
la surcharge disponible est `compose-nvidia.yaml`.

### Profil local du compagnon

Cette étape est facultative. Pour changer d’opération ou tester l’assistance
seule en conservant les fichiers versionnés, utilisez `compose-full-mission.yaml`.
Depuis la racine, créez une copie locale une seule fois. Son dossier conserve
le chemin relatif vers la calibration.

```bash
mkdir -p simulation/.cache
test -f simulation/.cache/compagnon.json || cp simulation/config/main_vtol_config.json simulation/.cache/compagnon.json
cat > simulation/.cache/compagnon.yaml <<'YAML'
services:
  dev:
    environment:
      AVION_VTOL_CONFIG: /workspace/avion-cargo/simulation/.cache/compagnon.json
YAML
```

Modifiez `simulation/.cache/compagnon.json` selon l’essai, puis revenez à
[la préparation](#préparer-docker). Avec `compagnon.yaml` dans `COMPOSE_FILE`,
le lanceur relit la copie à chaque démarrage. Le banc automatique lit
toujours le JSON versionné.

## Lancement interactif

```bash
bash scripts/launch-simulation.sh
```

Le lanceur lit la configuration **du conteneur en cours**. Il ouvre Gazebo et
affiche le dossier des journaux. Pour un vol, il démarre aussi le pont d’images
ROS 2 et garde SITL avec MAVProxy au premier plan. Pour les deux essais au sol,
passez directement à la section correspondante.

1. Vérifiez que le temps avance dans Gazebo et que MAVProxy reçoit le heartbeat.
   Attendez le GPS et l’initialisation de l’EKF avant d’armer.
2. Pour ArduPlane, attendez `PLND: Loaded` et `QYAW: loaded` avant de charger
   les paramètres Lua. [Diagnostic des applets](README.md#démarrer-le-scénario-tricopter).
3. Suivez le scénario choisi ci-dessous. QGroundControl est facultatif.
   Utilisez la [liaison TCP locale sur le port 5761](README.md#qgroundcontrol-sur-lhôte-avec-docker)
   pour suivre la mission.

Pour consulter les journaux pendant un vol Paradise, ouvrez un deuxième terminal
à la racine. Remplacez `HORODATAGE` par le nom affiché par le lanceur.

```bash
tail -f logs/simulation/HORODATAGE/avion-vtol.log logs/simulation/HORODATAGE/avion-payload.log
```

Les deux scénarios sur marqueur utilisent `avion-autolander.log`. Ouvrez
[la vidéo](http://127.0.0.1:8085) et cliquez sur **Start stream**. À Paradise,
le compagnon active la vidéo à l’approche de la zone de livraison (DLZ) et
la coupe au posé. Elle peut donc être indisponible au départ.

## Paradise Field

Avec `compose-full-mission.yaml`, `avion-vtol` joue le rôle du compagnon et
`avion-payload` celui de la charge. Le lancement place l’avion sur la piste.
**Il reste à charger le plan et à le démarrer.** Choisissez le circuit avion
ou l’un des quatre circuits Advanced, puis passez au [départ commun](#départ-commun).

### Circuit avion

Dans **MAVProxy**, avion au sol et désarmé, chargez les deux fichiers dans
cet ordre, puis le plan de vol.

```text
param load /workspace/avion-cargo/simulation/config/gazebo_vtol.parm
param load /workspace/avion-cargo/simulation/config/gazebo_fixed_wing_landing.parm
wp load /workspace/avion-cargo/simulation/missions/paradise_fixed_wing.waypoints
```

Passez au [départ commun](#départ-commun). Le circuit reste en `AUTO` jusqu’au
`NAV_LAND` de l’item 8. Vérifiez le toucher sur la piste, l’arrêt complet et le
désarmement. Ce plan ne prévoit aucun arrêt sur la DLZ.

> **Limite observée au roulage.** Lors des deux essais du 14 décembre 2026,
> l’avion a fait demi-tour après le toucher. Le [test du circuit avion](#décollages-isolés-et-circuit-avion)
> a signalé `Lost runway heading during rollout`. Il exige un écart de cap
> inférieur à 20° et un déport latéral inférieur à 6 m jusqu’à l’arrêt.
> Pour examiner le roulage, ouvrez les échantillons de phase `rollout` dans
> le fichier `trace.json` du répertoire `tmp_path` indiqué par pytest.

### Circuits Advanced

Dans **MAVProxy**, avion au sol et désarmé, chargez la base des quatre
profils. Attendez la fin de chaque chargement avant de passer au suivant.

```text
param load /workspace/avion-cargo/simulation/config/gazebo_vtol.parm
param load /workspace/avion-cargo/simulation/config/gazebo_fixed_wing_landing.parm
param load /workspace/avion-cargo/simulation/config/gazebo_advanced.parm
param set QYAW_ENABLE 1
```

Exécutez ensuite **un seul** des quatre blocs. Le complément et les waypoints
doivent appartenir au même profil. La [comparaison des circuits](README.md#comparer-les-circuits-advanced-chronométrés)
détaille les trajectoires et les paramètres.

**Référence** (`reference`) utilise directement la base.

```text
wp load /workspace/avion-cargo/simulation/missions/paradise_advanced.waypoints
```

**Retour compact** (`retour-compact`) raccourcit le retour sur piste.

```text
param load /workspace/avion-cargo/simulation/config/gazebo_advanced_retour_compact.parm
wp load /workspace/avion-cargo/simulation/missions/paradise_advanced_retour_compact.waypoints
```

**Circuit VTOL bas** (`vtol-bas`) réduit l’arc aller et la hauteur de redécollage.

```text
param load /workspace/avion-cargo/simulation/config/gazebo_advanced_vtol_bas.parm
wp load /workspace/avion-cargo/simulation/missions/paradise_advanced_circuit_compact_vtol_bas.waypoints
```

**Livraison rapide** (`livraison-rapide`) utilise notamment un redécollage à 10 m.

```text
param load /workspace/avion-cargo/simulation/config/gazebo_advanced_livraison_rapide.parm
wp load /workspace/avion-cargo/simulation/missions/paradise_advanced_livraison_rapide.waypoints
```

### Départ commun

Dans **MAVProxy**, attendez la confirmation du transfert du plan, puis tapez
`wp list`. Pour Advanced, vérifiez le `Loiter Unlimited` à l’item 15 et le
décollage VTOL à l’item 16. Le dernier item est le 23 pour Référence, le
27 pour les trois autres profils. Pour le circuit avion, le dernier est le 8.

```text
rc 1 1500
rc 2 1500
rc 3 1000
rc 4 1500
mode FBWA
wp set 1
arm throttle
```

Une fois l’armement confirmé, lancez le vol avec **`mode AUTO`**. Si le
contrôleur refuse l’armement, consultez le message `PreArm` dans MAVProxy.

Pour **Advanced**, laissez le compagnon commander le passage en `QLOITER`,
le centrage, la descente en `QLAND` et le redécollage. Suivez ces repères.

| Phase | Vérification |
| --- | --- |
| Approche de la DLZ | La vidéo s’ouvre à moins de 30 m. À l’item 15, cherchez `DLZ intervention authorized.` dans `avion-vtol.log`. |
| Centrage et descente | MAVProxy affiche `PLND: PrecLoiter enabled` et `PLND: Target Acquired`. Le compagnon signale `Target stable. Requesting landing.` |
| Posé | `Touchdown confirmed.` apparaît et la vidéo s’arrête. Le transfert attend le désarmement. |
| Reprise | Après confirmation ou expiration du délai, l’avion redécolle à l’item 16. Vérifiez `Departure confirmed. Navigation returned to FC.` |
| Retour | L’avion se pose en mode avion, roule sur la piste, s’immobilise et se désarme. |

### Variantes du transfert

Le [profil du compagnon](config/main_vtol_config.json) fixe
`mission.dlz_delivery.simulated_operation` au démarrage. Utilisez le
[profil local](#profil-local-du-compagnon) dès la première sortie pour
enchaîner dépôt et récupération. La maquette reste garée près du marqueur
pendant le transfert simulé.

- **Dépôt** — gardez `deposit`. Le [profil de la charge](config/main_payload_config.json)
  prévoit `ParkingCompleted` après 10 s. Vérifiez `Transfer confirmed.` côté compagnon.
- **Récupération** — après le retour à la base, arrêtez le lanceur, remplacez
  `deposit` par `recovery` dans la copie et relancez le scénario depuis la piste.
  Rechargez le plan et repartez de l’item 1. Attendez `DockingSucceeded` dans
  `avion-payload.log`. Remettez `deposit` dans la copie pour un nouveau dépôt.
- **Sans réponse** — utilisez [le banc avec `--deposit timeout`](#essais-automatiques).
  En interactif, [démarrez les processus séparément](README.md#rejouer-un-dépôt-ou-une-récupération)
  en laissant `avion-payload` arrêté.
  La reprise est attendue après 45 s à partir du posé confirmé. Le résultat
  du transfert reste `TIMED_OUT`.
- **Opération inconnue** — la valeur `unknown` suspend le transfert et le
  départ automatiques. Elle sert à tester l’absence de décision.

Entre les deux sorties, conservez `data/interventions.sqlite3` et
`data/simulated-transfers.sqlite3`. Le compagnon doit observer une nouvelle
sortie hors de la DLZ pour ouvrir une nouvelle intervention. Le dépôt suivi
d’une récupération est couvert par [les tests du cycle](../tests/vtol/application/mission/test_dlz_cycle.py).
La [validation complète dans Gazebo](../docs/architecture-mission.md#avancement-de-la-migration-côté-pi)
reste à faire pour cet enchaînement.

## QuadPlane sur marqueur

Avec `compose-autolander-vtol.yaml`, la piste place le marqueur sous
l’avion. `avion-autolander` lance `precision_landing` et transmet les mesures
`LANDING_TARGET`. **Vous commandez la descente** dans MAVProxy.

1. Après le chargement des applets, préparez le décollage dans **MAVProxy**.

   ```text
   param load /workspace/avion-cargo/simulation/config/gazebo_vtol.parm
   param set QYAW_ENABLE 1
   rc 1 1500
   rc 2 1500
   rc 3 1000
   rc 4 1500
   mode QHOVER
   arm throttle
   ```

2. Une fois armé, tapez `rc 3 1700`. Vers 6 m, ramenez les gaz au neutre
   avec `rc 3 1500`. Vérifiez que la cible est visible et que l’altitude
   se stabilise sous le plafond de précision `PLND_ALT_MAX` de 8 m.
3. Pour tester le centrage avant la descente, tapez `mode QLOITER` puis
   `rc 7 1900`. Attendez `PLND: PrecLoiter enabled` et
   `PLND: Target Acquired`. Surveillez le déplacement vers le centre.
4. Tapez `mode QLAND`. Après le contact et la confirmation du posé,
   tapez `rc 3 1000`, puis `disarm` si l’avion est encore armé.

## Assistance du Pi

Pour tester le [profil d’assistance](../README.md#assistance-à-latterrissage-par-défaut),
retirez l’objet `mission.dlz_delivery` du [profil local](#profil-local-du-compagnon)
en gardant un JSON valide. Démarrez `compose-full-mission.yaml` avec la surcharge,
puis le [lanceur](#lancement-interactif). Aucun plan de vol n’est nécessaire.

Sur la piste de Paradise, reprenez les commandes d’armement du
[QuadPlane](#quadplane-sur-marqueur), puis `rc 3 1700` pour monter et
`rc 3 1500` pour stabiliser l’altitude. Tapez `mode QLOITER` et restez
5 s en stationnaire. Le Pi doit demander `QLAND`. La caméra s’ouvre une fois
la descente confirmée. Cet essai vérifie le changement de mode, car le marqueur
est au nord de la piste, hors du champ au décollage. Après le posé, ramenez
les gaz à `rc 3 1000` et vérifiez le désarmement.

## Iris sur marqueur

Avec `compose-autolander-iris.yaml`, ArduCopter et la [configuration Iris](config/autolanding_iris_config.json)
utilisent la piste FArUco. Dans **MAVProxy**, activez la réception des mesures.

```text
param set PLND_ENABLED 1
param set PLND_TYPE 1
```

Si un redémarrage est demandé, arrêtez puis relancez le lanceur dans le
même conteneur. Vérifiez les valeurs avec `param show PLND_*`. Une fois
le GPS et l’EKF prêts, tapez `mode GUIDED`, puis `arm throttle`.
Attendez l’armement avant de taper `takeoff 5`. À 5 m, observez le marqueur
dans la vidéo, puis tapez `mode LAND`. Vérifiez le posé et le désarmement.
Un atterrissage en `LAND` sans acquisition de la cible valide uniquement la
descente. Consultez les [limites de calibration de l’essai Iris](README.md#état-du-scénario-conservé).

Pour reproduire Iris hors Docker, suivez la [procédure à quatre terminaux](README.md#démarrer-avec-quatre-terminaux).
Pour l’ancien monde [Iris ArUco](worlds/runway_iris_aruco.sdf), changez le SDF
du terminal 2 et utilisez au terminal 4 une copie du JSON Iris dans le même
dossier. Remplacez uniquement `vision.targeted_marker` par les valeurs du
marqueur ArUco hors marge blanche.

```json
{"type": "aruco", "id": 29, "aruco_dictionary": 16, "length": 0.8}
```

## Essais automatiques

Une fois `dev` prêt, exécutez sur **l’hôte** la commande correspondant à
l’essai. Laissez `launch-simulation.sh` arrêté. Le banc et les tests lancent
leurs propres processus, chargent les fichiers et pilotent l’avion sans
MAVProxy interactif. Exécutez les essais en série.

### Chronométrer les circuits Advanced

Le banc simule la réponse de la charge. Gardez `simulated_operation` à
`deposit`. Chaque ligne ci-dessous est une commande indépendante.

```bash
# Vérifier les quatre couples plan et paramètres, sans décoller
docker compose exec -T dev bash simulation/benchmark_gazebo_missions.sh --all -n 1 --dry-run

# Un aller-retour avec détection FArUco et confirmation simulée du dépôt
docker compose exec -T dev bash simulation/benchmark_gazebo_missions.sh livraison-rapide -n 1 --guidance camera --deposit confirmed

# Reprise sans réponse de la charge, position de la cible calculée sans caméra
docker compose exec -T dev bash simulation/benchmark_gazebo_missions.sh reference -n 1 --guidance pose --deposit timeout

# Comparer les quatre circuits une fois chacun avec la caméra
docker compose exec -T dev bash simulation/benchmark_gazebo_missions.sh --all -n 1
```

Remplacez le nom par `reference`, `retour-compact`, `vtol-bas` ou
`livraison-rapide` pour isoler un circuit. Chaque campagne écrit sous
`logs/paradise-advanced-chrono/`. Ouvrez `essais.csv` pour le verdict et
`synthese.png` pour les mesures. Le code de sortie 0 exige que tous les vols
soient validés et mesurés. [Options, critères et relecture des résultats](README.md#lire-les-résultats).

### Décollages isolés et circuit avion

Exemple pour les deux décollages à Paradise Field avec Gazebo et ArduPlane.
Le test VTOL monte au-dessus de 10 m en `QHOVER`, contrôle le télémètre, puis
se pose en `QLAND`. Le test avion vérifie le décollage en `TAKEOFF` et le
maintien en vol. Il s’arrête avant le retour.

```bash
docker compose exec -T -e GAZEBO_SITL_TESTS=1 dev bash -c \
  'source /opt/ros/jazzy/setup.bash && .venv/bin/python -m pytest -v tests/vtol/integration/test_gazebo_takeoff.py -k takeoff_without_overturning'
```

Adaptez l’expression qui suit `-k` pour exécuter un autre cas.
Supprimez `-k takeoff_without_overturning` pour exécuter les sept cas.

| Expression pytest | Cas exécuté |
| --- | --- |
| `"takeoff_without_overturning and not fixed-wing"` | Décollage vertical et posé |
| `"takeoff_without_overturning and fixed-wing"` | Décollage avion |
| `fixed_wing_runway_landing` | Circuit avion complet jusqu’à l’arrêt |
| `"advanced and confirmed"` ou `"advanced and timeout"` | Circuit Advanced de référence avec guidage par position simulée |
| `geolocation` | Origine de Paradise, cap, vent et instruments |
| `servos` | Suivi des consignes de direction et de gouvernes |

Le test sélectionne EGL NVIDIA quand le périphérique et son pilote sont
disponibles dans le conteneur. Sinon, il utilise le rendu logiciel.
Consultez le [test détaillé avec trace](README.md#exécuter-directement-le-test-gazebo-et-analyser-une-trace)
pour examiner un vol.

### Lacet en QLAND sans Gazebo

Ces deux essais lancent ArduPlane SITL avec les applets Lua et des mesures
de cible simulées. Vérifiez que `failsafes` et `descent_profile` affichent
tous deux `PASSED`.

```bash
docker compose exec -T -e ARDUPILOT_SITL_ROOT=/home/dev/ardupilot dev \
  .venv/bin/python -m pytest -v tests/vtol/integration/test_qland_yaw_sitl.py
```

## Essais au sol

### Charge au sol

Avec `compose-payload-manual.yaml`, le [lancement interactif](#lancement-interactif)
démarre Gazebo, la charge et l’interface Tauri. Le premier démarrage installe
les dépendances et compile l’interface.

1. Dans **Manual control**, gardez `/tmp/manual-controller-node`, le pair
   `18` et le débit `460800`. Cliquez sur **Connect**.
2. Attendez **Payload BLE linked** et la confirmation du désarmement.
   Cliquez sur **ARM MOTORS** et attendez la confirmation.
3. Maintenez **W/A/S/D** pour déplacer la maquette et **Q/E** pour pivoter.
   Vérifiez le mouvement dans Gazebo. Terminez avec **STOP / RELEASE**,
   **DISARM**, puis **Disconnect**.

### Diagnostic D3K

Avec `compose-d3k-simple.yaml`, faites le [lancement interactif](#lancement-interactif)
puis ouvrez `avion-d3k-diagnostics.log` dans le dossier affiché.
Vérifiez l’état `ready` des nœuds `a`, `b`, `c`, les liaisons BLE et les
mesures de distance UWB. Les pairs attendus sont définis dans la
[configuration D3K](config/d3k_diagnostics_config.json).

## Arrêter et préparer le vol suivant

- **Fin de session interactive** — dans le terminal du lanceur, utilisez
  `Ctrl+C` et attendez `Logs saved in:`. Le conteneur reste disponible.
  Pour l’arrêter, utilisez `docker compose stop dev`.
- **Même scénario** — relancez `bash scripts/launch-simulation.sh`.
  SITL mémorise des paramètres. Rechargez les fichiers dans l’ordre indiqué
  et vérifiez le plan avec `wp list` avant chaque départ sur mission.
- **Autre scénario** — reprenez [la préparation](#préparer-docker) avec la
  nouvelle valeur de `SCENARIO`. Un simple `docker compose restart` garde
  les anciennes variables. Pour vérifier le monde et les processus actifs,
  utilisez `docker compose exec dev printenv AVION_WORLD AVION_SIM_SERVICES`.
- **Échec au lancement** — si un processus quitte, les autres peuvent continuer.
  Consultez son fichier `avion-*.log` dans `logs/simulation/`, puis arrêtez
  le lanceur avant de réessayer. En cas de refus X11, relancez
  `bash scripts/prepare-x11.sh` dans la session graphique courante.
