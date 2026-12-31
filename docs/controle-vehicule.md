# Contrôle du véhicule au sol

La machine à états reçoit un [VehicleController](../src/payload/application/vehicle_control.py). Elle choisit la manœuvre et décide quand autoriser l’entrée sous l’avion. Le contrôleur lit la position, planifie le chemin, corrige la vitesse et arrête les roues à la fin de chaque opération.

## Utiliser le contrôleur dans un état

```python
from payload.application.vehicle_control import VehicleController
from payload.domain.motion.geometry import Vec2
from shared.contracts.payload_state import PayloadStatus


async def stationner(vehicule: VehicleController) -> PayloadStatus:
    resultat = await vehicule.park(Vec2(-0.74, 0.0))
    if resultat.failure is not None:
        # Conserver resultat.failure.code et resultat.failure.message dans le journal de mission.
        return PayloadStatus.FAULT
    return PayloadStatus.PARKED
```

Les points sont exprimés en mètres dans le repère de l’avion. La cible de cet exemple correspond à la configuration de simulation. Vérifier la géométrie de la zone et de la charge avant de choisir une cible sur une autre installation.

| Appel asynchrone | Condition et résultat |
| --- | --- |
| `move_to(target)` | Déplacement hors du disque d’exclusion vers un point distinct. |
| `approach_gate()` | Approche puis arrêt à la porte. Le véhicule doit conserver une position et un cap suffisamment précis pendant la durée de confirmation. |
| `enter_plane()` | Appeler uniquement après autorisation de l’avion. Consomme l’approche validée, revérifie la pose et attend le contact du verrou. |
| `park(target)` | Après ouverture du verrou, sortie axiale depuis le point de dépose puis déplacement jusqu’à la cible. |
| `stop()` | Interrompt la manœuvre en cours, arrête les roues et invalide toute entrée en attente. Refaire l’approche pour entrer. |

Un appel de déplacement est suspendu jusqu’à son résultat. Pour continuer à traiter les événements, lancer l’appel avec `asyncio.create_task` à l’entrée de l’état, conserver la tâche et consulter son résultat à sa terminaison. À la sortie de l’état, attendre la fin de toute tâche annulée. Un nouvel appel pendant un déplacement retourne `busy` sans arrêter celui en cours.

`MotionResult.success` indique la réussite. En cas d’échec, `failure` donne le code et le message. Par exemple, `position_lost` indique une position inutilisable trop longtemps, `zone_blocked` un mouvement empêché par la limite de zone, et `stop_failed` un arrêt que le contrôleur n’a pas pu confirmer. Après une erreur d’arrêt, vérifier les actionneurs avant toute autre commande.

## Raccorder les capteurs et les roues

Le code qui construit l’application fournit les dépendances. La machine à états n’importe aucun pilote.

```python
from payload.control import open_vehicle_controller
from payload.domain.motion.zone import SafeZone
from payload.infrastructure.configuration import PayloadRuntimeConfiguration


async def lancer(source, contact, machine):
    config = PayloadRuntimeConfiguration.from_file("simulation/config/main_payload_config.json")
    zone = SafeZone.square_from_plane_pose(0, 0, 0, 0.8153)
    async with open_vehicle_controller(config, source, zone, contact=contact) as vehicule:
        await machine(vehicule)
```

- `source` implémente [StateEstimateSource.latest_state()](../src/shared/contracts/payload_planar_state.py). La lecture est synchrone et doit être non bloquante. Elle rend le dernier état publié ou `None`. Le producteur reste responsable de la fusion des capteurs et de leur acquisition.
- Le contrat donne la pose de `payload_chassis_origin` dans `vtol_gravity_aligned_frame`. Utiliser le même repère pour la zone, les cibles et l’autre charge éventuelle. Les temps de publication sont en nanosecondes sur l’horloge monotone du contrôleur. Chaque nouvelle publication avance en séquence et en temps. Relire un état identique ne rafraîchit pas sa date.
- La covariance 6 × 6 suit l’ordre `x, y, vx, vy, yaw, yaw_rate`. Les bornes de biais s’ajoutent à l’incertitude statistique. Les états `poor`, `unknown`, incohérents ou périmés suspendent la marche. La qualité `degraded` limite la translation. Le contrôleur attend une mesure initiale exploitable avant de démarrer.
- `contact()` lit sans bloquer un booléen de fermeture du verrou. Il est indépendant du calcul de position. Un verrou déjà fermé empêche le démarrage. L’ouverture mécanique relève du système de déverrouillage.
- `zone` est une zone de sécurité pour le centre de la charge. La pose de l’avion et la position facultative `other_payload` sont supposées fixes pendant l’intervention. Si elles changent, arrêter le véhicule et recalculer la configuration.
- Les pilotes de roues viennent de la configuration du véhicule. Le contexte gère leur ouverture et leur fermeture. Les valeurs de simulation, notamment la géométrie et les tolérances, restent à valider sur le matériel.

La boucle utilise par défaut un pas de 50 ms. Une mesure vieille de plus de 300 ms est inutilisable. Le délai de maintien en attente est de 2 s. L’arrivée exige notamment une erreur de cap, incertitude comprise, au plus égale à 0,10 rad quand le trajet impose une orientation. Ces paramètres sont réglables avec [FollowerConfig](../src/payload/domain/motion/follower.py). La boucle logicielle ne remplace pas un dispositif matériel d’arrêt en cas de blocage du processus.

## Traiter les commandes de la mission D3K

Pour raccorder directement les demandes de l’avion au véhicule, appeler [run_controlled_payload](../src/payload/composition.py) depuis l’application qui possède la source et le signal de verrou.

```python
from payload.composition import run_controlled_payload


async def mission(config, source, zone, contact, autoriser_entree):
    await run_controlled_payload(
        config, source, zone, contact=contact, approve_entry=autoriser_entree
    )
```

`autoriser_entree(command_id)` est une fonction asynchrone fournie par l’intégrateur. Elle demande l’autorisation après l’arrêt à la porte et retourne `True` pour le seul ordre concerné. Le délai de transfert inclut l’attente à la porte et vaut 45 s par défaut. L’accord doit provenir de la procédure de mission. Le protocole existant ne définit pas de message spécifique à la porte.

[ControlledTransfers](../src/payload/application/controlled_transfers.py) sépare l’accusé de réception du résultat physique. Les résultats sont mémorisés par identifiant pendant la vie du processus. La répétition d’un identifiant avec une autre cible est rejetée. Un redémarrage efface cette mémoire.

| Demande | Réussite | Interruption |
| --- | --- | --- |
| `DockRequest` | `DockingSucceeded` après contact | `DockingAborted` avec le motif |
| `UndockRequest` | `ParkingCompleted` avec la position finale estimée | `ParkingAborted` avec le motif |

Configurer sur le VTOL `mission.dlz_delivery.parking_target_m` avec les trois coordonnées en mètres et `z = 0`. La simulation utilise `[-0.74, 0.0, 0.0]`. Sans cible configurée, le VTOL conserve la valeur historique `[0, 0, 0]`, qui se trouve dans le disque d’exclusion de la géométrie par défaut.

Le lancement classique de la mission simulée conserve ses confirmations temporisées pour les essais du VTOL. Avec `run_controlled_payload`, le contrôleur remplace ces temporisations même quand elles sont présentes dans le fichier JSON. Le lancement classique ne crée aucune source de pose, autorisation ou détection de contact artificielle pour activer le contrôleur.

## Vérifier le fonctionnement

Depuis la racine du dépôt, avec l’environnement Python du projet actif, exécuter les tests du domaine, des interfaces et des commandes.

```bash
PYTHONPATH=src PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -p pytest_asyncio.plugin -q tests/payload
```

Pour vérifier le cycle physique, utiliser Docker et l’image locale `avion-cargo-dev:ubuntu24.04` du projet. Le script utilise le paquet Python `loguru` de `.venv` ou de l’interpréteur défini par `PYTHON`.

```bash
bash scripts/test-payload-motion-gazebo.sh
```

Le [test Gazebo](../tests/payload/integration/test_gazebo_motion.py) utilise le modèle du dépôt, les collisions, les joints et les trois moteurs simulés. Il vérifie le déplacement, l’alignement, les arrêts, l’entrée et le retour au stationnement. Une source de test publie la pose du châssis et une fonction simule le contact près de la prise. Le test ne couvre ni les performances de la fusion, ni la liaison radio, ni le verrou physique.
