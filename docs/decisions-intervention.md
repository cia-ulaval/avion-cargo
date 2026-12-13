# Comment le Pi décide et exécute une action

L’[architecture de mission](architecture-mission.md) retient l’option B.
Les interfaces ci-dessous sont proposées pour T5. Le logiciel de vol actuel
appelle encore les services depuis les états.

## Qui fait quoi

| Composant | Responsabilité |
| --- | --- |
| Observateur du vol | Fournir des mesures horodatées, leur validité et les faits observés. Distinguer une cible vue par la caméra d’une cible acquise par le FC. |
| `InterventionManager` | Identifier l’intervention en cours et les actions autorisées. Conserver le choix du dépôt ou de la récupération. |
| État actif | Appliquer les règles du Pi, notamment la durée de stabilisation. Produire une décision à partir des observations et de la mémoire de l’intervention. |
| `MissionOrchestrator` | Superviser la session de vision. Enregistrer chaque demande ponctuelle, la confier une seule fois à l’exécuteur et intégrer son résultat à la prochaine observation. |
| Service de vision | Gérer la caméra, le suivi et la diffusion vidéo pendant une même session. Publier les nouvelles mesures valides au rythme des détections lorsque le guidage est autorisé. |
| Exécuteur et adaptateurs | Revérifier les préconditions au moment de l’envoi, appeler le service concerné et signaler le résultat. L’adaptateur ArduPilot connaît les modes, les waypoints et les messages MAVLink. |

## Contrat proposé

Pour une même observation et une même mémoire, l’état produit la même décision.
L’observation inclut l’heure de capture, les autorisations, les mesures utiles
et le suivi des demandes. Les états peuvent ainsi être testés avec une horloge
simulée, sans caméra, FC ou liaison D3K.

Cet extrait couvre la demande de stationnaire de précision puis d’atterrissage.

```python
from dataclasses import dataclass
from enum import Enum, auto
from typing import Protocol
from uuid import UUID

from vtol.application.mission.decisions import MissionProgress


class Phase(Enum):
    STANDBY = auto()
    PRECISION_LANDING = auto()
    PAYLOAD_TRANSFER = auto()
    MISSION_RESUMPTION = auto()


@dataclass(frozen=True, slots=True)
class RequestPrecisionHover:
    pass


@dataclass(frozen=True, slots=True)
class RequestLanding:
    pass


Action = RequestPrecisionHover | RequestLanding


@dataclass(frozen=True, slots=True)
class Transition:
    target: Phase


@dataclass(frozen=True, slots=True, kw_only=True)
class Decision:
    progress: MissionProgress
    vision_required: bool
    effect: Action | Transition | None = None


class DispatchStatus(Enum):
    NOT_SENT = auto()
    SENT = auto()
    UNKNOWN = auto()


class ActionExecutor(Protocol):
    async def submit(
        self, intervention_id: UUID, action_id: UUID, action: Action
    ) -> DispatchStatus: ...
```

`vision_required` indique si la session de vision doit rester active après
la décision. L’orchestrateur ouvre ou ferme la session uniquement lorsque
ce besoin change. Plusieurs décisions consécutives avec `True` gardent la
même caméra ouverte, y compris pendant son initialisation.

`effect` décrit la décision ponctuelle. Avec `None`, l’état attend. Avec
`RequestPrecisionHover()` ou `RequestLanding()`, il reste actif et demande
une action. Avec `Transition(...)`, il change d’état. Les demandes de
transfert et de reprise de mission étendront le type `Action`.

Le retour de `submit()` décrit l’envoi. L’acceptation ou le refus éventuel
du FC et le mouvement observé arrivent séparément. L’orchestrateur continue
de traiter les observations pendant l’exécution d’une demande.

Le [moteur partagé](../src/shared/application/state_machine.py) appelle
`exec()`, puis `next()`, avant de rendre la main à
[l’orchestrateur](../src/vtol/application/mission/orchestrator.py).
L’état conserve la décision calculée par `exec()`. Sa méthode `next()` lit
uniquement la transition éventuelle et retourne sinon l’état courant.
L’orchestrateur traite l’action éventuelle et conserve `MissionProgress`
comme résultat public de `step()`. Les méthodes `start()` et `stop()` des
états restent limitées à leur mémoire locale.

## Préparer la vision par proximité

Le détecteur d’approche proposé utilise les coordonnées approximatives de la
DLZ connues avant le vol et les positions récentes de l’avion. Quand il signale
la proximité de la zone, l’état `STANDBY` peut produire `vision_required=True`
et `effect=None`. Le Pi peut ainsi chercher la cible avant que l’intervention
soit autorisée.
La distance seule ne crée aucune intervention et n’autorise aucune commande.

- En vol, une entrée dans le rayon d’ouverture prépare la vision. Une position
  absente ou périmée ne peut pas déclencher cette ouverture.
- Si l’avion ne fait que passer, un rayon de sortie plus grand évite de
  fermer et rouvrir la caméra à chaque franchissement du premier seuil.
- Une fois le guidage engagé, la session suit le cycle de l’atterrissage.
  Le posé confirmé ferme la session même au centre de la DLZ. La proximité
  ne peut pas la rouvrir pendant le transfert ou le redécollage.

La [configuration de simulation](../simulation/config/main_vtol_config.json)
fournit déjà les coordonnées dans `mission.dlz_delivery`. Lors de la migration,
séparer la position de la zone du numéro de waypoint et conserver des rayons
propres à la caméra. Le paramètre `precision_loiter_radius_m` concerne le
passage en stationnaire de précision.

### Relecture de quatre trajectoires Gazebo

La relecture de quatre [traces de simulation](../simulation/README.md#comparer-les-circuits-advanced)
locales estime combien de fois la caméra aurait été ouverte entre l’envol et
le premier posé sur la DLZ, en utilisant uniquement la distance.
La distance horizontale est calculée dans le repère de la piste à partir
des fichiers `trajectoire_*.csv` et du centre de la DLZ à (60 m, 45 m).
Le début du centrage provient de `sections.csv`. Chaque paire indique le
rayon d’ouverture puis le rayon de sortie.

| Profil | Ouvertures à 50/50 m | À 30/30 m | À 30/40 m | Avance sur le début du centrage à 30/40 m |
| --- | ---: | ---: | ---: | ---: |
| Référence | 2 | 1 | 1 | 13,23 s |
| Retour compact | 2 | 1 | 1 | 13,27 s |
| Circuit VTOL bas | 2 | 2 | 1 | 17,26 s |
| Livraison rapide | 2 | 2 | 1 | 24,25 s |

Les quatre trajectoires passent à environ 45 m de la DLZ pendant le décollage.
Sur les deux derniers profils, l’avion entre dans le rayon de 30 m, en ressort
brièvement puis y entre à nouveau pendant la même approche.
Ces seuils servent à comparer des hypothèses sur la géométrie simulée. Leur
choix sur le terrain reste ouvert. Il faut notamment mesurer le délai jusqu’à
la première image exploitable et rejouer les essais avec des erreurs de position.

## Reconnaître le stationnaire de mission

Le stationnaire prévu sur la DLZ est réservé à une intervention. Dans les
[profils Advanced](../simulation/README.md#mission-advanced-avec-arrêt-sur-la-dlz),
le FC rejoint un `Loiter Unlimited` en `AUTO`. C’est ensuite le
[Pi qui demande le stationnaire de précision](../src/vtol/application/mission/states/vtol_land.py).
Attendre `QLOITER` pour reconnaître l’intervention créerait une dépendance
circulaire. Le Pi utilise aussi ce mode [au sol avant le redécollage](../src/vtol/application/mission/states/payload_transfer.py).

**Proposition pour T1.** L’adaptateur identifie dans le plan actif le
stationnaire associé à la DLZ. Il indique au Pi si le FC exécute cette étape
en vol au-dessus de la zone, à partir d’observations récentes et cohérentes.
Si le plan change, l’association doit être vérifiée de nouveau. Si elle est
ambiguë, le détecteur suspend la demande automatique.

`InterventionManager` vérifie ensuite l’historique et l’autorisation d’agir.
Un retour au stationnaire après une perte de cible reste rattaché à la même
intervention. Une future demande explicite du FC pourrait remplacer la
détection par le plan sans changer les états.

**Vérification hors ligne.** Les quatre plans Advanced du dépôt contiennent
chacun un seul `Loiter Unlimited` aux coordonnées configurées de la DLZ.
Après insertion d’un waypoint en mémoire, la recherche par type et par
position retrouve l’item 16 au lieu du 15. Les variantes sans correspondance
ou avec deux correspondances restent indéterminées. Le logiciel actuel
utilise encore `precision_landing_item_seq`. La lecture du plan actif et la
tolérance de position sur le terrain restent à valider.

## Une session de vision par approche

1. **Approche reconnue.** Le Pi demande l’ouverture de la caméra. Dès qu’elle
   est ouverte, la recherche de la cible et la diffusion vidéo démarrent
   ensemble. La première détection peut donc précéder le stationnaire.
2. **Guidage de précision.** Dès que le guidage est autorisé, le service publie
   chaque nouvelle mesure valide de la session en cours. Le FC peut ainsi
   acquérir la cible et recentrer l’avion en *precision loiter*. Le Pi vérifie
   l’acquisition et la stabilisation avant de demander l’atterrissage.
3. **Descente.** Le suivi, la diffusion et la publication se poursuivent
   pendant la demande d’atterrissage et la descente. Si la cible disparaît,
   la recherche continue sans retransmettre la dernière position connue.
4. **Posé confirmé.** La décision passe à `vision_required=False`, même si
   l’avion reste armé. L’orchestrateur bloque immédiatement les nouveaux
   envois, arrête le suivi et la diffusion, puis libère la caméra. Une image
   encore en traitement ne doit pas déclencher d’envoi après cet arrêt.

Aujourd’hui, [MissionPrecisionLanding](../src/vtol/application/autolanding/mission_landing.py)
lance déjà le suivi et la vidéo ensemble. La publication dépend encore des
appels à `step()` de l’état d’atterrissage. La migration doit permettre au
service de publier entre deux décisions du Pi, tout en conservant un seul
lecteur de télémétrie et une seule publication par mesure.

## Exemple à rejouer en test

| Observation | `vision_required` | `effect` | Demandes d’atterrissage cumulées |
| --- | --- | --- | --- |
| Proximité détectée en veille, caméra encore fermée | `True` | `None` | 0 |
| Caméra ouverte, cible recherchée avant le stationnaire | `True` | `None` | 0 |
| Stationnaire de mission sur la DLZ reconnu, intervention autorisée | `True` | `Transition(Phase.PRECISION_LANDING)` | 0 |
| Avion en position, stationnaire de précision à demander | `True` | `RequestPrecisionHover()` | 0 |
| Demande de stationnaire en cours | `True` | `None` | 0 |
| Cible détectée, acquisition par le FC inconnue | `True` | `None` | 0 |
| Acquisition confirmée, stabilisation encore trop courte | `True` | `None` | 0 |
| Stationnaire confirmé, critères de stabilisation satisfaits | `True` | `RequestLanding()` | 1 |
| Même observation, demande en cours | `True` | `None` | 1 |
| Demande acceptée, descente encore non observée | `True` | `None` | 1 |
| Descente observée | `True` | `None` | 1 |
| Posé confirmé pour cette intervention, avion encore armé | `False` | `Transition(Phase.PAYLOAD_TRANSFER)` | 1 |

L’entrée dans `PayloadTransfer` ouvre la vérification des conditions du
transfert. Elle ne commande aucune action sur la charge.

## Cas à couvrir avant la migration

- **Survol de la DLZ.** Rejouer un passage sans autorisation d’intervention,
  des positions périmées et un redécollage depuis la zone. Vérifier l’absence
  de commande et de réouverture après le posé.
- **Session de vision.** Vérifier une seule ouverture par approche, le suivi
  dès la première image, l’absence de vidéo hors session et l’arrêt des
  publications au posé. Interrompre aussi une approche pendant l’ouverture
  et vérifier que la caméra est libérée avant la prochaine session.
- **Perte d’autorisation.** Si le pilote reprend la main entre la décision et
  l’envoi, l’exécuteur signale que la demande n’a pas été envoyée. Un atterrissage
  manuel peut conserver l’aide visuelle sans ouvrir de transfert automatique.
- **Demande en attente.** L’orchestrateur associe chaque demande à l’intervention
  et lui attribue un identifiant avant l’envoi. Il publie immédiatement son état
  en attente afin que les cycles suivants ne répètent pas la demande.
- **Refus ou résultat inconnu.** Distinguer un refus explicite d’une perte de
  réponse. Réévaluer la situation à partir de nouvelles observations avant
  toute nouvelle tentative. La politique de départ après expiration du délai
  de transfert reste à décider en T4.
- **Réponse tardive.** Un résultat de l’intervention A ne fait pas avancer B.
  Pour le transfert, conserver le `command_id` avec l’intervention conformément
  à T7. Pour le FC, l’identifiant local sert au suivi côté Pi. Vérifier
  séparément l’effet observé et sa fraîcheur.
