# Comment le Pi décide et exécute une action

L’[architecture de mission](architecture-mission.md) retient l’option B pour
tous les profils. Au démarrage, [la composition](../src/vtol/composition.py)
choisit le cycle à fournir à `MissionOrchestrator` via `build_mission_orchestrator`. Les deux cycles utilisent
le même moteur d’états, les mêmes contrats de décision et la même gestion
de la caméra.

| Configuration | Cycle | Responsabilités du Pi |
| --- | --- | --- |
| Sans `mission.dlz_delivery` | [AssistanceCycle](../src/vtol/application/mission/assistance_cycle.py) | Observer la sortie, demander la descente après un stationnaire continu ou assister un atterrissage déjà engagé. |
| Avec `mission.dlz_delivery` | [InterventionCycle](../src/vtol/application/mission/intervention_cycle.py) | Préparer la vision à proximité, superviser le centrage et la descente, coordonner le transfert et la reprise. |

## Qui fait quoi

| Composant | Responsabilité |
| --- | --- |
| Observateur du vol | Fournir des mesures horodatées, leur validité et les faits observés. Distinguer une cible vue par la caméra d’une cible acquise par le FC. |
| `InterventionManager` | Identifier l’intervention en cours et les actions autorisées. Conserver le choix du dépôt ou de la récupération. |
| État actif | Appliquer les règles du Pi, notamment la durée de stabilisation. Produire une décision à partir des observations et de la mémoire de l’intervention. |
| `MissionOrchestrator` | Capturer une observation par étape, sérialiser les appels au cycle, signaler la progression et fermer le cycle à l’arrêt. |
| Cycle du profil | Piloter la session de vision, transmettre chaque demande à l’exécuteur et intégrer son résultat à la prochaine observation. |
| Service de vision | Gérer la caméra, le suivi et la diffusion vidéo pendant une même session. Publier les mesures valides lorsque le guidage est autorisé. |
| Exécuteur et adaptateurs | Revérifier les préconditions au moment de l’envoi, appeler le service concerné et signaler le résultat. L’adaptateur ArduPilot connaît les modes, les waypoints et les messages MAVLink. |

## Assistance à l’atterrissage

L’[adaptateur ArduPlane](../src/vtol/infrastructure/flight/assistance.py)
traduit la télémétrie en [observations d’assistance](../src/vtol/application/intervention/assistance.py).
Le numéro d’étape configuré pour `AUTO` reste dans l’adaptateur. Il faut que
l’étape soit actuelle, la configuration multicoptère confirmée et l’information
de vol récente. Une entrée directe en `QLAND` permet aussi d’assister la descente.

Après un stationnaire continu en `QLOITER`, le Pi vérifie les conditions
à l’étape suivante. Il peut alors demander une seule fois l’atterrissage.
Le délai de confirmation commence à la demande. Si le changement de mode
du FC empêche l’envoi, le Pi attend un nouveau stationnaire complet avant
de redemander la descente. Seule la télémétrie confirme la descente.

La vision démarre après une nouvelle vérification de la descente et publie
à chaque étape du cycle. Le posé confirmé ou la sortie de la phase de descente
ferme la session. Les phases suivantes observent le FC jusqu’au retour à la
base. Le port d’assistance ne fournit aucune commande de transfert ou de
redécollage.

## Contrat de décision

Le diagramme détaille l’intervention sur la DLZ.

```mermaid
flowchart LR
    FC[Contrôleur de vol] -->|Télémétrie et plan| A[Adaptateur ArduPlane]
    A -->|Observation| O[InterventionCycle]
    V[VisionSession] -->|Mesure horodatée| O
    O -->|Observation et retour d’action| M[Machine à états]
    M -->|Décision| O
    O -->|Ouverture et autorisation de publier| V
    V -->|Mesures fraîches| FC
    O -->|Action| E[ActionExecutor]
    E -->|Vol| A
    A -->|Commande contrôlée| FC
    E -->|Transfert| P[TransferService]
    P -->|Commande identifiée| D[Charge D3K]
    O --> I[InterventionManager]
    I -->|Port de persistance| J[(SQLite)]
```

Les [contrats](../src/vtol/application/intervention/contracts.py) distinguent
les faits observés, la demande envoyée et le changement de phase. Les
[règles](../src/vtol/application/intervention/policy.py) prennent l’heure
de l’observation comme référence. Elles se testent sans caméra, FC ou liaison
D3K. Le champ `Decision.effect` contient au plus une action ou une transition.

| Effet | Responsabilité |
| --- | --- |
| `None` | Attendre une nouvelle observation. |
| `Action.REQUEST_PRECISION_HOVER` | Demander le centrage ou retrouver la cible. |
| `Action.REQUEST_LANDING` | Demander la descente après stabilisation. |
| `Action.START_TRANSFER` | Réserver durablement la commande puis demander le dépôt ou la récupération. |
| `Action.RESUME_MISSION` | Lancer la reprise supervisée jusqu’au retour à la navigation du FC. |
| `Transition(phase)` | Changer d’état sans envoyer de nouvelle commande. |

`vision_required` indique si la session de vision doit rester active après
la décision. Le cycle ouvre ou ferme la session uniquement lorsque
ce besoin change. Plusieurs décisions consécutives avec `True` gardent la
même caméra ouverte, y compris pendant son initialisation.

L’[exécuteur](../src/vtol/application/mission/executor.py) attribue un identifiant
local aux actions de vol. L’identifiant de transfert est aussi transmis à la
charge. Une demande bloquée avant émission peut être réévaluée au prochain
cycle. Une commande envoyée reste en attente de confirmation par télémétrie.
Une réponse négative adressée au Pi pendant cette attente interrompt le cycle.
Le FC ne renvoie pas l’identifiant local du Pi. L’association des refus repose
sur le destinataire, la famille de commandes et l’horodatage.

Le [moteur partagé](../src/shared/application/state_machine.py) appelle
`exec()`, puis `next()`, avant de rendre la main au cycle du profil.
L’état conserve la décision calculée par `exec()`. Sa méthode `next()`
applique la transition éventuelle sans réévaluer les règles.
Le cycle traite l’action éventuelle. L’[orchestrateur](../src/vtol/application/mission/orchestrator.py)
renvoie `MissionProgress` à chaque appel de `step()`. Les méthodes `start()` et `stop()` des
états restent limitées à leur mémoire locale.

## Préparer la vision par proximité

Le détecteur d’approche utilise les coordonnées approximatives de la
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
fournit les coordonnées dans `mission.dlz_delivery`. La caméra s’ouvre à
`vision_entry_m` (30 m) et se ferme au-delà de `vision_exit_m` (40 m) lors
d’un survol. Le paramètre `precision_loiter_radius_m` concerne le
passage en stationnaire de précision.

### Relecture de quatre trajectoires Gazebo

La relecture de quatre [traces de simulation](https://github.com/cia-ulaval/avion-cargo/wiki/Reference-de-simulation#comparer-les-circuits-advanced)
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
[profils Advanced](https://github.com/cia-ulaval/avion-cargo/wiki/Reference-de-simulation#mission-advanced-avec-arrêt-sur-la-dlz),
le FC rejoint un `Loiter Unlimited` en `AUTO`. C’est ensuite le
[Pi qui demande le stationnaire de précision](../src/vtol/infrastructure/flight/ardupilot.py).
Attendre `QLOITER` pour reconnaître l’intervention créerait une dépendance
circulaire. Le Pi utilise aussi ce mode [au sol avant le redécollage](../src/vtol/infrastructure/flight/departure.py).

**Hypothèse à valider en T1.** L’adaptateur identifie dans le plan actif le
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
ou avec deux correspondances restent indéterminées. Le profil DLZ lit le plan actif,
avec une tolérance de 5 m en simulation et un redécollage VTOL immédiatement
après le stationnaire. Il ignore `precision_landing_item_seq`. Le lecteur
revérifie le contenu toutes les 15 s et le périme après 35 s. Quand le FC
ne fournit pas d’identifiant de mission, une modification de même longueur
peut donc échapper au Pi entre deux lectures. Les coordonnées de l’item
Home généré par ArduPlane sont exclues de l’empreinte car elles peuvent
changer au désarmement.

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

[MissionPrecisionLanding](../src/vtol/application/autolanding/mission_landing.py)
lance le suivi et la vidéo ensemble. [VisionSession](../src/vtol/application/mission/vision.py)
pilote la publication à la cadence configurée de la caméra. Chaque mesure
conserve son heure de capture. L’autorisation expire après 0,4 s sans nouvelle
observation du superviseur. Le banc avec position synthétique utilise son
horloge de simulation pour piloter les appels.

## Exemple à rejouer en test

| Observation | `vision_required` | `effect` | Demandes d’atterrissage cumulées |
| --- | --- | --- | --- |
| Proximité détectée en veille, caméra encore fermée | `True` | `None` | 0 |
| Caméra ouverte, cible recherchée avant le stationnaire | `True` | `None` | 0 |
| Stationnaire de mission sur la DLZ reconnu, intervention autorisée | `True` | `Transition(Phase.PRECISION_LANDING)` | 0 |
| Avion en position, stationnaire de précision à demander | `True` | `Action.REQUEST_PRECISION_HOVER` | 0 |
| Demande de stationnaire en cours | `True` | `None` | 0 |
| Cible détectée, acquisition par le FC inconnue | `True` | `None` | 0 |
| Acquisition confirmée, stabilisation encore trop courte | `True` | `None` | 0 |
| Stationnaire confirmé, critères de stabilisation satisfaits | `True` | `Action.REQUEST_LANDING` | 1 |
| Même observation, demande en cours | `True` | `None` | 1 |
| Demande acceptée, descente encore non observée | `True` | `None` | 1 |
| Descente observée | `True` | `None` | 1 |
| Posé confirmé pour cette intervention, avion encore armé | `False` | `Transition(Phase.PAYLOAD_TRANSFER)` | 1 |

L’entrée dans `PayloadTransfer` ouvre la vérification des conditions du
transfert. Elle ne commande aucune action sur la charge.

## Cas de non-régression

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
