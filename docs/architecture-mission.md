# Avion Cargo — Dépôt et récupération sur la DLZ

**Discussion d’équipe du jeudi 17 décembre 2026**

L’équipe doit décider comment le Raspberry Pi reconnaît l’opération attendue
sur la zone de livraison (DLZ), puis comment il reprend une intervention après
une coupure sans répéter une commande. Le capteur de présence et de verrouillage
de la charge est prévu, mais son intégration reste à faire.

## Répartition retenue

Le contrôleur de vol (FC) assure le décollage initial, la navigation et le retour
à la base. Le Pi intervient une fois par sortie sur la DLZ. Le premier vol sert
au dépôt, le second à la récupération. Chaque vol se termine par un retour à
la base.

Le Pi transmet les coordonnées de la cible, supervise le centrage en stationnaire
et demande l’atterrissage après stabilisation. Il coordonne ensuite le transfert
dans le délai imparti et organise le redécollage pour rendre la navigation au FC.

### Vision de l’approche au posé

L’équipe connaît les coordonnées GPS approximatives de la DLZ avant le
décollage, y compris en compétition. Pour économiser la batterie, le Pi
ouvre la caméra à l’approche de cette zone.
Dès l’ouverture, il lance la recherche et le suivi de la cible ainsi que la
diffusion vidéo. Il peut ainsi détecter la cible avant le stationnaire.
La diffusion vidéo se limite à la durée d’ouverture de la caméra.

**Proposition pour T1.** Utiliser la distance à la DLZ pour préparer la vision
indépendamment du numéro de waypoint. Un survol peut ouvrir la caméra sans
autoriser de guidage, d’atterrissage ou de transfert. Le
[contrat de décision](decisions-intervention.md#préparer-la-vision-par-proximité)
détaille cette séparation et les résultats de quatre trajectoires simulées.

**Convention de l’équipe.** Le stationnaire de mission au-dessus de la DLZ
est réservé au dépôt et à la récupération. Il indique qu’une intervention
est prévue. Le Pi doit encore déterminer laquelle et vérifier si elle a
déjà été traitée. Le [détecteur proposé](decisions-intervention.md#reconnaître-le-stationnaire-de-mission)
permettrait de reconnaître cette intention sans imposer un numéro de waypoint
aux états.

En stationnaire de précision (*precision loiter*), le FC utilise les coordonnées
de la cible transmises par le Pi pour recentrer l’avion. Le Pi attend la
stabilisation avant de demander l’atterrissage et maintient le suivi pendant
la descente.

**Dès que le posé est confirmé**, le Pi cesse d’envoyer les coordonnées,
arrête le suivi et la diffusion vidéo, puis ferme la caméra, même si l’avion
est encore armé. La caméra reste fermée pendant le transfert, le redécollage
et le retour à la base.

### Identité d’une intervention

Le FC gère la mission, le Pi suit chaque intervention sur la DLZ et la charge
exécute le transfert. Le Pi attribue un `intervention_id` à chaque nouvelle
intervention reconnue. Il conserve cet identifiant à travers les changements
de mode et les redémarrages. Une fois que le Pi a choisi entre le dépôt et
la récupération, il conserve ce choix pour toute l’intervention.

**Le retour en veille du Pi ne suffit pas à autoriser un nouveau transfert.**
Le Pi conserve la dernière intervention terminée pour distinguer les cas suivants.

| Situation après un dépôt confirmé lors de l’intervention A | Décision du Pi |
| --- | --- |
| L’avion se repose aussitôt sur la DLZ | Conserver le résultat de A. Le logement vide ne déclenche aucune récupération. |
| Une nouvelle sortie est établie et une nouvelle approche DLZ est reconnue | Créer B et déterminer l’opération à partir des observations de cette approche. |
| Le Pi a manqué tout le trajet entre les deux approches | Si les observations restent ambiguës, conserver A et suspendre toute nouvelle commande de transfert. |

Un `command_id` identifie la commande adressée à la charge. Il permet de
rattacher une confirmation tardive à la bonne intervention. La charge indique
d’abord si elle accepte ou refuse la commande. Si elle l’accepte, le résultat
du transfert reste à confirmer.

### Décision retenue — Les états produisent des décisions (option B)

Chaque état reçoit des observations métier et choisit entre attendre, demander
une action ou changer d’état. Le Pi conserve la décision de lancer la descente
après stabilisation. L’orchestrateur délègue l’exécution à un service qui
connaît le FC. La vision continue de transmettre les mesures de la cible
pendant que le Pi attend la confirmation de la descente et du posé.

Le [contrat de décision et d’exécution](decisions-intervention.md) précise les
interfaces proposées, le traitement des réponses et les cas à tester avant
de raccorder ce modèle au logiciel de vol.

## Décisions à prendre jeudi

- [ ] **T1 — Préciser la délégation entre le FC et le Pi.** Définir les conditions
  de début et de fin d’une intervention. Décider quelles observations suffisent
  à établir une nouvelle sortie si le Pi a manqué le désarmement à la base,
  et comment lever le doute si tout le passage à la base lui a échappé.
  Comparer la reconnaissance du stationnaire de mission sur la DLZ avec
  une demande explicite du FC. Décider séparément s’il faut étudier le
  [centrage visuel en AUTO](#centrage-visuel-en-auto).
  Valider les critères d’ouverture de la caméra selon la disposition
  du terrain, l’incertitude de position et le délai de
  démarrage de la vision. Évaluer les risques et les essais nécessaires
  avant toute modification d’ArduPilot. Un `QLAND` manuel peut
  bénéficier de la vision sans déclencher de transfert ni de redécollage.
- [ ] **T2 — Définir ce que mesure le capteur d’arrimage.** Confirmer comment le Pi
  distinguera une charge présente et verrouillée, une charge présente mais
  déverrouillée, un logement vide et une mesure indisponible. Prévoir la lecture
  de ces informations même si la liaison D3K est interrompue.
- [ ] **T3 — Valider le choix automatique de l’opération.** Examiner la règle
  proposée ci-dessous et décider comment traiter les contradictions. Éviter
  d’imposer une sélection manuelle à chaque sortie. Si l’équipe doit indiquer
  l’opération, prévoir une interface pour la saisir et la vérifier avant le vol.
- [ ] **T4 — Décider du comportement à l’expiration du délai.** Confirmer le point
  de départ du chronomètre (actuellement le posé confirmé) et la valeur de
  45 s utilisée en simulation. Si le transfert est confirmé plus tôt, le Pi
  peut préparer la reprise immédiatement. Distinguer un refus, une absence
  de réponse et un transfert encore en cours. Préciser les conditions de
  reprise pour chaque cas. Un délai expiré ne prouve pas la réussite du transfert.

| Observations concordantes au début d’une intervention | Opération proposée |
| --- | --- |
| Charge attendue présente et verrouillée à bord | Dépôt |
| Logement confirmé vide et charge attendue identifiée sur la DLZ | Récupération |
| État physique inconnu, charge mal verrouillée ou informations contradictoires | Opération indéterminée, sans commande de transfert automatique |

Une perte de liaison D3K ne suffit pas à conclure que le logement est vide.
Le numéro du vol, le numéro d’un waypoint et le redémarrage du Pi ne suffisent
pas à déterminer l’opération.

### Centrage visuel en AUTO

**Décision attendue jeudi 17 décembre.** L’équipe souhaite-t-elle étudier en
simulation le centrage sur la cible pendant le `Loiter Unlimited` en `AUTO`,
avant toute modification d’ArduPilot destinée au vol ?

**Fonctionnement actuel.** La commande de mission
[`MAV_CMD_NAV_LOITER_UNLIM`](https://ardupilot.org/plane/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-nav-loiter-unlim)
donne au FC une position et une altitude à rejoindre. Elle suspend la progression
vers l’étape suivante. Avec [`Q_GUIDED_MODE=1`](../simulation/config/gazebo_advanced.parm),
le QuadPlane effectue cette attente en [stationnaire VTOL en AUTO](https://ardupilot.org/plane/docs/quadplane-auto-mode.html#hovering-in-a-mission).
Le [Pi](../src/vtol/application/mission/states/vtol_land.py) demande ensuite
`QLOITER` avec `PrecLoiter` pour le centrage visuel. Il demande `QLAND`
une fois la cible acquise et l’avion stabilisé.

**Piste à évaluer.** Conserver le point de mission et permettre au FC
d’utiliser les mesures de la caméra pour se recentrer en restant en `AUTO`.
Le Pi continuerait à publier la cible et à décider quand demander `QLAND`.
Pendant le centrage, cela pourrait lui éviter de demander et surveiller la
transition vers `QLOITER` et de maintenir les gaz au neutre. L’usage de
`QLOITER` au sol pour le redécollage reste une question distincte.

**Vérifications avant décision technique.** L’[applet officielle de précision](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Scripting/applets/plane_precland.lua)
applique la correction en `QLOITER` avec `PrecLoiter`, en `QLAND` ou en
descente d’atterrissage VTOL. Vérifier l’applet et le contrôleur de position
de la [révision du projet](../simulation/versions/ardupilot.version) pour
déterminer si une adaptation Lua suffirait. Comparer sous Gazebo le temps de
centrage, l’écart à la cible et le comportement en cas de perte de cible ou
de reprise manuelle. Conserver la séquence actuelle pour la première
implémentation côté Pi.

## Travaux à répartir

- [ ] **T5 — Isoler les décisions du Pi.** Garder le moteur de machine à états.
  Séparer l’observation du vol et la détection d’une approche. Confier à
  `InterventionManager` la décision de créer ou reprendre une intervention,
  ou d’attendre des informations supplémentaires. La machine à états exécute
  le cycle `Standby → PrecisionLanding → PayloadTransfer → MissionResumption → Standby`.
  Faire produire une décision à chaque état et confier les appels aux services
  à l’exécuteur. Dissocier la fréquence de publication des mesures de celle
  de la machine à états. Sortir de l’état de transfert les commandes de reprise
  et les hypothèses sur l’ordre des waypoints. Prévoir le remplacement du
  détecteur sans réécrire le cycle.
- [ ] **T6 — Fiabiliser les observations MAVLink.** Horodater séparément
  `MISSION_CURRENT` et `MISSION_ITEM_REACHED`. Ajouter le test où l’item 15,
  déjà périmé, redevient valide à tort à la réception de l’item atteint 14.
  Examiner aussi la dépendance au texte exact de `STATUSTEXT` pour
  confirmer l’acquisition de la cible.
- [ ] **T7 — Intégrer les deux sens du transfert et la reprise après coupure.**
  Raccorder le capteur et les états D3K au choix de l’opération. Avant l’envoi,
  enregistrer sur le Pi les identifiants de l’intervention, de la charge et de
  la commande, l’opération et son échéance. SQLite est une option pour ce
  journal. Conserver le résultat dès qu’il est connu. Après une coupure,
  vérifier le résultat de la commande en attente. Côté charge, reconnaître
  une commande déjà traitée même après redémarrage et restituer son résultat
  sans répéter l’action.
- [ ] **T8 — Valider les deux sorties en simulation.** Reconfirmer si le Pi et le
  FC restent alimentés et si le plan QGroundControl est réutilisé. Tester
  aussi les variantes avec redémarrage du Pi ou du FC, plan compatible
  renuméroté, perte D3K, capteur indisponible, confirmation tardive ou
  dupliquée et interruption pendant le transfert. Rejouer les trois scénarios
  du tableau après un dépôt confirmé. Vérifier qu’il y a au plus un transfert
  par intervention et qu’un atterrissage manuel reste indépendant. Mesurer
  le délai entre la demande d’ouverture et la première image exploitable.
  Vérifier l’arrêt de la vision au posé, même si le désarmement est retardé.

### Cas reproduit pour T8 — Désarmement à la base non observé

Après un dépôt simulé, rejouer le retour à la base puis une deuxième approche
sur la DLZ avec le même plan. L’essai sur `MissionOrchestrator` utilise un FC et
un service de vision simulés. Il vérifie le démarrage de la vision à la deuxième
approche, sans tester la récupération physique.

| Entre les deux sorties | État à la deuxième approche | Démarrages de la vision sur cette approche |
| --- | --- | --- |
| Pi actif, posé et désarmement observés ensemble | `vtol_land` | 1 |
| Pi actif, télémétrie absente pendant le désarmement | `return_home` | 0 |
| Même interruption, orchestrateur redémarré avant la deuxième sortie | `vtol_land` | 1 |

[ReturnHomeState](../src/vtol/application/mission/states/return_home.py) attend
une observation récente de l’avion à la fois posé et désarmé pour revenir en
veille. Si elle manque, la deuxième approche est ignorée.

**Proposition à discuter en T1.** Rendre le Pi disponible dès que le redécollage
et la reprise de la navigation par le FC sont confirmés. Continuer à observer le
retour à la base pour le suivi du vol. Vérifier séparément qu’une nouvelle
approche correspond à une nouvelle intervention avant d’autoriser un transfert.

## Repères dans le dépôt

- Le [contrat de la charge](../src/shared/contracts/payload_state.py) prévoit
  l’état d’arrimage. Le [logiciel de la charge](../src/payload/application/runtime.py)
  renvoie encore `UNKNOWN` et simule uniquement la confirmation de dépôt.
- L’[adaptateur D3K](../src/vtol/infrastructure/d3kble/payload_peer.py) crée
  aujourd’hui un `command_id` à chaque appel de `request_undock` ou
  `request_dock`. La couche applicative devra lui fournir l’identifiant
  enregistré avant l’envoi.
- Le [transfert actuel](../src/vtol/application/mission/states/payload_transfer.py)
  gère aussi la reprise de mission. L’[approche de précision](../src/vtol/application/mission/states/vtol_land.py)
  combine la vision et les changements de mode.
- L’[adaptateur MAVLink](../src/vtol/infrastructure/communication/mavlink/drone_mavlink_base.py)
  alimente le [contexte de mission](../src/vtol/application/mission/context.py).
  Le [banc Gazebo](../simulation/README.md#comparer-les-circuits-advanced)
  permet déjà de comparer les scénarios de dépôt confirmé et sans réponse.
