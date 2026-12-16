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

**Choix de simulation à valider en T1.** Le Pi prépare la vision selon la distance
à la DLZ, indépendamment du numéro de waypoint. Un survol peut ouvrir la caméra sans
autoriser de guidage, d’atterrissage ou de transfert. Le
[contrat de décision](decisions-intervention.md#préparer-la-vision-par-proximité)
détaille cette séparation et les résultats de quatre trajectoires simulées.

**Convention de l’équipe.** Le stationnaire de mission au-dessus de la DLZ
est réservé au dépôt et à la récupération. Il indique qu’une intervention
est prévue. Le Pi doit encore déterminer laquelle et vérifier si elle a
déjà été traitée. Le [détecteur](decisions-intervention.md#reconnaître-le-stationnaire-de-mission)
reconnaît cette intention sans imposer un numéro de waypoint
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

Le [contrat de décision et d’exécution](decisions-intervention.md) est commun
à tous les profils. Avec `mission.dlz_delivery`, le Pi supervise l’intervention
complète sur la DLZ. En assistance seule, il peut demander la descente et
fournir les mesures de la cible. Le FC garde la responsabilité du redécollage.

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
Le [Pi](../src/vtol/infrastructure/flight/ardupilot.py) demande ensuite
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

## Avancement de la migration côté Pi

- [x] **T5 — Isoler les décisions du Pi pour tous les profils.** Les règles
  de [la DLZ](../src/vtol/application/intervention/policy.py) et de
  [l’assistance](../src/vtol/application/intervention/assistance.py) utilisent
  le même moteur et produisent une action, une transition ou une attente.
  L’[orchestrateur](../src/vtol/application/mission/orchestrator.py) pilote
  le cycle choisi au démarrage. Les adaptateurs interprètent les modes et
  les étapes de mission. Le suivi de la cible et la vidéo partagent une session.
- [ ] **T6 — Fiabiliser les observations MAVLink.** Les horodatages de
  `MISSION_CURRENT` et de `MISSION_ITEM_REACHED` sont séparés. Un test
  reproduit l’item 15 périmé suivi de l’item atteint 14. La lecture du plan
  et la vérification de sa révision sont en place. Il reste à évaluer une
  autre source pour l’acquisition de la cible, qui dépend du texte
  `PLND: Target Acquired` dans l’adaptateur.
- [ ] **T7 — Raccorder le capteur réel et valider la reprise après coupure.**
  Le [journal SQLite du Pi](../src/vtol/infrastructure/persistence/intervention_repository.py)
  conserve l’intervention, l’opération, l’échéance, la commande et le résultat.
  Le [simulateur de la charge](../src/payload/infrastructure/simulated_transfers.py)
  traite les deux sens du transfert et retrouve le résultat associé à une
  demande identique après redémarrage. Les mesures de présence, de verrouillage
  et d’identification proviennent de doubles de test. L’interface physique
  et la vérification du résultat auprès d’une charge réelle restent à réaliser.
- [ ] **T8 — Valider les deux sorties en simulation complète.** Les
  [relectures du cycle](../tests/vtol/application/mission/test_dlz_cycle.py)
  couvrent le dépôt puis la récupération avec un plan renuméroté, la coupure
  du Pi, l’absence de capteur, un changement de plan, les refus du FC et les
  résultats tardifs ou dupliqués. Le banc Gazebo vérifie séparément le dépôt
  confirmé et le délai expiré. Il reste à enchaîner les deux vols sous Gazebo,
  à redémarrer le FC pendant ces essais et à mesurer le délai entre l’ouverture
  de la caméra et la première image exploitable. Reconfirmer avec l’équipe
  l’alimentation du Pi et du FC et la réutilisation du plan QGroundControl.

### Cas reproduit pour T8 — Désarmement à la base non observé

L’ancien état `ReturnHomeState` attendait de voir simultanément le posé et le
désarmement à la base. Si cette observation manquait, le Pi pouvait ignorer
l’approche suivante. Dans le profil DLZ, il revient en veille dès que le FC
confirme le redécollage et la reprise de la navigation. Le journal protège
encore l’intervention terminée.

| Ce que le Pi a vu depuis le dépôt | Décision à la prochaine approche |
| --- | --- |
| Avion posé et désarmé hors de la zone, puis nouvelle approche | Nouvelle intervention |
| Désarmement manqué, décollage initial observé hors de la zone | Nouvelle intervention |
| Pi redémarré, journal conservé et décollage initial observé | Nouvelle intervention |
| Retour immédiat sur la DLZ ou aucune preuve de nouvelle sortie | Aucun second transfert |

**Point ouvert en T1.** Dans le scénario actuel, « hors de la zone » signifie
au-delà du rayon de sortie de la caméra, avec une position récente. Définir
avec l’équipe si le retour doit être attesté dans une zone de base précise.

### Observations pour jeudi après les essais Gazebo

Sur le circuit « Livraison rapide », un premier posé à 1,26 m du centre a
échoué au contrôle de distance de 1 m. La vitesse sol était encore d’environ
0,31 m/s au moment de demander la descente. Le Pi vérifie désormais qu’elle
est inférieure à 0,20 m/s à cet instant, en plus des deux secondes de
stabilisation. **Ce seuil reste à valider sur l’avion.**

Lors du premier essai sans réponse de la charge, le changement de position
du point Home après désarmement a interrompu le transfert. La lecture du
plan distingue maintenant ce point dynamique des étapes exécutées.

Les deux essais avec caméra simulée ont atteint la DLZ et repris la mission.
Le premier a échoué au contrôle du cap pendant le roulage sur la piste de
retour. Le second a réussi. Refaire plusieurs vols pour établir la fréquence
de cet écart avant de conclure sur la fiabilité de l’ensemble.

## Repères dans le dépôt

- Le [contrat de la charge](../src/shared/contracts/payload_state.py) prévoit
  l’état d’arrimage. Le [logiciel de la charge](../src/payload/application/runtime.py)
  renvoie encore `UNKNOWN` aux requêtes d’état physique.
- L’[adaptateur D3K](../src/vtol/infrastructure/d3kble/payload_peer.py)
  accepte l’identifiant enregistré avant l’envoi. La
  [coordination du transfert](../src/vtol/application/mission/transfer.py)
  rapproche réception et résultat en vérifiant la charge, la commande,
  l’opération et l’échéance.
- Le [lecteur de plan](../src/vtol/infrastructure/communication/mavlink/mission_download.py)
  partage la connexion de télémétrie. L’[interpréteur](../src/vtol/application/mission/interpretation.py)
  ne connaît que les étapes du plan. L’[adaptateur ArduPlane](../src/vtol/infrastructure/flight/ardupilot.py)
  traduit les observations et exécute les actions de vol.
- Le [banc Gazebo](https://github.com/cia-ulaval/avion-cargo/wiki/Reference-de-simulation#comparer-les-circuits-advanced)
  conserve les traces de vol et utilise un journal temporaire par essai.
