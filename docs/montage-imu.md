# Monter et vérifier l’IMU de la charge

L’application `payload_manual_trilateration` lit les mesures individuelles de l’accéléromètre, du gyroscope et du magnétomètre de Gazebo ou du BNO085. Elle les corrige avant la fusion avec les distances UWB. Le contrat `StateEstimateSource.latest_state()` continue de fournir un état plan à l’origine du châssis.

## Mesurer la pose du capteur

1. Repérer l’origine `payload_chassis_origin` et les axes du châssis. Mesurer la position du **point sensible de l’IMU** depuis cette origine, en mètres, selon X, Y et Z. La position de la balise UWB est configurée séparément.
2. Repérer le sens des axes des mesures du capteur une fois la carte fixée. Exprimer leur orientation dans le châssis en roulis, tangage et lacet, en radians.
3. Inscrire les deux triplets dans `imu.mount`. Un bloc absent donne une pose nulle. Dans un bloc présent, les deux triplets sont obligatoires.

Voici un exemple pour une carte située 5 cm vers +X, 2 cm vers −Y et 8 cm vers +Z. Son axe X pointe vers +Y du châssis.

```json
{
  "mount": {
    "position_m": [0.05, -0.02, 0.08],
    "rpy_rad": [0.0, 0.0, 1.5707963268]
  }
}
```

Les valeurs nulles dans [l’exemple BNO085](../config/payload.example.json) sont à remplacer par les mesures du montage réel. Pour utiliser le BNO085 avec l’application de trilatération, reprendre son bloc `imu` dans la configuration de cette application et conserver les rubriques `ranging` et `state_estimation`.

En simulation, faire correspondre [la configuration JSON](../simulation/config/payload_manual_trilateration_config.json) aux deux poses `payload_imu` et `payload_magnetometer` du [modèle SDF](../simulation/models/payload/model.sdf), sous le lien `chassis`. Le JSON décrit le montage connu de l’estimateur. Le modèle SDF détermine les mesures produites par Gazebo.

## Vérifier la correction

Depuis la racine du dépôt, avec l’image locale `avion-cargo-dev:ubuntu24.04` et l’environnement Python du projet, lancer le test isolé.

```bash
bash scripts/test-payload-imu-gazebo.sh
```

Le test crée une copie temporaire du modèle et place les deux capteurs à 5 cm de l’axe avec trois angles non nuls. Il fait tourner le châssis sur un pivot à 2 rad/s et lit les mesures via le pont ROS. Vérifier dans la sortie que X vaut environ −0,20 m/s² à l’IMU, puis environ 0 m/s² au centre. La composante Z conserve la gravité. Le test ne requiert ni radio ni carte physique.

Pour les essais de trilatération manuelle, garder le châssis immobile au départ. La référence verticale demande au moins 200 ms de mesures cohérentes, une commande à l’arrêt et un gyroscope quasi immobile. Ensuite, une translation observable par UWB initialise le cap par rapport à l’avion. Le magnétomètre corrige ensuite la dérive. Une interruption du gyroscope supérieure à 100 ms nécessite une nouvelle phase immobile pour retrouver la verticale.

La calibration du BNO085 reste une action explicite dans l’interface D3K, véhicule désarmé et immobilité confirmée. L’estimation de la verticale ne déclenche aucune sauvegarde de calibration.

## Repères et limites

- [La rotation du montage](../src/payload/domain/imu/mount.py) applique la convention [SDFormat](https://sdformat.org/tutorials/specification/specify_pose/) `Rz(yaw) Ry(pitch) Rx(roll)` aux trois vecteurs. Pour l’accélération, elle retire aussi les termes [tangentiel et centripète](https://mechref.engr.illinois.edu/dyn/rkg.html) `α × r + ω × (ω × r)`. La première mesure gyro utilise une accélération angulaire nulle. Les suivantes utilisent deux mesures successives espacées de 0,5 à 100 ms. Une IMU décentrée nécessite un gyroscope récent.
- [La compensation d’inclinaison](../src/payload/domain/imu/tilt.py) se règle avec `state_estimation.ekf.imu.tilt_compensation`. Elle est activée dans la simulation et désactivée en l’absence de la clé. La verticale est propagée par le gyroscope et corrigée à l’arrêt. L’accélération et le champ magnétique sont projetés dans le plan horizontal. Le filtre rejette les vitesses angulaires dépassant 6 rad/s pour ce véhicule.
- [L’ESKF](../src/payload/domain/positioning/range_motion_eskf.py) suit la balise UWB avec une hauteur et un déport horizontal fixes. Le calcul ajoute la contribution de la rotation de la balise avant la prédiction. La publication ramène ensuite position et vitesse au châssis. Sur une pente, la hauteur de la balise peut encore introduire une erreur de position car le modèle de distances reste plan.
- Le BNO085 est horodaté à la lecture sur l’hôte. Les délais de réception affectent surtout la dérivée du gyroscope. Le pilote actuel ne fournit pas ici l’heure de prise de mesure sur le capteur. Il reste à vérifier la précision sur la carte montée.
