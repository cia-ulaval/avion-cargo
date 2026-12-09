# Terrain Paradise Field

Le maillage utilise le repère local est–nord–haut de Gazebo. L’origine WGS84 se
trouve à 27,9776487° N et 82,0256148° O, à 39,56 m d’altitude NAVD88. Le
service USGS relève 39,562191 m à cet endroit, sur une grille de 1 m. Le
profil SITL emploie cette altitude comme référence AMSL. [USGS EPQS](https://epqs.nationalmap.gov/v1/json?x=-82.0256148&y=27.9776487&units=Meters&wkid=4326)

- L’orthophoto RVB USDA NAIP du 20 juillet 2025 a une résolution native de
  0,30 m. Le fond de carte de 4 096 × 4 096 pixels couvre un carré de 1,4 km
  centré à 100 m à l’ouest et à 50 m au sud de l’origine. [Tuile source](https://planetarycomputer.microsoft.com/api/stac/v1/collections/naip/items/fl_m_2708208_ne_17_030_20250720) · [Domaine public USDA](https://catalog.data.gov/dataset/national-agriculture-imagery-program-naip-imagery)
- Le modèle de relief de sol nu provient de la tuile lidar USGS 3DEP de 1 m
  `USGS_1M_17_x39y310_FL_Peninsular_FDEM_2018_D19_DRRA.tif`, publiée en
  février 2023 à partir de relevés de 2018 à 2020. Le maillage Gazebo
  échantillonne le DEM tous les 5 m. [Tuile source USGS](https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1m/Projects/FL_Peninsular_FDEM_2018_D19_DRRA/TIFF/USGS_1M_17_x39y310_FL_Peninsular_FDEM_2018_D19_DRRA.tif)
- Les extrémités de la piste asphaltée ont été relevées sur l’orthophoto. Elle
  mesure environ 215 × 15 m et son axe vers l’est suit un cap vrai de
  88,34°. La piste et l’aire du marqueur d’entraînement sont localement
  nivelées à `z=0`, avec une transition progressive vers le DEM. Une dalle
  de collision continue couvre la piste et rejoint le relief au même niveau.
  Les arbres et bâtiments figurent dans la photo. [Plan SAE historique](https://www.saeaerodesign.com/CompResources/2024/8a5bfe8e-8a89-47fd-a67a-1cd828654fc7/SAE-Aero-Design-East---2024-Welcome-Packet.pdf#page=9)

Les fichiers de carte sont inclus et accessibles hors ligne. Pour les régénérer,
télécharger le GeoTIFF RVB/NIR NAIP indiqué dans `assets.image.href` de la
fiche STAC (l’API Planetary Computer permet de signer cette URL publique) et
le GeoTIFF USGS. Les sources peuvent être découpées autour du terrain en
conservant leur géoréférencement.

```sh
python -m pip install numpy pillow rasterio
python simulation/models/paradise_field/build_terrain.py naip.tif usgs_3dep.tif
```
