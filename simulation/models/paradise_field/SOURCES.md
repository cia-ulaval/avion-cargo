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
  [Plan SAE historique](https://www.saeaerodesign.com/CompResources/2024/8a5bfe8e-8a89-47fd-a67a-1cd828654fc7/SAE-Aero-Design-East---2024-Welcome-Packet.pdf#page=9)
- Le relevé LiDAR de Polk County fournit les retours au-dessus du sol. Les
  bâtiments utilisent les points de classe 6 et des toits à la hauteur
  médiane relevée. Les points hauts sur une grille de 2 m et l’orthophoto
  servent à estimer les positions et hauteurs des arbres. Chaque arbre
  possède un tronc et une couronne texturée à partir d’un échantillon de
  boisé sur l’orthophoto de 2025. Le maillage binaire `canopy.glb` comprend
  leur géométrie et leur texture. Les volumes sont visuels. La physique
  utilise le maillage du sol et la dalle de piste.
  [Nuage EPT public](https://s3-us-west-2.amazonaws.com/usgs-lidar-public/FL_Peninsular_FDEM_Polk_2018/ept.json) · [Rapport de levé USGS](https://rockyweb.usgs.gov/vdelivery/Datasets/Staged/Elevation/metadata/FL_Peninsular_FDEM_2018_D19_DRRA/FL_Peninsular_FDEM_Polk_2018/reports/Polk_County_Report.pdf)
- Le paysage lointain étend la couverture à 4,6 × 4,6 km autour du terrain.
  Il utilise un aperçu de la même prise de vue NAIP à environ 1,2 m par pixel
  et des altitudes USGS échantillonnées tous les 20 m.
  [Seconde tuile de relief](https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1m/Projects/FL_Peninsular_FDEM_2018_D19_DRRA/TIFF/USGS_1M_17_x40y310_FL_Peninsular_FDEM_2018_D19_DRRA.tif)

Les fichiers de carte sont inclus et accessibles hors ligne. Pour les régénérer,
télécharger le GeoTIFF RVB/NIR NAIP indiqué dans `assets.image.href` de la
fiche STAC (l’API Planetary Computer permet de signer cette URL publique) et
le GeoTIFF USGS. Les sources peuvent être découpées autour du terrain en
conservant leur géoréférencement.

```sh
python -m pip install numpy pillow rasterio
python simulation/models/paradise_field/build_terrain.py naip.tif usgs_3dep.tif
```

Pour le paysage lointain, assemblez les deux tuiles de relief `x39y310` et
`x40y310`. L’orthophoto doit couvrir l’emprise `SURROUNDINGS_BOUNDS` dans
le repère local. Une lecture des aperçus du GeoTIFF suffit à cette échelle.

```sh
gdalbuildvrt relief_etendu.vrt x39y310.tif x40y310.tif
python simulation/models/paradise_field/build_terrain.py --surroundings-only naip.tif relief_etendu.vrt
```

Pour les bâtiments et les boisés, exportez les points EPT dans
`([-9131973, -9130353], [3245289, 3246910])` en EPSG:3857. Une résolution EPT
de 1,66 m sélectionne les niveaux utilisés au premier montage. Conservez les
classes LAS et les altitudes en mètres du nuage EPT.
[Options du lecteur EPT de PDAL](https://pdal.org/en/stable/stages/readers.ept.html)

```sh
python -m pip install 'laspy[lazrs]' pyproj scipy 'shapely>=2.1'
python simulation/models/paradise_field/build_surface.py polk_paradise.laz
```
