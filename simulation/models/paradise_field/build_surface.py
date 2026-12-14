"""Build the Paradise Field buildings and canopy from the USGS LiDAR points."""

import argparse
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import laspy
import numpy as np
from build_terrain import (
    DLZ_EAST_M,
    DLZ_NORTH_M,
    GRID_STEP_M,
    LOCAL_CRS,
    ORIGIN_ELEVATION_M,
    RUNWAY_BOUNDS,
    TERRAIN_BOUNDS,
)
from forest_mesh import Tree, locate_crowns, write_forest
from PIL import Image
from pyproj import Transformer
from rasterio.features import geometry_mask, shapes
from rasterio.transform import from_origin
from scipy import ndimage
from shapely import constrained_delaunay_triangles
from shapely.geometry import shape
from shapely.geometry.polygon import orient

MESH_DIR = Path(__file__).resolve().parent / "meshes"
SURFACE_STEP_M = 2


def read_ground():
    west, south, east, north = TERRAIN_BOUNDS
    rows = (north - south) // GRID_STEP_M + 1
    columns = (east - west) // GRID_STEP_M + 1
    with (MESH_DIR / "paradise_field.obj").open(encoding="ascii") as mesh:
        return np.array([float(line.split()[3]) for line in mesh if line.startswith("v ")]).reshape(rows, columns)


def ground_height(ground, east, north):
    west, _, _, north_bound = TERRAIN_BOUNDS
    return ndimage.map_coordinates(
        ground,
        [(north_bound - north) / GRID_STEP_M, (east - west) / GRID_STEP_M],
        order=1,
        mode="nearest",
    )


def sample_surfaces(sources, ground):
    west, south, east, north = TERRAIN_BOUNDS
    shape = ((north - south) // SURFACE_STEP_M, (east - west) // SURFACE_STEP_M)
    buildings = np.zeros(shape, dtype=np.float32)
    canopy = np.zeros_like(buildings)
    ground_residuals = []
    for source in sources:
        with laspy.open(source) as cloud:
            crs = cloud.header.parse_crs()
            if crs is None:
                raise ValueError(f"{source} has no horizontal CRS")
            project = Transformer.from_crs(crs, LOCAL_CRS.to_wkt(), always_xy=True)
            for points in cloud.chunk_iterator(500_000):
                x, y = project.transform(np.asarray(points.x), np.asarray(points.y))
                inside = (west <= x) & (x < east) & (south < y) & (y <= north)
                inside &= ~np.asarray(points.withheld, dtype=bool)
                x, y = x[inside], y[inside]
                classification = np.asarray(points.classification)[inside]
                row = ((north - y) / SURFACE_STEP_M).astype(int)
                column = ((x - west) / SURFACE_STEP_M).astype(int)
                height = np.asarray(points.z)[inside] - ORIGIN_ELEVATION_M - ground_height(ground, x, y)
                ground_residuals.extend(height[classification == 2][::32])

                # Retain measured tops and discard isolated high returns above local structures.
                for surface, classes in ((buildings, (6,)), (canopy, (1, 3, 4, 5))):
                    valid = np.isin(classification, classes) & (height >= 2) & (height <= 40)
                    np.maximum.at(surface, (row[valid], column[valid]), height[valid])
    if ground_residuals:
        print(f"Median LiDAR ground residual against the terrain: {np.median(ground_residuals):+.2f} m")
    return buildings, canopy


def nearest_sample(values, valid):
    indices = ndimage.distance_transform_edt(~valid, return_distances=False, return_indices=True)
    return values[tuple(indices)]


def make_mask(heights, clear, *, minimum_height, minimum_cells):
    measured = heights >= minimum_height
    closed = (measured | ndimage.binary_closing(measured)) & ~clear
    labels, _ = ndimage.label(closed, structure=np.ones((3, 3), dtype=bool))
    return (labels > 0) & (np.bincount(labels.ravel())[labels] >= minimum_cells)


def filter_canopy(heights):
    # Class 1 includes historical aircraft and other temporary objects. Require
    # the canopy to agree with woodland visible in the newer orthophoto.
    with Image.open(MESH_DIR / "orthophoto.jpg") as photo:
        rgb = np.asarray(photo.resize(heights.shape[::-1], Image.Resampling.BOX), dtype=np.float32)
    red, green, blue = np.moveaxis(rgb, -1, 0)
    luma = rgb @ np.array([0.2126, 0.7152, 0.0722])
    foliage = (luma < 115) & (green >= red - 4) & (green >= blue - 4)
    near_foliage = ndimage.uniform_filter(foliage.astype(np.float32), size=5) >= 0.3
    return np.where(foliage | ((heights >= 6) & near_foliage), heights, 0)


def write_buildings(path, heights, cells, ground):
    if not cells.any():
        raise ValueError("The point cloud has no classified building footprints in the terrain bounds")
    west, south, east, north = TERRAIN_BOUNDS
    step = SURFACE_STEP_M
    transform = from_origin(west, north, step, step)
    vertex_count = texture_count = 0
    normal_count = 1
    roof_faces, wall_faces, roof_heights = [], [], []
    with path.open("w", encoding="ascii", newline="\n") as mesh:
        mesh.write("# USGS 3DEP FL_Peninsular_FDEM_Polk_2018, classified building footprints in ENU\n")
        mesh.write(f"mtllib paradise_field.mtl\no {path.stem}\nvn 0 0 1\n")
        for outline, _ in shapes(cells.astype(np.uint8), mask=cells, transform=transform):
            raw = shape(outline)
            left, bottom, right, top = raw.bounds
            row = int((north - top) / step)
            column = int((left - west) / step)
            local_shape = (round((top - bottom) / step), round((right - left) / step))
            inside = geometry_mask([outline], local_shape, from_origin(left, top, step, step), invert=True)
            local_heights = heights[row : row + local_shape[0], column : column + local_shape[1]]
            measured = local_heights[inside & (local_heights > 0)]
            if not measured.size:
                continue
            height = float(np.median(measured))
            roof_heights.append(height)
            polygon = orient(raw.simplify(0.8 * step, preserve_topology=True))
            rings = [list(ring.coords)[:-1] for ring in (polygon.exterior, *polygon.interiors)]
            points = list(dict.fromkeys(point for ring in rings for point in ring))
            ids = {point: i + 1 for i, point in enumerate(points)}
            px, py = np.array(points).T
            bases = ground_height(ground, px, py)
            roof = float(np.median(bases)) + height
            for x, y in points:
                mesh.write(f"v {x:.2f} {y:.2f} {roof:.3f}\n")
            for (x, y), z in zip(points, bases):
                mesh.write(f"v {x:.2f} {y:.2f} {z - 0.15:.3f}\n")
            for x, y in points:
                mesh.write(f"vt {(x - west) / (east - west):.7f} {(y - south) / (north - south):.7f}\n")

            for triangle in constrained_delaunay_triangles(polygon).geoms:
                indices = [ids[point] for point in list(orient(triangle).exterior.coords)[:-1]]
                roof_faces.append(" ".join(f"{vertex_count + idx}/{texture_count + idx}/1" for idx in indices))
            for ring in rings:
                for start, end in zip(ring, ring[1:] + ring[:1]):
                    dx, dy = end[0] - start[0], end[1] - start[1]
                    length = math.hypot(dx, dy)
                    normal_count += 1
                    mesh.write(f"vn {dy / length:.6f} {-dx / length:.6f} 0\n")
                    a, b = vertex_count + ids[start], vertex_count + ids[end]
                    c, d = a + len(points), b + len(points)
                    wall_faces.append(f"{a}//{normal_count} {c}//{normal_count} {d}//{normal_count}")
                    wall_faces.append(f"{a}//{normal_count} {d}//{normal_count} {b}//{normal_count}")
            vertex_count += 2 * len(points)
            texture_count += len(points)

        mesh.write("usemtl orthophoto\ns off\n")
        mesh.writelines(f"f {face}\n" for face in roof_faces)
        mesh.write("usemtl building_walls\n")
        mesh.writelines(f"f {face}\n" for face in wall_faces)
    print(f"{path.name}: {len(roof_heights):,} roof footprints, up to {max(roof_heights):.1f} m above terrain")


def write_canopy(path, heights, crowns, clear, ground):
    if not crowns.any():
        raise ValueError("The point cloud has no canopy in the terrain bounds")
    heights = nearest_sample(heights, (heights > 0) & crowns) * crowns
    locations = list(locate_crowns(heights, crowns, clear, SURFACE_STEP_M))
    if not locations:
        raise ValueError("No crowns fit the woodland outside the cleared areas")
    rows, columns, tree_heights, radii = np.asarray(locations).T
    west, _, _, north = TERRAIN_BOUNDS
    east = west + (columns + 0.5) * SURFACE_STEP_M
    north = north - (rows + 0.5) * SURFACE_STEP_M
    elevations = ground_height(ground, east, north)
    trees = [Tree(*parameters) for parameters in zip(east, north, elevations, tree_heights, radii)]
    write_forest(path, trees, MESH_DIR / "orthophoto.jpg", crowns)
    print(f"{path.name}: {len(trees):,} trees, up to {max(tree_heights):.1f} m above terrain")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("point_clouds", nargs="+", type=Path, help="USGS Polk LAS or LAZ files with Z in metres NAVD88")
    args = parser.parse_args()

    ground = read_ground()
    buildings, canopy = sample_surfaces(args.point_clouds, ground)
    west, south, east, north = TERRAIN_BOUNDS
    half = SURFACE_STEP_M / 2
    x, y = np.meshgrid(
        np.arange(west + half, east, SURFACE_STEP_M),
        np.arange(north - half, south, -SURFACE_STEP_M),
    )
    rw_west, rw_south, rw_east, rw_north = RUNWAY_BOUNDS
    runway = (rw_west - half <= x) & (x <= rw_east + half) & (rw_south - half <= y) & (y <= rw_north + half)
    clear = runway | (np.hypot(x - DLZ_EAST_M, y - DLZ_NORTH_M) <= 14 + half)
    roofs = make_mask(buildings, clear, minimum_height=2.0, minimum_cells=4)
    canopy = filter_canopy(canopy)
    crowns = make_mask(canopy, clear | roofs, minimum_height=3.0, minimum_cells=6)
    with TemporaryDirectory(prefix=".surface-", dir=MESH_DIR) as temporary:
        output = Path(temporary)
        write_buildings(output / "buildings.obj", buildings, roofs, ground)
        write_canopy(output / "canopy.glb", canopy, crowns, clear | roofs, ground)
        for name in ("buildings.obj", "canopy.glb"):
            (output / name).replace(MESH_DIR / name)


if __name__ == "__main__":
    main()
