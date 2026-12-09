"""Bake the Paradise Field Gazebo terrain from an orthophoto and a 3DEP DEM."""

import argparse
from pathlib import Path

import numpy as np
import rasterio
from PIL import Image
from rasterio.crs import CRS
from rasterio.transform import from_bounds, from_origin
from rasterio.warp import Resampling, reproject

ORIGIN_LATITUDE_DEG = 27.9776487
ORIGIN_LONGITUDE_DEG = -82.0256148
ORIGIN_ELEVATION_M = 39.56
TERRAIN_BOUNDS = (-800, -750, 600, 650)
GRID_STEP_M = 5
TEXTURE_PIXELS = 4096
# Keep every bound on the mesh grid and aligned with runway_collision in model.sdf.
RUNWAY_BOUNDS = (-25, -15, 200, 20)
DLZ_EAST_M = 58.672
DLZ_NORTH_M = 46.718

LOCAL_CRS = CRS.from_string(
    f"+proj=aeqd +lat_0={ORIGIN_LATITUDE_DEG} +lon_0={ORIGIN_LONGITUDE_DEG} "
    "+datum=WGS84 +units=m +no_defs"
)


def warp(path, bands, shape, transform):
    result = np.full((len(bands), *shape), np.nan, dtype=np.float32)
    with rasterio.open(path) as source:
        reproject(
            source=rasterio.band(source, bands),
            destination=result,
            dst_transform=transform,
            dst_crs=LOCAL_CRS,
            dst_nodata=np.nan,
            resampling=Resampling.bilinear,
        )
    if not np.isfinite(result).all():
        raise ValueError(f"{path} does not cover the terrain bounds")
    return result


def smoothstep(progress):
    progress = np.clip(progress, 0, 1)
    return progress**2 * (3 - 2 * progress)


def make_relief(dem_path, east, north):
    transform = from_origin(
        east[0] - GRID_STEP_M / 2,
        north[0] + GRID_STEP_M / 2,
        GRID_STEP_M,
        GRID_STEP_M,
    )
    relief = warp(dem_path, [1], (len(north), len(east)), transform)[0]
    relief -= ORIGIN_ELEVATION_M

    # Keep the slab perimeter and the adjoining mesh faces on a common plane.
    x, y = np.meshgrid(east, north)
    west, south, east_bound, north_bound = RUNWAY_BOUNDS
    dx = np.maximum(west - x, x - east_bound)
    dy = np.maximum(south - y, y - north_bound)
    runway_distance = np.hypot(np.maximum(dx - GRID_STEP_M, 0), np.maximum(dy - GRID_STEP_M, 0))
    dlz_distance = np.hypot(x - DLZ_EAST_M, y - DLZ_NORTH_M)
    return relief * smoothstep(runway_distance / 18) * smoothstep((dlz_distance - 14) / 12)


def mesh_triangles(east, north, *, omit_runway):
    west, south, east_bound, north_bound = RUNWAY_BOUNDS
    columns = len(east)
    for row, y in enumerate(north[:-1]):
        for column, x in enumerate(east[:-1]):
            if omit_runway and west <= x < east_bound and south < y <= north_bound:
                continue
            nw = row * columns + column + 1
            ne = nw + 1
            sw = nw + columns
            se = sw + 1
            yield nw, sw, se
            yield nw, se, ne


def write_mesh(path, east, north, relief, *, visual):
    with path.open("w", encoding="ascii", newline="\n") as mesh:
        mesh.write("# Paradise Field terrain in metres (east, north, up)\n")
        mesh.write(f"mtllib paradise_field.mtl\no {path.stem}\n")
        for row, y in enumerate(north):
            for column, x in enumerate(east):
                mesh.write(f"v {x} {y} {relief[row, column]:.4f}\n")
        triangles = mesh_triangles(east, north, omit_runway=not visual)
        if visual:
            write_texture_coordinates(mesh, east, north)
        # DART rejects OBJ collision submeshes without per-vertex normals.
        write_normals(mesh, relief)
        if visual:
            mesh.write("usemtl orthophoto\ns 1\n")
            for triangle in triangles:
                terms = " ".join(f"{idx}/{idx}/{idx}" for idx in triangle)
                mesh.write(f"f {terms}\n")
        else:
            mesh.write("usemtl ground\ns 1\n")
            for a, b, c in triangles:
                mesh.write(f"f {a}//{a} {b}//{b} {c}//{c}\n")


def write_texture_coordinates(mesh, east, north):
    for y in north:
        v = (y - north[-1]) / (north[0] - north[-1])
        for x in east:
            u = (x - east[0]) / (east[-1] - east[0])
            mesh.write(f"vt {u:.7f} {v:.7f}\n")


def write_normals(mesh, relief):
    dz_dn, dz_de = np.gradient(relief, -GRID_STEP_M, GRID_STEP_M)
    norm = np.sqrt(dz_dn**2 + dz_de**2 + 1)
    for nx, ny, nz in zip((-dz_de / norm).flat, (-dz_dn / norm).flat, (1 / norm).flat):
        mesh.write(f"vn {nx:.6f} {ny:.6f} {nz:.6f}\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("orthophoto", type=Path, help="USDA NAIP GeoTIFF with RGB as bands 1–3")
    parser.add_argument("dem", type=Path, help="USGS 3DEP GeoTIFF in metres (NAVD88)")
    args = parser.parse_args()

    west, south, east, north = TERRAIN_BOUNDS
    grid_e = np.arange(west, east + GRID_STEP_M, GRID_STEP_M)
    grid_n = np.arange(north, south - GRID_STEP_M, -GRID_STEP_M)
    relief = make_relief(args.dem, grid_e, grid_n)
    texture_shape = (TEXTURE_PIXELS, TEXTURE_PIXELS)
    transform = from_bounds(*TERRAIN_BOUNDS, TEXTURE_PIXELS, TEXTURE_PIXELS)
    rgb = warp(args.orthophoto, [1, 2, 3], texture_shape, transform)
    colors = np.moveaxis(np.rint(rgb).clip(0, 255).astype(np.uint8), 0, 2)

    output = Path(__file__).parent / "meshes"
    Image.fromarray(colors).save(output / "orthophoto.jpg", quality=92, subsampling=0, optimize=True)
    write_mesh(output / "paradise_field.obj", grid_e, grid_n, relief, visual=True)
    write_mesh(output / "terrain_collision.obj", grid_e, grid_n, relief, visual=False)
    print(f"Terrain relief: {relief.min():.2f} to {relief.max():.2f} m from origin")


if __name__ == "__main__":
    main()
