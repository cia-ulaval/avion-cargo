"""Bake the Paradise Field Gazebo terrain from an orthophoto and a 3DEP DEM."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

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
SURROUNDINGS_BOUNDS = (-2400, -2350, 2200, 2250)
SURROUNDINGS_STEP_M = 20
TEXTURE_PIXELS = 4096
# Keep every bound on the mesh grid and aligned with runway_collision in model.sdf.
RUNWAY_BOUNDS = (-25, -15, 200, 20)
DLZ_EAST_M = 58.672
DLZ_NORTH_M = 46.718

LOCAL_CRS = CRS.from_string(
    f"+proj=aeqd +lat_0={ORIGIN_LATITUDE_DEG} +lon_0={ORIGIN_LONGITUDE_DEG} +datum=WGS84 +units=m +no_defs"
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


def mesh_triangles(east, north, *, hole):
    columns = len(east)
    for row, y in enumerate(north[:-1]):
        for column, x in enumerate(east[:-1]):
            if hole and hole[0] <= x < hole[2] and hole[1] < y <= hole[3]:
                continue
            nw = row * columns + column + 1
            ne = nw + 1
            sw = nw + columns
            se = sw + 1
            yield nw, sw, se
            yield nw, se, ne


def write_mesh(path, east, north, relief, *, texture=None, hole=None):
    with path.open("w", encoding="ascii", newline="\n") as mesh:
        mesh.write("# Paradise Field terrain in metres (east, north, up)\n")
        mesh.write(f"mtllib paradise_field.mtl\no {path.stem}\n")
        for row, y in enumerate(north):
            for column, x in enumerate(east):
                mesh.write(f"v {x} {y} {relief[row, column]:.4f}\n")
        triangles = mesh_triangles(east, north, hole=hole)
        if texture:
            write_texture_coordinates(mesh, east, north)
        # DART rejects OBJ collision submeshes without per-vertex normals.
        write_normals(mesh, relief, east[1] - east[0], north[0] - north[1])
        if texture:
            mesh.write(f"usemtl {texture}\ns 1\n")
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


def write_normals(mesh, relief, east_step, north_step):
    dz_dn, dz_de = np.gradient(relief, -north_step, east_step)
    norm = np.sqrt(dz_dn**2 + dz_de**2 + 1)
    for nx, ny, nz in zip((-dz_de / norm).flat, (-dz_dn / norm).flat, (1 / norm).flat):
        mesh.write(f"vn {nx:.6f} {ny:.6f} {nz:.6f}\n")


def write_orthophoto(source, destination, bounds):
    texture_shape = (TEXTURE_PIXELS, TEXTURE_PIXELS)
    transform = from_bounds(*bounds, TEXTURE_PIXELS, TEXTURE_PIXELS)
    rgb = warp(source, [1, 2, 3], texture_shape, transform)
    colors = np.moveaxis(np.rint(rgb).clip(0, 255).astype(np.uint8), 0, 2)
    Image.fromarray(colors).save(destination, quality=92, subsampling=0, optimize=True)


def write_surroundings(orthophoto, dem, output):
    west, south, east, north = SURROUNDINGS_BOUNDS
    step = SURROUNDINGS_STEP_M
    grid_e = np.arange(west, east + step, step)
    grid_n = np.arange(north, south - step, -step)
    transform = from_origin(west - step / 2, north + step / 2, step, step)
    relief = warp(dem, [1], (len(grid_n), len(grid_e)), transform)[0] - ORIGIN_ELEVATION_M

    # Overlap one row of cells underneath the fine mesh to hide the seam.
    x, y = np.meshgrid(grid_e, grid_n)
    core_west, core_south, core_east, core_north = TERRAIN_BOUNDS
    dx = np.maximum(np.maximum(core_west - x, x - core_east), 0)
    dy = np.maximum(np.maximum(core_south - y, y - core_north), 0)
    relief -= 0.25 * (1 - smoothstep(np.hypot(dx, dy) / step))
    hole = (core_west + step, core_south + step, core_east - step, core_north - step)
    write_orthophoto(orthophoto, output / "surroundings.jpg", SURROUNDINGS_BOUNDS)
    write_mesh(output / "surroundings.obj", grid_e, grid_n, relief, texture="surroundings", hole=hole)
    print(f"Surroundings relief: {relief.min():.2f} to {relief.max():.2f} m from origin")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("orthophoto", type=Path, help="USDA NAIP GeoTIFF with RGB as bands 1–3")
    parser.add_argument("dem", type=Path, help="USGS 3DEP GeoTIFF in metres (NAVD88)")
    parser.add_argument(
        "--surroundings-only", action="store_true", help="Bake the 4.6 km landscape around the airfield"
    )
    args = parser.parse_args()
    output = Path(__file__).parent / "meshes"
    if args.surroundings_only:
        with TemporaryDirectory(prefix=".surroundings-", dir=output) as temporary:
            staging = Path(temporary)
            write_surroundings(args.orthophoto, args.dem, staging)
            for name in ("surroundings.jpg", "surroundings.obj"):
                (staging / name).replace(output / name)
        return
    west, south, east, north = TERRAIN_BOUNDS
    grid_e = np.arange(west, east + GRID_STEP_M, GRID_STEP_M)
    grid_n = np.arange(north, south - GRID_STEP_M, -GRID_STEP_M)
    relief = make_relief(args.dem, grid_e, grid_n)
    write_orthophoto(args.orthophoto, output / "orthophoto.jpg", TERRAIN_BOUNDS)
    write_mesh(output / "paradise_field.obj", grid_e, grid_n, relief, texture="orthophoto")
    write_mesh(output / "terrain_collision.obj", grid_e, grid_n, relief, hole=RUNWAY_BOUNDS)
    print(f"Terrain relief: {relief.min():.2f} to {relief.max():.2f} m from origin")


if __name__ == "__main__":
    main()
