"""Place individual tree meshes using a LiDAR canopy height raster."""

import io
import json
import math
import struct
from dataclasses import dataclass

import numpy as np
from PIL import Image
from scipy import ndimage


@dataclass(frozen=True)
class Tree:
    east: float
    north: float
    ground: float
    height: float
    radius: float


def locate_crowns(heights, canopy, clear, step):
    """Select crown tops, coalescing nearby returns from the same crown."""
    support = ndimage.gaussian_filter(canopy.astype(np.float32), 0.85)
    smooth = ndimage.gaussian_filter(heights * canopy, 0.85) / np.maximum(support, 1e-6)
    edge_distance = ndimage.distance_transform_edt(canopy) * step
    clearance = ndimage.distance_transform_edt(~clear) * step
    score = np.where(canopy, smooth + 0.15 * np.minimum(edge_distance, 8), 0)
    peaks = score == ndimage.maximum_filter(score, size=7)
    rows, cols = np.nonzero(canopy)
    order = np.lexsort((-score[rows, cols], ~peaks[rows, cols]))
    occupied = np.zeros_like(canopy)
    for row, col in zip(rows[order], cols[order]):
        if occupied[row, col]:
            continue
        height = float(0.65 * heights[row, col] + 0.35 * smooth[row, col])
        radius = float(min(0.35 * height, edge_distance[row, col] + 1.4, clearance[row, col] - 1.6, 6.8))
        if radius < 1.25:
            continue
        yield row, col, height, radius
        spacing = max(5.8, 1.45 * radius)
        offset = math.ceil(spacing / step)
        top, bottom = max(0, row - offset), min(canopy.shape[0], row + offset + 1)
        left, right = max(0, col - offset), min(canopy.shape[1], col + offset + 1)
        dy, dx = np.ogrid[top - row : bottom - row, left - col : right - col]
        occupied[top:bottom, left:right] |= (dx**2 + dy**2) * step**2 < spacing**2


def ring_faces(rings, sides):
    faces = []
    for ring in range(rings - 1):
        for side in range(sides):
            a = ring * sides + side
            b = ring * sides + (side + 1) % sides
            faces.extend(((a, b, b + sides), (a, b + sides, a + sides)))
    return faces


def crown_template(profile, sides, phase):
    """Make a rounded crown with an uneven outline and closed ends."""
    angles = np.linspace(0, math.tau, sides, endpoint=False)
    rings = []
    for i, (height, radius) in enumerate(profile):
        theta = angles + 0.15 * (i % 2)
        detail = 1 + 0.14 * np.cos(3 * theta + phase + i * 0.5) + 0.09 * np.sin(5 * theta - phase)
        rings.append(
            np.column_stack(
                (
                    radius * detail * np.cos(theta),
                    radius * detail * np.sin(theta),
                    height + 0.027 * np.sin(2 * theta + phase + i),
                )
            )
        )
    lower, upper = len(profile) * sides, len(profile) * sides + 1
    faces = ring_faces(len(profile), sides)
    for side in range(sides):
        following = (side + 1) % sides
        faces.append((lower, following, side))
        faces.append((upper, lower - sides + side, lower - sides + following))
    points = np.vstack((*rings, (0, 0, 0), (0.09 * math.cos(phase), 0.09 * math.sin(phase), 1)))
    return points, np.asarray(faces, dtype=int)


def foliage_part(template, center, radius, height, angle, tile):
    points, faces = template
    cosine, sine = math.cos(angle), math.sin(angle)
    rotation = np.array(((cosine, -sine), (sine, cosine)))
    vertices = np.column_stack((radius * (points[:, :2] @ rotation.T), height * points[:, 2])) + center
    u = 0.5 + 0.37 * points[:, 0] + 0.05 * points[:, 1]
    v = 0.14 + 0.68 * points[:, 2] + 0.12 * points[:, 1]
    uv = (0.08 + 0.84 * np.clip(np.column_stack((u, v)), 0, 1) + (tile % 2, tile // 2)) / 2
    return vertices, uv, faces


def branch_part(root, tip, radius):
    axis = tip - root
    axis /= np.linalg.norm(axis)
    across = np.cross((0, 1, 0), axis)
    across /= np.linalg.norm(across)
    up = np.cross(axis, across)
    angles = np.linspace(0, math.tau, 6, endpoint=False)
    ring = np.cos(angles)[:, None] * across + np.sin(angles)[:, None] * up
    vertices = np.vstack((root + radius * ring, tip + 0.45 * radius * ring))
    return vertices, np.zeros((len(vertices), 2)), np.asarray(ring_faces(2, len(ring)), dtype=int)


def tree_parts(tree, templates, rng, foliage, wood):
    east, north, ground, height, radius = tree.east, tree.north, tree.ground, tree.height, tree.radius
    # LiDAR locates crowns. Small offsets and asymmetric lobes suggest the
    # shape of the individual trees between the sampled points.
    xy = np.array((east, north)) + rng.uniform(-0.38, 0.38, 2)
    angle = rng.uniform(0, math.tau)
    lean = 0.10 * radius * np.array((math.cos(angle), math.sin(angle)))
    narrow = radius < 0.24 * height
    profile = templates[int(narrow)][rng.integers(3)]
    crown_base = height * (0.35 if narrow else rng.uniform(0.42, 0.52))
    crown_radius = radius * (0.90 if narrow else 0.76)
    tile = rng.integers(4)
    crown_center = (*(xy + lean), ground + crown_base)
    foliage.append(foliage_part(profile, crown_center, crown_radius, height - crown_base, angle, tile))
    root = np.array((*xy, ground - 0.18))
    fork = np.array((*(xy + 0.4 * lean), ground + 0.43 * height))
    trunk_radius = np.clip(0.023 * height, 0.08, 0.41)
    tip = np.array((*(xy + lean), ground + 0.73 * height))
    wood.append(branch_part(root, tip, trunk_radius))
    if narrow:
        return
    for direction in (angle + 1.0, angle + 3.7):
        offset = 0.41 * radius * np.array((math.cos(direction), math.sin(direction)))
        lobe_base = rng.uniform(0.34, 0.47) * height
        lobe_height = rng.uniform(0.40, 0.49) * height
        lobe_center = np.array((*(xy + offset), ground + lobe_base))
        foliage.append(
            foliage_part(
                templates[2][rng.integers(3)],
                lobe_center,
                0.46 * radius,
                lobe_height,
                direction,
                tile,
            )
        )
        branch_end = lobe_center + (0, 0, 0.47 * lobe_height)
        wood.append(branch_part(fork, branch_end, 0.46 * trunk_radius))


def foliage_atlas(photo, canopy):
    """Reuse the colours and fine texture of a dense woodland patch."""
    distance = ndimage.distance_transform_edt(canopy)
    row, col = np.unravel_index(np.argmax(distance), canopy.shape)
    with Image.open(photo) as source:
        side = 128
        x = int(np.clip((col + 0.5) * source.width / canopy.shape[1], side / 2, source.width - side / 2))
        y = int(np.clip((row + 0.5) * source.height / canopy.shape[0], side / 2, source.height - side / 2))
        patch = np.asarray(source.crop((x - side // 2, y - side // 2, x + side // 2, y + side // 2)), dtype=float)
    luma = patch @ np.array([0.2126, 0.7152, 0.0722])
    low = ndimage.gaussian_filter(luma, 3)
    texture = np.clip(1 + 1.7 * (luma - low) / np.maximum(low, 50), 0.62, 1.37)
    color = 0.82 * np.median(patch, axis=(0, 1)) + 0.18 * np.array((102, 122, 76))
    tiles = [
        np.clip(np.rot90(texture, index)[..., None] * color * tone, 0, 255).astype(np.uint8)
        for index, tone in enumerate((0.96, 1.10, 1.22, 1.32))
    ]
    atlas = Image.fromarray(np.vstack((np.hstack(tiles[:2]), np.hstack(tiles[2:]))))
    texture_file = io.BytesIO()
    atlas.save(texture_file, format="JPEG", quality=92)
    return texture_file.getvalue()


def mesh_arrays(parts):
    positions, normals, texcoords, indices = [], [], [], []
    offset = 0
    for vertices, uv, faces in parts:
        triangles = vertices[faces]
        cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
        normal = np.zeros_like(vertices)
        for corner in range(3):
            np.add.at(normal, faces[:, corner], cross)
        normal /= np.linalg.norm(normal, axis=1, keepdims=True)
        positions.append(vertices)
        normals.append(normal)
        texcoords.append(uv)
        indices.append(faces + offset)
        offset += len(vertices)
    return np.vstack(positions), np.vstack(normals), np.vstack(texcoords), np.vstack(indices).ravel()


def write_glb(path, foliage, wood, atlas):
    """Pack two materials into one Gazebo-loadable binary glTF mesh."""
    binary = bytearray()
    views, accessors, primitives = [], [], []

    def buffer_view(data, target=None):
        view = {"buffer": 0, "byteOffset": len(binary), "byteLength": len(data)}
        if target is not None:
            view["target"] = target
        views.append(view)
        binary.extend(data)
        return len(views) - 1

    def accessor(array, kind, *, index=False, position=False):
        data_type, component, target = ("<u4", 5125, 34963) if index else ("<f4", 5126, 34962)
        view = buffer_view(array.astype(data_type).tobytes(), target)
        item = {"bufferView": view, "componentType": component, "count": len(array), "type": kind}
        if position:
            item.update(min=array.min(axis=0).tolist(), max=array.max(axis=0).tolist())
        accessors.append(item)
        return len(accessors) - 1

    for material, parts in enumerate((foliage, wood)):
        points, normals, uv, faces = mesh_arrays(parts)
        attributes = {
            "POSITION": accessor(points, "VEC3", position=True),
            "NORMAL": accessor(normals, "VEC3"),
            "TEXCOORD_0": accessor(uv, "VEC2"),
        }
        primitives.append(
            {"attributes": attributes, "indices": accessor(faces, "SCALAR", index=True), "material": material}
        )
    image = buffer_view(atlas)
    doc = {
        "asset": {"version": "2.0", "generator": "Paradise Field USGS LiDAR forest"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": primitives}],
        "materials": [
            {
                "name": "Foliage",
                "pbrMetallicRoughness": {"baseColorTexture": {"index": 0}, "metallicFactor": 0, "roughnessFactor": 1},
            },
            {
                "name": "Trunks",
                "pbrMetallicRoughness": {
                    "baseColorFactor": [0.27, 0.20, 0.13, 1],
                    "metallicFactor": 0,
                    "roughnessFactor": 1,
                },
            },
        ],
        "textures": [{"source": 0}],
        "images": [{"bufferView": image, "mimeType": "image/jpeg"}],
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": len(binary)}],
    }
    metadata = json.dumps(doc, separators=(",", ":")).encode()
    metadata += b" " * (-len(metadata) % 4)
    binary.extend(b"\0" * (-len(binary) % 4))
    with path.open("wb") as mesh:
        mesh.write(struct.pack("<4sII", b"glTF", 2, 28 + len(metadata) + len(binary)))
        mesh.write(struct.pack("<I4s", len(metadata), b"JSON"))
        mesh.write(metadata)
        mesh.write(struct.pack("<I4s", len(binary), b"BIN\0"))
        mesh.write(binary)


def write_forest(path, trees, photo, canopy):
    profiles = (
        ((0.10, 0.42), (0.32, 0.86), (0.59, 1), (0.85, 0.58)),
        ((0.13, 0.62), (0.35, 1), (0.65, 0.73), (0.86, 0.36)),
        ((0.18, 0.78), (0.53, 1), (0.82, 0.62)),
    )
    templates = [
        [crown_template(profile, sides, phase) for phase in (0.4, 1.8, 3.7)]
        for profile, sides in zip(profiles, (9, 9, 7))
    ]
    rng = np.random.default_rng(814)
    foliage, wood = [], []
    for tree in trees:
        tree_parts(tree, templates, rng, foliage, wood)
    write_glb(path, foliage, wood, foliage_atlas(photo, canopy))
