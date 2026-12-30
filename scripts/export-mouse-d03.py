#!/usr/bin/env python3
"""Build the desktop mesh from the D03 console guide's Mouse.glb and geometry.json.

Run with the CAD workshop Python (numpy, trimesh and VTK). Only the generated
mesh is needed to build and run mouse-desktop.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy


def apply_installation(name, group, xyz):
    """Adjust the guide coordinates in place and skip uninstalled pieces."""
    # The guide also contains a print-bed layout and temporary bridge screws.
    if group in ("bed", "short") or name in ("ForeCapL3", "ForeCapR3"):
        return False
    # Raise the front depth carrier one row, with its board, spacers and plug.
    depth = name.startswith(("Depth_", "PadF")) or name in (
        "VL53L7CX_PCB",
        "I2C_header",
        "USB_C_exit",
    )
    if name == "ToF_3p5" or (group == "fore" and depth):
        xyz[:, 2] += 12
    # Rear board upright (USB down). Rotate about the mounting pattern normal.
    # The window is 9 mm off-centre. D03 moved the dock 10 mm inboard and
    # both boards have 2 mm spacers.
    if group == "aft" and name.startswith("Tail_"):
        a = np.radians(15)
        normal = np.array([0, np.cos(a), np.sin(a)])
        up = np.array([0, -np.sin(a), np.cos(a)])
        center = np.array([0, -99.25 + 10, 109.5]) - 2 * normal + 9 * up
        xyz[:] = center + (xyz - center) @ (2 * np.outer(normal, normal) - np.eye(3))
    return True


def simplify(xyz, faces, budget):
    """Decimate one solid at a time so small boards and plugs survive."""
    if len(faces) <= budget:
        return xyz, faces
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(xyz, deep=True))
    cells = vtk.vtkCellArray()
    cells.SetData(3, numpy_to_vtkIdTypeArray(faces.ravel(), deep=True))
    mesh = vtk.vtkPolyData()
    mesh.SetPoints(points)
    mesh.SetPolys(cells)
    reduce = vtk.vtkQuadricDecimation()
    reduce.SetInputData(mesh)
    reduce.SetTargetReduction(1 - budget / len(faces))
    reduce.Update()
    out = reduce.GetOutput()
    v = vtk_to_numpy(out.GetPoints().GetData()).copy()
    f = vtk_to_numpy(out.GetPolys().GetConnectivityArray()).reshape(-1, 3).copy()
    # Constrain the reduced mesh to the original extrema in each axis.
    span = np.ptp(v, axis=0)
    v = xyz.min(0) + (v - v.min(0)) * np.ptp(xyz, axis=0) / np.where(span > 0, span, 1.0)
    return v, f


def export(directory, output):
    scene = trimesh.load(directory / "Mouse.glb", process=False)
    parts = json.loads((directory / "geometry.json").read_text())["parts"]
    vertices, triangles, colors = [], [], []
    count = 0
    for part in parts:
        name, group = part["name"], part["group"]
        mesh = scene.geometry[name]
        mesh.merge_vertices(merge_norm=True)
        mesh.update_faces(mesh.nondegenerate_faces())
        mesh.remove_unreferenced_vertices()
        # glTF metres, Y up -> millimetres right, forward, up from axle midpoint.
        xyz = mesh.vertices[:, [0, 2, 1]] * [1000.0, -1000.0, 1000.0]
        np.testing.assert_allclose([xyz.min(0), xyz.max(0)], part["bounds"], atol=0.005)
        if not apply_installation(name, group, xyz):
            continue
        if name.endswith("_tire"):
            budget = 1800
        elif name.endswith("_rim") or name in ("Outer_shell", "Lower_pan"):
            budget = 420
        elif group in ("carrier", "rail", "tray", "plate", "rim"):
            budget = 200
        elif group in ("laser", "body") or name in ("Lens", "Depth_USB_C"):
            budget = 96
        else:
            budget = 36
        v, f = simplify(np.asarray(xyz), mesh.faces, budget)
        vertices.append(v)
        triangles.append(f + count)
        count += len(v)
        rgb = np.array(list(bytes.fromhex(part["color"][1:])))
        colors.append(np.tile(rgb, (len(f), 1)))

    # Little-endian: vertex count, signed 0.01 mm XYZ, then index triples + RGB.
    v = np.rint(np.vstack(vertices) * 100)
    if not np.all(np.abs(v) <= np.iinfo(np.int16).max):
        raise ValueError("D03 coordinates must fit signed 16-bit hundredths of a mm")
    v = v.astype("<i2")
    f = np.vstack(triangles)
    if len(v) >= 65536 or f.min() < 0 or f.max() >= len(v):
        raise ValueError("D03 faces require valid 16-bit vertex indices")
    a, b, c = np.asarray(v[f], dtype=float).transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    length = np.linalg.norm(normals, axis=1)
    keep = length > 0
    normals = normals[keep] / length[keep, None]
    # Bake soft overhead and side lighting. Lift the dark tires off the map.
    light = 0.85 + 0.55 * np.maximum(0, normals @ [-0.46, -0.43, 0.77])
    light += 0.25 * np.maximum(0, normals @ [0.8, 0.54, 0.25])
    rgb = (np.vstack(colors)[keep] + [9, 13, 16]) * light[:, None]
    faces = np.empty(keep.sum(), dtype=[("indices", "<u2", 3), ("color", "u1", 3)])
    faces["indices"] = f[keep]
    faces["color"] = rgb.clip(0, 255)
    output.write_bytes(len(v).to_bytes(2, "little") + v.tobytes() + faces.tobytes())
    print(f"{output}: {len(v)} vertices, {len(faces)} triangles")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="D03 display console CAD directory")
    parser.add_argument("output", type=Path, help="desktop mesh destination")
    args = parser.parse_args()
    export(args.directory, args.output)
