#!/usr/bin/env python3
"""Derive an upright, DC-only cactus PLY without changing the local capture.

Uses only the Python standard library. Unchanged float32 fields are copied bit
for bit; orientation is changed by permutations and sign-bit flips only.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct


FIELDS = ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity",
          "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"]


def prepare(source: Path, destination: Path) -> dict:
    if source.resolve() == destination.resolve():
        raise ValueError("Source and destination must differ")
    original = source.read_bytes()
    marker = b"end_header\n"
    header_end = original.find(marker)
    if header_end < 0:
        marker = b"end_header\r\n"
        header_end = original.find(marker)
    if header_end < 0:
        raise ValueError("Missing PLY header terminator")
    header_end += len(marker)
    header = original[:header_end].decode("ascii").splitlines()
    if header[0] != "ply" or "format binary_little_endian 1.0" not in header:
        raise ValueError("Expected a binary little-endian PLY")
    count, names, current_element = None, [], None
    for line in header:
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "element":
            if parts[1] != "vertex":
                raise ValueError("Only vertex-only captures are supported")
            current_element, count = parts[1], int(parts[2])
        elif parts[0] == "property":
            if current_element != "vertex" or parts[1] != "float" or len(parts) != 3:
                raise ValueError("Expected scalar float32 vertex properties")
            names.append(parts[2])
    if count is None or count <= 0 or len(set(names)) != len(names):
        raise ValueError("Invalid vertex layout")
    if not set(FIELDS).issubset(names):
        raise ValueError("Missing a required 3DGS property")
    if len(original) != header_end + count * len(names) * 4:
        raise ValueError("PLY payload size does not match its header")

    index = {name: i for i, name in enumerate(names)}
    source_row = struct.Struct("<" + "I" * len(names))
    output_row = struct.Struct("<14I")
    output_floats = struct.Struct("<14f")
    result = bytearray(count * output_row.size)
    lower, upper = [math.inf] * 3, [-math.inf] * 3
    for row in range(count):
        source_bits = source_row.unpack_from(original, header_end + row * source_row.size)
        bits = [source_bits[index[field]] for field in FIELDS]
        # Rotate 180 degrees around X: xyz=(x,-y,-z).
        bits[1] ^= 0x80000000
        bits[2] ^= 0x80000000
        # Left-multiply WXYZ orientation by (0,1,0,0): (-x,w,-z,y).
        w, x, y, z = bits[10:14]
        bits[10:14] = [x ^ 0x80000000, w, z ^ 0x80000000, y]
        output_row.pack_into(result, row * output_row.size, *bits)
        values = output_floats.unpack_from(result, row * output_row.size)
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"Non-finite required attribute in row {row}")
        for axis in range(3):
            lower[axis] = min(lower[axis], values[axis])
            upper[axis] = max(upper[axis], values[axis])

    output_header = ("ply\nformat binary_little_endian 1.0\n"
                     f"element vertex {count}\n" +
                     "".join(f"property float {field}\n" for field in FIELDS) +
                     "end_header\n").encode("ascii")
    output = output_header + result
    metadata = {
        "format": "GaussianCakePreparedSource", "version": 1, "name": "cactus",
        "count": count, "profile": "dc-only", "coordinate_system": "right-handed Y-up",
        "bounds": {"min": lower, "max": upper},
        "source": {
            "name": "User-provided cactus capture", "path": str(source.resolve()),
            "sha256": hashlib.sha256(original).hexdigest(), "bytes": len(original),
            "license": "Not specified by the supplied asset; no third-party license inferred",
            "properties": names,
        },
        "preparation": {
            "rotation_degrees": {"x": 180, "y": 0, "z": 0},
            "position_mapping": "(x, y, z) -> (x, -y, -z)",
            "quaternion_mapping_wxyz": "(w, x, y, z) -> (-x, w, -z, y)",
            "normalization": "none; original units and splat sizes preserved",
            "discarded_properties": [name for name in names if name not in FIELDS],
            "appearance_limitation": "Higher-order spherical harmonics discarded; only DC color is retained",
            "preservation": "All retained non-orientation float32 attributes copied bit for bit",
        },
        "ply_sha256": hashlib.sha256(output).hexdigest(), "bytes": len(output),
    }
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_bytes(output)
    destination.with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path,
                        default=Path("meshes/cactus_splat3_30kSteps_142k_splats.ply"))
    parser.add_argument("--output", type=Path, default=Path("out/complex-sources/cactus.ply"))
    args = parser.parse_args()
    metadata = prepare(args.source, args.output)
    print(json.dumps({key: metadata[key] for key in ["name", "count", "bytes", "ply_sha256"]}))
    print("Original SHA256:", metadata["source"]["sha256"])


if __name__ == "__main__":
    main()
