# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 TerraCorsa Contributors
"""Escribe `pueblo-inventado.osm.pbf`, el mapa de las pruebas de regiones.

El pueblo no existe: las calles salen de una cuadrícula deformada con una fórmula, los edificios se
reparten a lo largo de ellas y los identificadores empiezan en 1. No hay ningún dato de
OpenStreetMap ni de otro mapa.

    python pueblo-inventado.py
"""

import math
import zlib
from pathlib import Path

SOUTH, WEST, NORTH, EAST = 40.1910, -5.5400, 40.1960, -5.5330
ROWS, COLUMNS = 9, 9
STEPS = 4

nodes = []
ways = []
strings = [b""]


def intern(text):
    raw = text.encode("utf-8")
    if raw not in strings:
        strings.append(raw)
    return strings.index(raw)


def place(u, v):
    """Punto del pueblo (0..1 hacia el este, 0..1 hacia el norte) en grados."""
    lon = u + 0.018 * math.sin(5.0 * v + 0.7) + 0.006 * math.sin(11.0 * u)
    lat = v + 0.022 * math.sin(4.0 * u + 1.9) + 0.005 * math.sin(9.0 * v)
    return SOUTH + (NORTH - SOUTH) * lat, WEST + (EAST - WEST) * lon


def node(u, v, tags=None):
    lat, lon = place(u, v)
    nodes.append((lat, lon, tags or {}))
    return len(nodes)


def way(refs, tags):
    ways.append((refs, tags))


def streets():
    fine_rows, fine_columns = (ROWS - 1) * STEPS, (COLUMNS - 1) * STEPS
    grid = {}
    for row in range(fine_rows + 1):
        for column in range(fine_columns + 1):
            if row % STEPS == 0 or column % STEPS == 0:
                grid[row, column] = node(0.06 + 0.88 * column / fine_columns, 0.06 + 0.88 * row / fine_rows)
    kinds = ["residential", "residential", "living_street", "residential"]
    for index in range(ROWS):
        row = index * STEPS
        main = index == ROWS // 2
        for half, (start, end) in enumerate([(0, fine_columns // 2), (fine_columns // 2, fine_columns)]):
            tags = {"highway": "secondary" if main else kinds[index % 4], "surface": "asphalt"}
            tags["name"] = "Travesía Inventada" if main else f"Calle Inventada {2 * index + half + 1}"
            if main:
                tags["ref"] = "XX-100"
                tags["lanes"] = "2"
            way([grid[row, column] for column in range(start, end + 1)], tags)
    for index in range(COLUMNS):
        column = index * STEPS
        for half, (start, end) in enumerate([(0, fine_rows // 2), (fine_rows // 2, fine_rows)]):
            tags = {"highway": kinds[(index + 1) % 4], "name": f"Calle Supuesta {2 * index + half + 1}"}
            if index % 3 == 1:
                tags["oneway"] = "yes"
            way([grid[row, column] for row in range(start, end + 1)], tags)


def buildings():
    kinds = ["house", "yes", "residential", "yes"]
    count = 0
    for row in range(ROWS - 1):
        for column in range(COLUMNS - 1):
            # La plaza del pueblo se queda sin casas.
            if (row, column) == (3, 4):
                continue
            for side in range(4):
                count += 1
                u = 0.06 + 0.88 * (column + 0.30 + 0.40 * (side % 2)) / (COLUMNS - 1)
                v = 0.06 + 0.88 * (row + 0.30 + 0.40 * (side // 2)) / (ROWS - 1)
                half_u = 0.011 + 0.002 * ((count * 7) % 4)
                half_v = 0.012 + 0.002 * ((count * 5) % 4)
                corners = [
                    node(u - half_u, v - half_v),
                    node(u + half_u, v - half_v),
                    node(u + half_u, v + half_v),
                    node(u - half_u, v + half_v),
                ]
                tags = {"building": kinds[count % 4]}
                if count % 3 == 0:
                    tags["building:levels"] = str(1 + count % 3 + count % 2)
                way(corners + corners[:1], tags)


def extras():
    u, v = 0.06 + 0.88 * 4.5 / (COLUMNS - 1), 0.06 + 0.88 * 3.5 / (ROWS - 1)
    church = [node(u + x, v + y) for x, y in [(-0.02, -0.03), (0.02, -0.03), (0.02, 0.03), (-0.02, 0.03)]]
    way(church + church[:1], {"building": "church", "name": "Iglesia Inventada"})
    tower = [node(u + x, 0.98 + y) for x, y in [(-0.01, -0.01), (0.01, -0.01), (0.01, 0.01), (-0.01, 0.01)]]
    way(tower + tower[:1], {"historic": "tower", "name": "Torre Inventada"})
    way([node(0.02, 0.02), node(0.35, 0.03), node(0.70, 0.02), node(0.98, 0.03)], {"highway": "track", "surface": "gravel"})
    way([node(0.02, 0.97), node(0.30, 0.975), node(0.45, 0.97)], {"barrier": "wall"})
    node(u, v + 0.045, {"place": "village", "name": "Pueblo Inventado"})
    node(0.03, 0.50, {"natural": "tree"})


def varint(value):
    out = bytearray()
    while value > 0x7F:
        out.append(value & 0x7F | 0x80)
        value >>= 7
    out.append(value)
    return bytes(out)


def zigzag(value):
    return value * 2 if value >= 0 else -value * 2 - 1


def number(field, value):
    return varint(field << 3) + varint(value)


def data(field, payload):
    return varint(field << 3 | 2) + varint(len(payload)) + payload


def tag_fields(tags):
    if not tags:
        return b""
    keys = b"".join(varint(intern(key)) for key in tags)
    values = b"".join(varint(intern(value)) for value in tags.values())
    return data(2, keys) + data(3, values)


def blob(kind, payload):
    body = number(2, len(payload)) + data(3, zlib.compress(payload, 9))
    header = data(1, kind) + number(3, len(body))
    return len(header).to_bytes(4, "big") + header + body


def main():
    streets()
    buildings()
    extras()
    node_group = b"".join(
        data(
            1,
            number(1, zigzag(index))
            + tag_fields(tags)
            + number(8, zigzag(round(lat * 1e7)))
            + number(9, zigzag(round(lon * 1e7))),
        )
        for index, (lat, lon, tags) in enumerate(nodes, 1)
    )
    way_group = b""
    for index, (refs, tags) in enumerate(ways, 1):
        deltas = b"".join(varint(zigzag(ref - before)) for before, ref in zip([0] + refs, refs))
        way_group += data(3, number(1, index) + tag_fields(tags) + data(8, deltas))
    table = b"".join(data(1, text) for text in strings)
    block = data(1, table) + data(2, node_group) + data(2, way_group)
    target = Path(__file__).with_suffix(".osm.pbf")
    target.write_bytes(blob(b"OSMHeader", data(4, b"OsmSchema-V0.6")) + blob(b"OSMData", block))
    print(f"{target.name}: {len(nodes)} nodos, {len(ways)} vías, {target.stat().st_size} bytes")


main()
