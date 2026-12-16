#!/usr/bin/env python3
"""Generate the local Mass pedestrian correction for the Small City ramp crossing."""

from __future__ import annotations

import argparse
import itertools
import json
import math
from pathlib import Path

from zonegraph_to_roadnetwork import apply_lane_corrections, load_json_any

ISSUE_LOCATION_CM = (-26800.0, -41200.0)
CAPSULE_RADIUS_CM = 34.0
DEFAULT_CLEARANCE_CM = 39.0


def load_footprint(path):
    from shapely import wkt
    from shapely.geometry import MultiPoint, Point, box
    from shapely.ops import unary_union

    if path.suffix.lower() != ".json":
        return wkt.loads(path.read_text(encoding="utf-8-sig"))
    survey = load_json_any(path)
    railings = []
    for obstacle in survey.get("obstacles", []):
        if "railing" in obstacle["mesh"].lower():
            polygon = MultiPoint(
                [point[:2] for point in obstacle["vertices_cm"]]
            ).convex_hull
            if polygon.geom_type == "Polygon":
                railings.append(polygon)
    if railings:
        occupied = unary_union(railings)
        if (
            occupied.bounds[1] < ISSUE_LOCATION_CM[1] - 1000
            and occupied.distance(Point(ISSUE_LOCATION_CM)) < 500
        ):
            return occupied
    step = float(survey["step_cm"])
    if not 0 < step <= 5:
        raise ValueError("the ramp survey needs a grid spacing of 5 cm or less")
    half = step / 2
    hits = [
        (round(x * 100, 6), round(y * 100, 6))
        for x, y, samples in survey["rows"]
        if any(mesh and "railing" in mesh.lower() for _, mesh, _, _ in samples)
    ]
    if not hits or min(y for _, y in hits) >= ISSUE_LOCATION_CM[1] - 1000:
        raise ValueError("insufficient railing hits for both ends of the ramp crossing")
    cells = [box(x - half, y - half, x + half, y + half) for x, y in hits]
    occupied = unary_union(cells)
    parts = list(occupied.geoms) if occupied.geom_type == "MultiPolygon" else [occupied]
    return unary_union([part.convex_hull for part in parts])


def clear_path(start, end, occupied):
    import networkx as nx
    from shapely.geometry import LineString

    polygons = (
        list(occupied.geoms) if occupied.geom_type == "MultiPolygon" else [occupied]
    )
    vertices = list(
        dict.fromkeys(v for obj in polygons for v in obj.exterior.coords[:-1])
    )
    graph = nx.Graph()
    graph.add_nodes_from([start, end, *vertices])
    blocked = occupied.buffer(-1e-5)
    for a, b in itertools.combinations(graph, 2):
        if not LineString([a, b]).intersects(blocked):
            graph.add_edge(a, b, weight=math.dist(a, b))
    return nx.shortest_path(graph, start, end, weight="weight")


def correction_for_ramp(doc, footprint, clearance):
    from shapely.geometry import LineString, Point
    from shapely.ops import nearest_points

    if not math.isfinite(clearance) or clearance < CAPSULE_RADIUS_CM:
        raise ValueError(f"clearance must be at least {CAPSULE_RADIUS_CM:.0f} cm")
    level = doc["map"].rsplit("/", 1)[-1].split(".", 1)[0]
    if level != "Small_City_LVL":
        raise ValueError(f"expected Small_City_LVL, got {level!r}")
    result = {"map": level, "lanes": [], "nodes": []}
    center = Point(ISSUE_LOCATION_CM)
    occupied = footprint.buffer(clearance, join_style="mitre")
    for graph in doc["zone_graphs"]:
        for lane in graph["lanes"]:
            if not {"Pedestrian", "Crosswalk"}.issubset(lane["tags"]):
                continue
            endpoints = [point["pos"] for point in lane["points"]]
            line = LineString(endpoints)
            if (
                not line.intersects(footprint)
                or line.intersection(footprint).distance(center) > 500
            ):
                continue
            if len(endpoints) != 2:
                raise ValueError(f"crosswalk {lane['index']} no longer has two points")
            path_endpoints = []
            for position in endpoints:
                xy = tuple(position[:2])
                point = Point(xy)
                if occupied.contains(point):
                    target = nearest_points(point, occupied.boundary)[1]
                    delta = [target.x - xy[0], target.y - xy[1]]
                    if math.hypot(*delta) > 25.0:
                        raise ValueError(
                            f"crosswalk {lane['index']} needs a larger endpoint move"
                        )
                    result["nodes"].append(
                        {"actor": graph["actor"], "expected": position, "offset": delta}
                    )
                    xy = (target.x, target.y)
                path_endpoints.append(xy)
            route = clear_path(*path_endpoints, occupied)
            corrected = LineString(route)
            length = corrected.length
            if corrected.distance(footprint) < clearance - 1e-6:
                raise ValueError(
                    f"route for lane {lane['index']} has insufficient clearance"
                )
            waypoints = []
            distance = 0.0
            for i, point in enumerate(route[1:-1], start=1):
                distance += math.dist(route[i - 1], point)
                fraction = distance / length
                z = endpoints[0][2] + (endpoints[1][2] - endpoints[0][2]) * fraction
                waypoints.append([*point, z])
            if not waypoints:
                raise ValueError(f"crosswalk {lane['index']} needs a waypoint")
            result["lanes"].append(
                {
                    "actor": graph["actor"],
                    "index": lane["index"],
                    "endpoints": endpoints,
                    "waypoints": waypoints,
                }
            )
            print(
                f"Lane {lane['index']}: {line.intersection(footprint).length:.1f} cm of collision, "
                f"corrected clearance {corrected.distance(footprint):.1f} cm, "
                f"length {line.length:.1f} to {corrected.length:.1f} cm"
            )
    if len(result["lanes"]) != 2:
        raise ValueError("expected one obstructed pair of ramp crosswalk lanes")
    return result


def selftest() -> int:
    from shapely.geometry import LineString, box

    x, y = ISSUE_LOCATION_CM
    footprint = box(x - 300, y - 360, x + 50, y - 220)
    first = [[x - 5, y - 190, 71], [x + 180, y - 1400, 73]]
    last = [[x + 100, y - 1400, 73], [x - 70, y - 195, 71]]
    lanes = [
        {
            "index": index,
            "tags": ["Pedestrian", "Crosswalk"],
            "points": [{"pos": position} for position in endpoints],
        }
        for index, endpoints in enumerate((first, last))
    ]
    for index, lane in enumerate(lanes[:]):
        slot = index
        connection = dict(lane, index=index + 2, tags=["Pedestrian"])
        anchor = lane["points"][slot]["pos"]
        tail = {"pos": [anchor[0], anchor[1] + 75, anchor[2]]}
        connection["points"] = (
            [tail, {"pos": anchor}] if slot == 0 else [{"pos": anchor}, tail]
        )
        lane["links"] = [
            {"dest": index + 2, "type": "Incoming" if slot == 0 else "Outgoing"}
        ]
        connection["links"] = [
            {"dest": index, "type": "Outgoing" if slot == 0 else "Incoming"}
        ]
        lanes.append(connection)
    doc = {
        "map": "Small_City_LVL",
        "zone_graphs": [{"actor": "Synthetic", "lanes": lanes}],
    }
    corrections = correction_for_ramp(doc, footprint, DEFAULT_CLEARANCE_CM)
    apply_lane_corrections(doc, corrections)
    assert len(corrections["lanes"]) == len(corrections["nodes"]) == 2, corrections
    for lane in corrections["lanes"]:
        start, end = lane["endpoints"]
        moves = {
            tuple(node["expected"]): node["offset"] for node in corrections["nodes"]
        }
        endpoints = []
        for point in (start, end):
            px, py, pz = point
            dx, dy = moves.get(tuple(point), (0.0, 0.0))
            endpoints.append([px + dx, py + dy, pz])
        route = LineString([endpoints[0], *lane["waypoints"], endpoints[1]])
        assert route.distance(footprint) >= DEFAULT_CLEARANCE_CM - 1e-6, route
        assert lanes[lane["index"]]["points"] == [{"pos": start}, {"pos": end}]
    for clearance, message in (
        (100.0, "larger endpoint move"),
        (10.0, "at least 34 cm"),
    ):
        try:
            correction_for_ramp(doc, footprint, clearance)
        except ValueError as error:
            assert message in str(error), error
        else:
            raise AssertionError(f"invalid clearance accepted: {clearance}")
    print("crosswalk selftest passed")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("zonegraph", type=Path, nargs="?")
    parser.add_argument(
        "footprint",
        type=Path,
        nargs="?",
        help="collision survey JSON or footprint WKT in Unreal centimeters",
    )
    parser.add_argument(
        "--clearance",
        type=float,
        default=DEFAULT_CLEARANCE_CM,
        help="pedestrian clearance in centimeters",
    )
    parser.add_argument(
        "--merge", type=Path, help="merge into an existing lane correction file"
    )
    parser.add_argument("-o", "--output", type=Path)
    parser.add_argument("--selftest", action="store_true")
    args = parser.parse_args()
    try:
        import networkx as nx
        from shapely.errors import GEOSException
    except ImportError:
        parser.error(
            "install the geometry dependencies with pip install shapely networkx"
        )
    if args.selftest:
        return selftest()
    if not args.zonegraph or not args.footprint or not args.output:
        parser.error("zonegraph, footprint, and --output are required")
    try:
        doc = load_json_any(args.zonegraph)
        footprint = load_footprint(args.footprint)
        if (
            footprint.geom_type not in {"Polygon", "MultiPolygon"}
            or footprint.is_empty
            or not footprint.is_valid
        ):
            raise ValueError("footprint must contain valid collision polygons")
        corrections = correction_for_ramp(doc, footprint, args.clearance)
        if args.merge:
            existing = load_json_any(args.merge)
            apply_lane_corrections(doc, existing)
            corrections["lanes"] = existing["lanes"] + corrections["lanes"]
            corrections["nodes"] = existing.get("nodes", []) + corrections["nodes"]
            doc = load_json_any(args.zonegraph)
        apply_lane_corrections(doc, corrections)
        args.output.write_text(
            json.dumps(corrections, indent=2) + "\n", encoding="utf-8"
        )
    except (
        OSError,
        TypeError,
        ValueError,
        KeyError,
        nx.NetworkXNoPath,
        GEOSException,
    ) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
