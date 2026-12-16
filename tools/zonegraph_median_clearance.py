#!/usr/bin/env python3
"""Create local ZoneGraph lane corrections from a measured median footprint.

The footprint uses Unreal coordinates in centimeters. Survey its boundary
with ground queries or scene geometry before running this tool. The output
preserves the input lane identities, endpoints, and connections.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import statistics
from copy import deepcopy
from pathlib import Path

from zonegraph_to_roadnetwork import (
    apply_lane_corrections,
    corrected_lane_points,
    load_json_any,
)

# The maximum spacing bounds the distance between the sampled path and any point on it.
MASS_SAMPLE_SPACING_CM = 5.0


def median_from_survey(survey, zonegraph=None):
    from shapely.geometry import MultiPoint

    # Use the location reported in Small City issue 23 to select one island nose.
    reference = (-73600, -11000)
    road_heights = []
    median_hits = []
    for x, y, hits in survey["rows"]:
        if not hits or math.dist((x * 100, y * 100), reference) > 350:
            continue
        z, mesh, *_ = hits[0]
        if not mesh or not all(math.isfinite(axis) for axis in (x, y, z)):
            continue
        mesh = mesh.lower()
        name = mesh.rsplit("/", 1)[-1].split(".", 1)[0]
        if name.startswith("sm_road_") and (
            "meshed_inter" in name or name.endswith("_road")
        ):
            road_heights.append(z * 100)
        if "modular_median_end" in mesh:
            median_hits.append((x * 100, y * 100, z * 100))

    authored = []
    for obstacle in survey.get("obstacles", []):
        if "modular_median_end" not in obstacle["mesh"].lower():
            continue
        vertices = obstacle["vertices_cm"]
        if len(vertices) < 4 or not all(
            math.isfinite(axis) for point in vertices for axis in point
        ):
            continue
        x, y, z = zip(*vertices, strict=True)
        shape = MultiPoint(list(zip(x, y, strict=True))).convex_hull
        if (
            shape.area > 0
            and math.dist((shape.centroid.x, shape.centroid.y), reference) <= 350
            and 6 <= max(z) - min(z) <= 30
        ):
            authored.extend(vertices)

    if len(road_heights) >= 8:
        elevation = statistics.median(road_heights)
    elif authored and zonegraph is not None:
        nearby_points = [
            z
            for graph in zonegraph["zone_graphs"]
            for lane in graph["lanes"]
            if "Vehicle" in lane["tags"]
            for point in lane["points"]
            for x, y, z in [point["pos"]]
            if math.dist((x, y), reference) <= 350
        ]
        if not nearby_points:
            raise ValueError(
                "the ZoneGraph lacks a road reference near the reported median"
            )
        elevation = statistics.median(nearby_points)
    else:
        raise ValueError(
            "collision survey lacks a road reference near the reported median"
        )

    if authored:
        footprint = MultiPoint(
            [(x, y) for x, y, z in authored if elevation - 15 <= z <= elevation + 40]
        ).convex_hull
        if not 6000 <= footprint.area <= 65000:
            raise ValueError(
                "the authored median nose has unexpected collision geometry"
            )
        return footprint, elevation
    samples = [(x, y) for x, y, z in median_hits if 6 <= z - elevation <= 30]
    footprint = MultiPoint(samples).convex_hull
    if len(samples) < 8 or not 6000 <= footprint.area <= 65000:
        raise ValueError("collision survey lacks a complete raised median nose")
    return footprint, elevation


def mass_lane_path(points):
    from shapely.geometry import LineString

    samples = [points[0]["pos"]]
    for start, end in itertools.pairwise(points):
        first, last = start["pos"], end["pos"]
        tangent_distance = math.dist(first, last) / 3.0
        second = [x + t * tangent_distance for x, t in zip(first, start["tangent"])]
        third = [x - t * tangent_distance for x, t in zip(last, end["tangent"])]
        control = [first, second, third, last]
        length_bound = 3.0 * max(
            math.dist(a, b) for a, b in itertools.pairwise(control)
        )
        steps = max(1, math.ceil(length_bound / MASS_SAMPLE_SPACING_CM))
        for step in range(1, steps + 1):
            t = step / steps
            u = 1.0 - t
            weights = [u**3, 3.0 * u * u * t, 3.0 * u * t * t, t**3]
            samples.append(
                [sum(w * x for w, x in zip(weights, axis)) for axis in zip(*control)]
            )
    return LineString(samples)


def outward_offsets(points, median, allowance, length_limit, direction):
    from shapely.geometry import Point

    lengths = [0.0]
    for a, b in itertools.pairwise(points):
        lengths.append(lengths[-1] + math.dist(a[:2], b[:2]))
    for index in range(1, len(points) - 1):
        ahead, behind = points[index + 1], points[index - 1]
        dx, dy = ahead[0] - behind[0], ahead[1] - behind[1]
        length = math.hypot(dx, dy)
        if length <= 0.01:
            continue
        distance_to_median = median.distance(Point(points[index][:2]))
        reach = max(0.0, 1.0 - distance_to_median / length_limit)
        end_fraction = min(
            1.0, lengths[index] / allowance, (lengths[-1] - lengths[index]) / allowance
        )
        weight = reach * reach * (3.0 - 2.0 * reach) * end_fraction
        yield index, direction * -dy / length * weight, direction * dx / length * weight


def correct_lanes(doc, median, elevation, clearance, maximum_shift, selected_lanes):
    from shapely.geometry import LineString

    corrections = {"map": doc["map"].rsplit("/", 1)[-1].split(".", 1)[0], "lanes": []}
    inspected = set()
    uncorrectable = []
    for graph in doc["zone_graphs"]:
        for lane in graph["lanes"]:
            index = lane["index"]
            if selected_lanes and index not in selected_lanes:
                continue
            if not {"Vehicle", "Intersection"}.issubset(lane["tags"]):
                continue
            inspected.add(index)
            points = [point["pos"] for point in lane["points"]]
            if len(points) < 2:
                continue
            lane_key = graph["actor"], index
            line = LineString(points)
            # The Mass Bézier control points lie within this distance of the raw path.
            control_reach = (
                max(math.dist(a, b) for a, b in itertools.pairwise(points)) / 3.0
            )
            curve_clearance = clearance + MASS_SAMPLE_SPACING_CM / 2.0
            if line.distance(median) > curve_clearance + control_reach:
                continue
            mass_path = mass_lane_path(lane["points"])
            if (
                line.distance(median) > clearance
                and mass_path.distance(median) > curve_clearance
            ):
                continue
            closest = mass_path.interpolate(mass_path.project(median.centroid))
            if abs(closest.z - elevation) > 100.0:
                continue
            reach = max(700.0, clearance * 10.0)
            normals = [
                tuple(outward_offsets(points, median, clearance, reach, direction))
                for direction in (1.0, -1.0)
            ]
            for step in range(1, math.ceil(maximum_shift / 5.0) + 1):
                shift = min(step * 5.0, maximum_shift)
                for offsets in normals:
                    candidate = {
                        i: [shift * dx, shift * dy]
                        for i, dx, dy in offsets
                        if math.hypot(shift * dx, shift * dy) > 0.0001
                    }
                    changed = corrected_lane_points(lane["points"], candidate, lane_key)
                    if (
                        LineString([point["pos"] for point in changed]).distance(median)
                        <= clearance
                        or mass_lane_path(changed).distance(median) <= curve_clearance
                    ):
                        continue
                    updates = [
                        {"index": i, "expected": points[i], "offset": offset}
                        for i, offset in candidate.items()
                    ]
                    corrections["lanes"].append(
                        {"actor": graph["actor"], "index": index, "points": updates}
                    )
                    break
                else:
                    continue
                break
            else:
                uncorrectable.append((graph["actor"], index))
    if selected_lanes - inspected:
        raise ValueError(
            f"driving junction lanes missing from export: {sorted(selected_lanes - inspected)}"
        )
    if uncorrectable:
        raise ValueError(
            f"median clearance needs a larger geometry change on {uncorrectable}"
        )
    return corrections


def selftest() -> None:
    from shapely.geometry import LineString, box

    points = [
        {"pos": [x, y, 0], "tangent": [1, 0, 0]}
        for x, y in ((-200, 0), (-60, 0), (0, 30), (60, 0), (200, 0))
    ]
    lane = {
        "index": 12,
        "tags": ["Vehicle", "Intersection"],
        "points": points,
        "links": [{"dest": 1}],
    }
    overpass = deepcopy(lane)
    overpass["index"] = 13
    for point in overpass["points"]:
        point["pos"][2] = 400
    doc = {
        "map": "/Game/Map/Test",
        "zone_graphs": [{"actor": "Graph", "lanes": [lane, overpass]}],
    }
    median = box(-25, -25, 25, 25)
    occupied = median.buffer(20)
    assert LineString([point["pos"][:2] for point in points]).intersects(occupied)

    corrections = correct_lanes(doc, median, 0, 20, 200, set())
    assert [entry["index"] for entry in corrections["lanes"]] == [12]
    apply_lane_corrections(doc, corrections)
    result = lane["points"]
    assert not LineString([point["pos"][:2] for point in result]).intersects(occupied)
    assert mass_lane_path(result).distance(median) > 20
    assert [result[0]["pos"], result[-1]["pos"]] == [
        points[0]["pos"],
        points[-1]["pos"],
    ]
    assert lane["links"] == [{"dest": 1}]
    assert result[-1]["s"] > 400
    assert all(math.isclose(math.hypot(*point["tangent"]), 1) for point in result)
    try:
        apply_lane_corrections(doc, corrections)
    except ValueError as error:
        assert "stale position" in str(error)
    else:
        raise AssertionError("stale correction was reapplied")

    rows = [
        [-736 + i / 4, -110 + j / 4, [[0.84, "Modular_Median_End_01"]]]
        for i in range(5)
        for j in range(5)
    ]
    rows += [
        [-737, -111 + i / 4, [[0.70, "SM_ROAD_01_meshed_inter"]]] for i in range(8)
    ]
    footprint, elevation = median_from_survey({"rows": rows})
    assert footprint.area == 10000 and elevation == 70
    authored = {
        "rows": [],
        "obstacles": [
            {
                "mesh": "Modular_Median_End_01",
                "vertices_cm": [
                    list(point)
                    for point in itertools.product(
                        (-73600, -73500), (-11000, -10900), (70, 84)
                    )
                ],
            }
        ],
    }
    lane_reference = {
        "zone_graphs": [
            {
                "lanes": [
                    {"tags": ["Vehicle"], "points": [{"pos": [-73700, -11000, 70]}]}
                ],
            }
        ]
    }
    footprint, elevation = median_from_survey(authored, lane_reference)
    assert footprint.area == 10000 and elevation == 70
    try:
        median_from_survey({"rows": rows[:25]})
    except ValueError as error:
        assert "lacks a road reference" in str(error)
    else:
        raise AssertionError("survey without a road reference was accepted")
    print(
        "Median clearance selftest passed. Endpoints, links, and the overpass are preserved."
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("zonegraph", type=Path, nargs="?")
    ap.add_argument(
        "footprint", type=Path, nargs="?", help="WKT polygon in Unreal centimeters"
    )
    ap.add_argument(
        "--survey", type=Path, help="Small City issue 23 collision survey JSON"
    )
    ap.add_argument(
        "--elevation",
        type=float,
        help="road elevation in Unreal centimeters",
    )
    ap.add_argument(
        "--lane",
        type=int,
        action="append",
        default=[],
        help="measure a given junction lane index",
    )
    ap.add_argument(
        "--clearance",
        type=float,
        help="lateral clearance in centimeters (110 for WKT, 180 for --survey)",
    )
    ap.add_argument(
        "--maximum-shift",
        type=float,
        default=200.0,
        help="maximum shift in centimeters",
    )
    ap.add_argument("-o", "--output", type=Path)
    args = ap.parse_args()
    try:
        from shapely import wkt
        from shapely.errors import GEOSException
    except ImportError:
        ap.error(
            "This geometry tool requires Shapely 2. Install it with pip install shapely."
        )
    if args.selftest:
        selftest()
        return 0
    if args.zonegraph is None or args.output is None:
        ap.error("zonegraph and --output are required")
    if args.survey is None and (args.footprint is None or args.elevation is None):
        ap.error("provide a footprint and --elevation or use --survey")
    if args.survey is not None and (
        args.footprint is not None or args.elevation is not None
    ):
        ap.error("--survey provides both the footprint and roadway elevation")
    clearance = args.clearance
    if clearance is None:
        clearance = 180.0 if args.survey else 110.0
    if not all(math.isfinite(value) for value in (clearance, args.maximum_shift)):
        ap.error("clearance, elevation, and shift must be finite")
    if min(clearance, args.maximum_shift) <= 0:
        ap.error("clearance and shift must be positive")
    try:
        doc = load_json_any(args.zonegraph)
        if args.survey:
            if doc["map"].rsplit("/", 1)[-1].split(".", 1)[0] != "Small_City_LVL":
                raise ValueError("the median collision survey targets Small_City_LVL")
            median, elevation = median_from_survey(load_json_any(args.survey), doc)
        else:
            median = wkt.loads(args.footprint.read_text(encoding="utf-8-sig"))
            elevation = args.elevation
        if not math.isfinite(elevation):
            raise ValueError("elevation must be finite")
        if median.geom_type != "Polygon" or not median.is_valid or median.is_empty:
            raise ValueError("footprint must be one valid nonempty polygon")
        corrections = correct_lanes(
            doc,
            median,
            elevation,
            clearance,
            args.maximum_shift,
            set(args.lane),
        )
        if args.survey and not corrections["lanes"]:
            raise ValueError(
                "no reported turn lane needs correction against the measured median"
            )
        apply_lane_corrections(doc, corrections)
        args.output.write_text(
            json.dumps(corrections, indent=2) + "\n", encoding="utf-8"
        )
    except (OSError, ValueError, KeyError, TypeError, GEOSException) as error:
        ap.error(str(error))
    if args.survey:
        print(
            f"Median footprint {median.area / 10000:.2f} m^2. Road elevation {elevation:.1f} cm."
        )
    print(f"Corrected {len(corrections['lanes'])} intersecting junction lanes.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
