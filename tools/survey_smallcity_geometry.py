"""Read collision surfaces from Small City in the Unreal Editor Python commandlet."""

import json
import os
from pathlib import Path

import unreal


def collision_vertices(mesh):
    geometry, _, result = (
        unreal.GeometryScript_SceneUtils.copy_collision_meshes_from_object(
            mesh, unreal.DynamicMesh(), False
        )
    )
    if result != unreal.GeometryScriptOutcomePins.SUCCESS:
        return []
    _, positions, _ = geometry.get_all_vertex_positions(True)
    return unreal.GeometryScript_List.convert_vector_list_to_array(positions)


def loaded_actors(descriptors):
    for descriptor in descriptors:
        path = str(descriptor.actor_path)
        actor = unreal.find_object(None, path, unreal.Actor)
        if actor is None:
            unreal.load_package(str(descriptor.actor_package))
            actor = unreal.find_object(None, path, unreal.Actor)
        if actor is not None:
            yield actor


def capture_obstacles(actors, bounds, prefixes):
    obstacles = []
    mesh_vertices = {}
    for actor in actors:
        for component in actor.get_components_by_class(unreal.StaticMeshComponent):
            mesh = component.get_editor_property("static_mesh")
            if not mesh or not mesh.get_name().lower().startswith(prefixes):
                continue
            mesh_path = mesh.get_path_name()
            if mesh_path not in mesh_vertices:
                mesh_vertices[mesh_path] = collision_vertices(mesh)
            vertices = mesh_vertices[mesh_path]
            if not vertices:
                continue
            if isinstance(component, unreal.InstancedStaticMeshComponent):
                transforms = (
                    component.get_instance_transform(index, True)
                    for index in range(component.get_instance_count())
                )
            else:
                transforms = [component.get_world_transform()]
            for transform in transforms:
                if transform is None:
                    continue
                points = [
                    unreal.MathLibrary.transform_location(transform, point)
                    for point in vertices
                ]
                if any(
                    max(getattr(point, axis) for point in points)
                    < getattr(bounds.min, axis)
                    or min(getattr(point, axis) for point in points)
                    > getattr(bounds.max, axis)
                    for axis in ("x", "y", "z")
                ):
                    continue
                obstacles.append(
                    {
                        "mesh": mesh_path,
                        "vertices_cm": [
                            [point.x, point.y, point.z] for point in points
                        ],
                    }
                )
    return obstacles


def survey(world, output, x_range, y_range, z_range, step, obstacle_meshes):
    x_min, x_max = x_range
    y_min, y_max = y_range
    z_low, z_high = z_range
    bounds = unreal.Box(
        unreal.Vector(x_min - 100, y_min - 100, z_low - 100),
        unreal.Vector(x_max + 100, y_max + 100, z_high + 100),
    )
    bounds.is_valid = True
    partition = unreal.WorldPartitionBlueprintLibrary
    nearby = partition.get_intersecting_actor_descs(bounds)
    if not nearby:
        raise RuntimeError(
            f"No World Partition actor descriptors intersect {output.stem}"
        )

    guids = [actor.guid for actor in nearby]
    unreal.log(f"{output.stem} loading {len(guids)} nearby actor packages")
    partition.load_actors(guids)
    rows = []
    objects = [unreal.ObjectTypeQuery.ECC_WORLD_STATIC]
    temporary_queries = []
    try:
        actors = list(loaded_actors(nearby))
        obstacles = capture_obstacles(actors, bounds, obstacle_meshes)
        unreal.log(
            f"{output.stem} found {len(actors)} actors and captured {len(obstacles)} authored collision shapes"
        )

        # Some authored meshes disable collision on their instances. Query their
        # asset geometry in this editor world and restore the instance settings.
        for actor in actors:
            for component in actor.get_components_by_class(unreal.StaticMeshComponent):
                mesh = component.get_editor_property("static_mesh")
                if (
                    mesh
                    and mesh.get_name().lower().startswith(obstacle_meshes)
                    and not component.is_query_collision_enabled()
                ):
                    temporary_queries.append(
                        (component, component.get_collision_enabled())
                    )
                    component.set_collision_enabled(unreal.CollisionEnabled.QUERY_ONLY)
        unreal.log(f"{output.stem} enabled {len(temporary_queries)} obstacle queries")

        for sample_y in range(y_min, y_max + 1, step):
            for sample_x in range(x_min, x_max + 1, step):
                start = unreal.Vector(sample_x, sample_y, z_high)
                end = unreal.Vector(sample_x, sample_y, z_low)
                hits = []
                for trace_complex in (False, True):
                    hit = unreal.SystemLibrary.line_trace_single_for_objects(
                        world,
                        start,
                        end,
                        objects,
                        trace_complex,
                        [],
                        unreal.DrawDebugTrace.NONE,
                    )
                    if hit is not None:
                        _, _, _, _, _, impact, _, _, _, actor, component, *_ = (
                            hit.to_tuple()
                        )
                        mesh = (
                            component.get_editor_property("static_mesh")
                            if isinstance(component, unreal.StaticMeshComponent)
                            else None
                        )
                        hits.append(
                            [
                                impact.z / 100,
                                mesh.get_path_name() if mesh else None,
                                actor.get_actor_label() if actor else None,
                                component.get_name() if component else None,
                            ]
                        )
                highest = [max(hits, key=lambda hit: hit[0])] if hits else []
                rows.append([sample_x / 100, sample_y / 100, highest])
    finally:
        for component, collision in temporary_queries:
            component.set_collision_enabled(collision)
        partition.unload_actors(guids)

    hit_count = sum(bool(row[2]) for row in rows)
    if not obstacles and not any(
        hits
        and hits[0][1]
        and hits[0][1].rsplit("/", 1)[-1].lower().startswith(obstacle_meshes)
        for _, _, hits in rows
    ):
        raise RuntimeError(f"{output.stem} captured no authored obstacle geometry")
    output.write_text(
        json.dumps({"step_cm": step, "rows": rows, "obstacles": obstacles}),
        encoding="utf-8",
    )
    unreal.log(
        f"{output.stem} saved {hit_count} hits across {len(rows)} rays to {output}"
    )


def main():
    level = "/Game/Map/Small_City_LVL.Small_City_LVL"
    editor = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    if not editor.load_level(level):
        raise RuntimeError(f"Could not load {level}")
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
    if not world or world.get_name() != "Small_City_LVL":
        raise RuntimeError(f"Unexpected editor world {world}")

    default = Path(unreal.Paths.project_saved_dir()) / "CitySampleSurveys"
    path = Path(os.environ.get("CITYSAMPLE_SURVEY_OUTPUT", default))
    path.mkdir(parents=True, exist_ok=True)
    sites = (
        (
            24,
            (-27100, -26500),
            (-42900, -40950),
            (0, 350),
            5,
            ("sm_railing", "modular_rail_guard"),
        ),
        (
            23,
            (-74800, -72400),
            (-12200, -9800),
            (-150, 250),
            25,
            ("modular_median_end",),
        ),
    )
    failures = []
    for issue, *parameters in sites:
        try:
            survey(world, path / f"issue{issue}-collision-survey.json", *parameters)
        except (AttributeError, OSError, RuntimeError, TypeError, ValueError) as error:
            unreal.log_error(f"Issue {issue} survey failed: {error}")
            failures.append(error)
    if failures:
        raise RuntimeError(
            "One or more Small City geometry surveys failed"
        ) from failures[0]


if __name__ == "__main__":
    main()
