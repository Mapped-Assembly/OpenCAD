from __future__ import annotations

import argparse
import runpy
import sys
from pathlib import Path

from opencad.runtime import RuntimeContext, get_default_context, set_default_context
from opencad.kernel.core.backend_factory import BackendUnavailableError, create_backend
from opencad.turntable import (
    DEFAULT_DEFLECTION,
    DEFAULT_FPS,
    DEFAULT_FRAMES,
    DEFAULT_HEIGHT,
    DEFAULT_WIDTH,
    SUPPORTED_FORMATS,
    TurntableOptions,
    resolve_format,
)


def _add_backend_argument(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--backend",
        default="auto",
        choices=["auto", "occt", "analytic"],
        help="Geometry backend (auto prefers OCCT; STEP/STL export requires OCCT)",
    )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="opencad", description="OpenCAD headless CLI")
    subparsers = parser.add_subparsers(dest="command", required=True)

    build_parser = subparsers.add_parser("build", help="Rebuild a feature tree JSON in-process")
    build_parser.add_argument("model", help="Input model JSON file")
    build_parser.add_argument("--output", help="Output JSON path")
    build_parser.add_argument("--continue-on-error", action="store_true", help="Continue rebuild after failed nodes")
    build_parser.add_argument(
        "--id-strategy",
        default="readable",
        choices=["readable", "uuid"],
        help="Shape ID strategy for rebuild-created shapes",
    )
    _add_backend_argument(build_parser)
    build_parser.set_defaults(func=_cmd_build)

    run_parser = subparsers.add_parser("run", help="Run a Python script with the opencad fluent API")
    run_parser.add_argument("script", help="Python script path")
    run_parser.add_argument("--export", help="Optional STEP, STP, or STL output path")
    run_parser.add_argument("--tree-output", help="Optional path to write resulting feature tree JSON")
    run_parser.add_argument(
        "--id-strategy",
        default="readable",
        choices=["readable", "uuid"],
        help="Shape ID strategy for script execution",
    )
    _add_turntable_arguments(run_parser)
    _add_backend_argument(run_parser)
    run_parser.set_defaults(func=_cmd_run)

    import_parser = subparsers.add_parser("import", help="Import an external engineering description")
    import_formats = import_parser.add_subparsers(dest="import_format", required=True)
    urdf_parser = import_formats.add_parser("urdf", help="Import a local URDF robot assembly")
    urdf_parser.add_argument("source", help="Local robot.urdf input")
    urdf_parser.add_argument("--output", help="Output typed OpenCAD robot JSON")
    urdf_parser.add_argument("--asset-root", help="Local root for relative and package mesh assets")
    urdf_parser.add_argument(
        "--package-map", action="append", default=[], metavar="PACKAGE=PATH",
        help="Resolve ROS package URIs against an explicit local folder; repeat as needed",
    )
    urdf_parser.add_argument(
        "--allow-missing-assets", action="store_true",
        help="Preserve missing asset references and emit warnings instead of failing",
    )
    urdf_parser.set_defaults(func=_cmd_import_urdf)

    export_parser = subparsers.add_parser("export", help="Export a structured engineering description")
    export_formats = export_parser.add_subparsers(dest="export_format", required=True)
    urdf_export = export_formats.add_parser("urdf", help="Export a typed OpenCAD robot JSON to URDF")
    urdf_export.add_argument("source", help="OpenCAD typed robot JSON or import result JSON")
    urdf_export.add_argument("--output", required=True, help="Destination robot.urdf file")
    urdf_export.add_argument("--meshes-dir", default="meshes", help="Portable relative mesh directory")
    urdf_export.set_defaults(func=_cmd_export_urdf)

    ros_export = export_formats.add_parser("ros-package", help="Export ROS 2 package and OI asset")
    ros_export.add_argument("source", help="Canonical OpenCAD robot JSON or imported URDF envelope")
    ros_export.add_argument("--output", required=True, help="New ROS package directory")
    ros_export.add_argument("--package-name", help="Explicit ROS snake_case package name")
    ros_export.add_argument("--no-oi", action="store_true", help="Skip OpenIndustries geometry asset")
    ros_export.set_defaults(func=_cmd_export_ros_package)

    return parser


def _add_turntable_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--turntable",
        help="Optional rotating preview output path (.gif or .mp4); requires the OCCT backend",
    )
    parser.add_argument(
        "--turntable-format",
        choices=list(SUPPORTED_FORMATS),
        help="Override the turntable format inferred from the output extension",
    )
    parser.add_argument(
        "--turntable-frames",
        type=int,
        default=DEFAULT_FRAMES,
        help=f"Frames in one full revolution (default: {DEFAULT_FRAMES})",
    )
    parser.add_argument(
        "--turntable-fps",
        type=int,
        default=DEFAULT_FPS,
        help=f"Playback rate in frames per second (default: {DEFAULT_FPS})",
    )
    parser.add_argument(
        "--turntable-size",
        default=f"{DEFAULT_WIDTH}x{DEFAULT_HEIGHT}",
        help=f"Frame size as WIDTHxHEIGHT (default: {DEFAULT_WIDTH}x{DEFAULT_HEIGHT})",
    )
    parser.add_argument(
        "--turntable-deflection",
        type=float,
        default=DEFAULT_DEFLECTION,
        help=f"Tessellation tolerance; lower is finer (default: {DEFAULT_DEFLECTION})",
    )


def _parse_size(value: str) -> tuple[int, int]:
    width, separator, height = value.lower().partition("x")
    if not separator or not width.strip().isdigit() or not height.strip().isdigit():
        raise ValueError(f"Invalid --turntable-size '{value}'. Use WIDTHxHEIGHT, for example 640x480.")
    return int(width), int(height)


def _turntable_options(args: argparse.Namespace) -> TurntableOptions:
    width, height = _parse_size(args.turntable_size)
    return TurntableOptions(
        frames=args.turntable_frames,
        fps=args.turntable_fps,
        width=width,
        height=height,
        deflection=args.turntable_deflection,
    )


def _cmd_build(args: argparse.Namespace) -> int:
    backend = create_backend(args.backend, id_strategy=args.id_strategy)
    context = RuntimeContext(id_strategy=args.id_strategy, backend=backend)
    context.load_tree_json(args.model)
    tree = context.rebuild_tree(continue_on_error=args.continue_on_error)

    output_path = args.output
    if not output_path:
        input_path = Path(args.model)
        output_path = str(input_path.with_suffix(".built.json"))

    context.save_tree_json(output_path)
    print(f"Rebuilt tree '{tree.root_id}' with {len(tree.nodes)} nodes -> {output_path}")
    return 0


def _cmd_run(args: argparse.Namespace) -> int:
    export_format = _export_format(args.export) if args.export else None

    # Resolve turntable settings before running the script so a bad extension
    # or size is reported immediately rather than after the model is built.
    turntable_format = resolve_format(args.turntable, args.turntable_format) if args.turntable else None
    turntable_options = _turntable_options(args) if args.turntable else None
    if args.turntable and args.backend == "analytic":
        raise BackendUnavailableError(
            "The analytic backend cannot tessellate geometry, so it cannot render a turntable. "
            "Use --backend occt and install it with: uv sync --extra occt"
        )

    backend = create_backend(
        args.backend,
        id_strategy=args.id_strategy,
        require_native=bool(args.export) or bool(args.turntable),
    )
    context = RuntimeContext(id_strategy=args.id_strategy, backend=backend)
    set_default_context(context)

    script_path = Path(args.script)
    if not script_path.exists():
        raise FileNotFoundError(f"Script not found: {script_path}")

    script_directory = str(script_path.resolve().parent)
    added_script_directory = script_directory not in sys.path
    if added_script_directory:
        sys.path.insert(0, script_directory)
    modules_before = set(sys.modules)
    local_names = {
        path.stem if path.is_file() else path.name
        for path in Path(script_directory).iterdir()
        if path.suffix == ".py" or (path.is_dir() and (path / "__init__.py").exists())
    }
    shadowed_modules = {
        name: module for name, module in list(sys.modules.items())
        if name.split(".")[0] in local_names
    }
    for name in shadowed_modules:
        sys.modules.pop(name, None)
    try:
        runpy.run_path(str(script_path), run_name="__main__")
    finally:
        # Project-local imports must not leak into the next in-process run.
        # Two models can both have a "components" package with different files.
        for name in (set(sys.modules) - modules_before) | shadowed_modules.keys():
            source = getattr(sys.modules.get(name), "__file__", None)
            if source and Path(source).resolve().is_relative_to(script_directory):
                sys.modules.pop(name, None)
        sys.modules.update(shadowed_modules)
        if added_script_directory:
            sys.path.remove(script_directory)

    current = get_default_context()
    if args.export:
        if not current.last_shape_id:
            raise RuntimeError(f"No shape was produced by the script, cannot export {export_format.upper()}.")
        if export_format == "stl":
            current.export_stl(current.last_shape_id, args.export)
        else:
            current.export_step(current.last_shape_id, args.export)
        print(f"Exported {export_format.upper()} to {args.export}")

    if args.turntable:
        if not current.last_shape_id:
            raise RuntimeError("No shape was produced by the script, cannot render a turntable.")
        current.export_turntable(
            current.last_shape_id,
            args.turntable,
            fmt=turntable_format,
            options=turntable_options,
        )
        print(f"Rendered {turntable_format.upper()} turntable to {args.turntable}")

    if args.tree_output:
        current.save_tree_json(args.tree_output)
        print(f"Wrote tree JSON to {args.tree_output}")

    print(f"Script completed. Nodes: {len(current.tree.nodes)}")
    return 0


def _cmd_import_urdf(args: argparse.Namespace) -> int:
    """Write a loss-aware OpenCAD robot document from one local URDF."""
    from opencad.robotics import import_urdf

    package_roots: dict[str, Path] = {}
    for mapping in args.package_map:
        package, separator, path = mapping.partition("=")
        if not separator or not package or not path or package in package_roots:
            raise ValueError(f"Invalid or duplicated --package-map {mapping!r}; use PACKAGE=PATH.")
        package_roots[package] = Path(path)

    result = import_urdf(
        args.source,
        asset_root=args.asset_root,
        package_roots=package_roots,
        require_assets=not args.allow_missing_assets,
    )
    destination = Path(args.output) if args.output else Path(args.source).with_suffix(".opencad.json")
    destination.write_text(result.model_dump_json(indent=2), encoding="utf-8")
    print(f"Imported {result.robot.name}: {len(result.robot.links)} links, "
          f"{len(result.robot.joints)} joints -> {destination}")
    for warning in result.warnings:
        print(f"WARNING: {warning}", file=sys.stderr)
    return 0


def _cmd_export_urdf(args: argparse.Namespace) -> int:
    """Export a canonical typed OpenCAD robot JSON to URDF and mesh assets."""
    from opencad.robotics import RobotDescription, URDFImportResult, export_urdf

    source = Path(args.source)
    import json

    data = json.loads(source.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("OpenCAD robot JSON must be a JSON object.")
    if "links" in data and "assembly" in data:
        robot = RobotDescription.model_validate(data)
    elif "robot" in data:
        # Accept Issue #2's URDFImportResult and generated provenance sidecars.
        robot = URDFImportResult.model_validate(data).robot
    else:
        raise ValueError("Expected a RobotDescription or URDFImportResult JSON document.")
    result = export_urdf(robot, args.output, meshes_dir=args.meshes_dir)
    print(f"Exported URDF -> {result.urdf_path}")
    print(f"Exported OpenCAD manifest -> {result.manifest_path}")
    for path in result.mesh_paths:
        print(f"Exported mesh -> {path}")
    for warning in result.warnings:
        print(f"WARNING: {warning}", file=sys.stderr)
    return 0


def _cmd_export_ros_package(args: argparse.Namespace) -> int:
    """Export a portable ROS package and optional OpenIndustries asset."""
    import json

    from opencad.robotics import RobotDescription, URDFImportResult, export_ros_package
    data = json.loads(Path(args.source).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("Expected an OpenCAD JSON robot document.")
    if "links" in data and "assembly" in data:
        robot = RobotDescription.model_validate(data)
    elif "robot" in data:
        robot = URDFImportResult.model_validate(data).robot
    else:
        raise ValueError("Expected RobotDescription or URDFImportResult JSON.")
    result = export_ros_package(robot, args.output, package_name=args.package_name,
                                include_oi=not args.no_oi)
    print(f"ROS package: {result.package_directory}")
    print(f"URDF: {result.urdf_path}")
    print(f"Handoff: {result.manifest_path}")
    if result.oi_asset_path:
        print(f"OpenIndustries asset: {result.oi_asset_path}")
    for warning in result.warnings:
        print(f"WARNING: {warning}", file=sys.stderr)
    return 0


def _export_format(filepath: str) -> str:
    suffix = Path(filepath).suffix.lower()
    if suffix in {".step", ".stp"}:
        return "step"
    if suffix == ".stl":
        return "stl"
    raise ValueError("Unsupported export format. Use a .step, .stp, or .stl destination.")


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
