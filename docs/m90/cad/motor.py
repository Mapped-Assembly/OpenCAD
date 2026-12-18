"""M90 brushless motor | OpenCAD + CadQuery, dimensions in mm.

Run with Python after installing formacad. The STEP contains the assembled
design study, with windings represented by copper envelopes. Individual wire
turns, pigtails and printed markings are viewer details. This model is for
exploring geometry, not a manufacturing or electrical specification.
"""
from __future__ import annotations

from math import cos, radians, sin
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
from opencad import Part, RuntimeContext, Sketch, use_default_context
from opencad.kernel.core.occt_backend import OcctBackend

Point = tuple[float, float, float]
Component = tuple[int, str, str, cq.Shape, int, float]
AXIS: Point = (0, 0, 1)
ZERO: Point = (0, 0, 0)
POLES = 10
SLOTS = 12
SHAFT_RADIUS = 6.0
PALETTE = dict(silver="c2c7cf", steel="838990", bright="ebedef", carbon="292c31",
               iron="555960", copper="dd641e", dark="15171a", orange="ff570e",
               magnet="9b9fa2", seal="24262b", brass="bb8b4a")


def turned(outer: float, inner: float, length: float, z: float,
           bevel: float = 0.24, holes: tuple[int, float, float, float] | None = None) -> cq.Shape:
    """Build a turned blank with an optional bolt circle using OpenCAD's OCCT kernel."""
    profile = Sketch().circle(outer)
    if inner:
        profile.circle(inner, subtract=True)
    if holes:
        count, pitch, radius, phase = holes
        for i in range(count):
            angle = radians(phase + i * 360 / count)
            profile.circle(radius, center=(pitch * cos(angle), pitch * sin(angle)), subtract=True)
    part = Part().extrude(profile, depth=length)
    if bevel:
        part.chamfer(edges="all", distance=bevel)
    with TemporaryDirectory() as folder:
        path = str(Path(folder) / "blank.step")
        part.export_step(path)
        return cq.importers.importStep(path).val().translate((0, 0, z))


def block(x: float, y: float, z: float, at: Point, bevel: float = 0) -> cq.Shape:
    """Make a rectangular detail centered on the specified point."""
    box = cq.Workplane().box(x, y, z)
    if bevel:
        box = box.edges().chamfer(bevel)
    return box.val().translate(at)


def arc_band(ri: float, ro: float, angle: float, length: float, z: float) -> cq.Shape:
    """Form a sector bounded by concentric circular arcs."""
    a = radians(angle / 2)
    c, s = cos(a), sin(a)
    return (cq.Workplane().moveTo(ri*c, -ri*s).lineTo(ro*c, -ro*s)
            .threePointArc((ro, 0), (ro*c, ro*s)).lineTo(ri*c, ri*s)
            .threePointArc((ri, 0), (ri*c, -ri*s)).close().extrude(length)
            .edges().chamfer(0.18).val().translate((0, 0, z)))


def socket() -> cq.Shape:
    """Make a recessed hex socket head on the positive Z axis."""
    return (cq.Workplane().circle(3.05).extrude(2.9).edges().chamfer(0.24)
            .faces(">Z").workplane().polygon(6, 3.2).cutBlind(-1.65).val())


def motor() -> list[Component]:
    """Describe each unique solid once and give its circular pattern."""
    parts: list[Component] = []

    def put(group: int, name: str, finish: str, shape: cq.Shape,
            count: int = 1, phase: float = 0.0) -> None:
        """Store a validated component and its repeat count."""
        if not shape.isValid() or shape.Volume() <= 0:
            raise ValueError(name)
        parts.append((group, name, finish, shape, count, phase))

    face = turned(44, 13, 8, 32, 0.65, (6, 38, 2, 0))
    for i in range(6):
        a = radians(60*i)
        seat = cq.Solid.makeCylinder(3.55, 4, (38*cos(a), 38*sin(a), 36.6))
        vent = (cq.Workplane().center(26.4, 0).slot2D(16, 6.4, 90).extrude(10)
                .val().translate((0, 0, 31)).rotate(ZERO, AXIS, 30 + 60*i))
        face = face.cut(seat, vent)
    face = cq.Workplane(obj=face).faces(">Z").edges().filter(lambda edge: edge.Length() < 30).chamfer(0.23).val()
    put(0, "Ventilated front shield", "silver", face)
    put(0, "Socket cap", "carbon", socket().translate((38, 0, 36.6)), 6)
    put(0, "Pilot flange", "bright", turned(19.8, 13, 3, 40, 0.42))
    put(0, "Outer race", "steel", turned(13, 11, 9, 33.5))
    put(0, "Bearing seal", "dark", turned(11, 8.5, 8, 34))
    put(0, "Inner race", "bright", turned(8.5, SHAFT_RADIUS, 9, 33.5))
    put(0, "Face trim", "steel", turned(33.7, 33.1, 0.16, 40, 0.04))
    put(0, "Perimeter trim", "bright", turned(44.15, 44, 1.3, 34, 0.05))

    shaft = turned(SHAFT_RADIUS, 0, 119, -38, 0.65)
    keyway = (cq.Workplane("XZ").center(0, 68).slot2D(21, 3.6, 90)
              .extrude(4).val().translate((0, 8.25, 0)))
    shaft = shaft.cut(keyway, cq.Solid.makeCylinder(1.65, 9, (0, 0, 73)))
    put(1, "Output shaft", "bright", shaft)
    put(1, "Shoulder", "steel", turned(8.2, SHAFT_RADIUS, 4, 23))

    put(2, "Rotor hub", "iron", turned(15.6, 6, 44, -22, 0.44, (6, 11.4, 2.05, 0)))
    put(2, "Permanent magnet", "magnet", arc_band(15.6, 18.9, 360/POLES-2, 40, -20), POLES)
    for z in (-22, 20):
        put(2, f"Band {z}", "carbon", turned(19, 15.6, 2, z))
    put(2, "Rotor collar", "bright", turned(9, 6, 1, 22, 0.18))
    put(2, "Timing mark", "orange", block(3, 1.4, 0.13, (14.5, 0, 22.065)), 1, 30)

    put(3, "Back iron", "iron", turned(37.9, 35.25, 44, -22))
    put(3, "Tooth", "steel", block(13.75, 5.3, 44, (28.875, 0, 0)).intersect(
        cq.Solid.makeCylinder(35.25, 44, (0, 0, -22))), SLOTS)
    put(3, "Pole shoe", "iron", arc_band(19.6, 22, 26, 44, -22), SLOTS)
    winding = (cq.Workplane("YZ").rect(10.6, 49.3).extrude(12.6)
               .edges("|X").fillet(4.5).faces(">X").workplane()
               .rect(5.5, 44.3).cutThruAll().val().translate((22.35, 0, 0)))
    put(3, "Winding envelope", "copper", winding, SLOTS)
    put(3, "Insulator", "dark", block(0.35, 10.7, 50, (22.175, 0, 0)).cut(
        block(1, 5.4, 44.2, (22.175, 0, 0))), SLOTS)

    put(4, "Jacket", "carbon", turned(41, 38, 64, -32, 0.38))
    put(4, "Cooling fin", "carbon", block(4.2, 2.15, 49, (42.9, 0, -1), 0.43), 48)
    put(4, "Front rim", "dark", turned(44, 41, 5, 27, 0.35))
    put(4, "Index band", "orange", turned(43.8, 41, 3.5, 23.5, 0.18))
    put(4, "Rear rim", "iron", turned(44, 41, 6, -32, 0.55))
    put(5, "Rear cover", "carbon", turned(43.8, 13, 8, -40, 0.8, (6, 38, 2, 0)))
    put(5, "Rear bolt", "steel", socket().rotate(ZERO, (1, 0, 0), 180).translate((38, 0, -40)), 6)
    put(5, "Rear bearing", "steel", turned(13, 6, 6, -38, 0.3))
    put(5, "Dust cap", "iron", turned(22, 0, 3, -43, 0.65))
    put(5, "Cable gland", "dark", block(12, 19, 8, (29, 0, -44), 1.2))
    return parts


def assemble(parts: list[Component]) -> cq.Assembly:
    """Pattern the solids and assign display colors for STEP export."""
    assembly = cq.Assembly(name="M90")
    for group, name, finish, shape, count, phase in parts:
        for i in range(count):
            loc = cq.Location(ZERO, AXIS, phase + i*360/count + (60 if group == 5 else 0))
            color = cq.Color("#" + PALETTE[finish])
            assembly.add(shape, loc=loc, color=color, name=f"{group+1}_{name}_{i+1}")
    return assembly


if __name__ == "__main__":
    with use_default_context(RuntimeContext(backend=OcctBackend())):
        assemble(motor()).export("M90.step")
