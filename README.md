# OpenCAD

OpenCAD lets you build parametric parts and assemblies in Python, export STEP and STL files, and inspect models in a browser.

[![formacad](https://img.shields.io/pypi/v/formacad?label=formacad)](https://pypi.org/project/formacad/)
[![Python](https://img.shields.io/badge/python-3.10%2B-blue)](https://pypi.org/project/formacad/)
[![opencad-viewport](https://img.shields.io/npm/v/opencad-viewport?label=opencad-viewport&logo=npm)](https://www.npmjs.com/package/opencad-viewport)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)

[Quickstart](#quickstart) · [AI agents](#ai-agents) · [Browser app](#browser-app) · [Robotics](#robotics) · [Documentation](#documentation)

[![The M90 brushless motor opens along its shaft to reveal the rotor, stator, and cooling jacket.](docs/m90/assets/M90.webp)](docs/m90/cad/M90.stl)

**[Explore the M90 motor in 3D](docs/m90/cad/M90.stl)** · [STEP assembly](docs/m90/cad/M90.step?raw=true) · [Python source](docs/m90/cad/motor.py) · [Offline explorer](docs/m90/M90-Explorer.zip?raw=true)

Click the motor to rotate and zoom in GitHub’s 3D viewer. Expand a component for three views, its STL file, and the Python source.

<details>
<summary><strong>01 · Front shield</strong> — 6 vents</summary>

<img width="32%" alt="Front shield, oblique view" src="docs/m90/assets/0-0.webp"> <img width="32%" alt="Front shield, side view" src="docs/m90/assets/0-1.webp"> <img width="32%" alt="Front shield, opposite view" src="docs/m90/assets/0-2.webp">

The pilot flange centers the motor on its mount. The bearing supports the output shaft.

[Inspect front shield in 3D](docs/m90/cad/01-shield.stl) · [View the source](docs/m90/cad/motor.py#L85-L100)

</details>

<details>
<summary><strong>02 · Output shaft</strong> — 12 mm diameter</summary>

<img width="32%" alt="Output shaft, oblique view" src="docs/m90/assets/1-0.webp"> <img width="32%" alt="Output shaft, side view" src="docs/m90/assets/1-1.webp"> <img width="32%" alt="Output shaft, opposite view" src="docs/m90/assets/1-2.webp">

The slot near the tip holds a key that transfers torque to a pulley or coupling.

[Inspect output shaft in 3D](docs/m90/cad/02-shaft.stl) · [View the source](docs/m90/cad/motor.py#L102-L107)

</details>

<details>
<summary><strong>03 · Rotor</strong> — 10 magnets</summary>

<img width="32%" alt="Rotor, oblique view" src="docs/m90/assets/2-0.webp"> <img width="32%" alt="Rotor, side view" src="docs/m90/assets/2-1.webp"> <img width="32%" alt="Rotor, opposite view" src="docs/m90/assets/2-2.webp">

Ten curved permanent magnets surround the hub. They form five pole pairs, so the drive completes five electrical cycles per shaft revolution.

[Inspect rotor in 3D](docs/m90/cad/03-rotor.stl) · [View the source](docs/m90/cad/motor.py#L109-L114)

</details>

<details>
<summary><strong>04 · Stator</strong> — 12 winding groups</summary>

<img width="32%" alt="Stator, oblique view" src="docs/m90/assets/3-0.webp"> <img width="32%" alt="Stator, side view" src="docs/m90/assets/3-1.webp"> <img width="32%" alt="Stator, opposite view" src="docs/m90/assets/3-2.webp">

The copper windings wrap around twelve stationary teeth. The inner faces of the teeth sit 0.7 mm from the rotor magnets. The three phases create a rotating magnetic field.

[Inspect stator in 3D](docs/m90/cad/04-stator.stl) · [View the source](docs/m90/cad/motor.py#L116-L125)

</details>

<details>
<summary><strong>05 · Cooling jacket</strong> — 48 fins</summary>

<img width="32%" alt="Cooling jacket, oblique view" src="docs/m90/assets/4-0.webp"> <img width="32%" alt="Cooling jacket, side view" src="docs/m90/assets/4-1.webp"> <img width="32%" alt="Cooling jacket, opposite view" src="docs/m90/assets/4-2.webp">

Fins increase the surface area available to cool the stator.

[Inspect cooling jacket in 3D](docs/m90/cad/05-jacket.stl) · [View the source](docs/m90/cad/motor.py#L127-L131)

</details>

<details>
<summary><strong>06 · Rear cover</strong> — Cable gland</summary>

<img width="32%" alt="Rear cover, oblique view" src="docs/m90/assets/5-0.webp"> <img width="32%" alt="Rear cover, side view" src="docs/m90/assets/5-1.webp"> <img width="32%" alt="Rear cover, opposite view" src="docs/m90/assets/5-2.webp">

The rear bearing supports the back of the shaft. The three phase leads pass through the cable gland.

[Inspect rear cover in 3D](docs/m90/cad/06-cover.stl) · [View the source](docs/m90/cad/motor.py#L132-L136)

</details>

<details>
<summary><strong>Rebuild the motor or explore offline</strong></summary>

Unzip the [offline explorer](docs/m90/M90-Explorer.zip?raw=true) and open `M90-Explorer.html` in a browser to inspect and save individual meshes.

To regenerate `M90.step` with OpenCAD and CadQuery, run these commands from the repository root.

```bash
python -m pip install .
python docs/m90/cad/motor.py
```

The STEP and STL files model each winding as a single solid. Only the renders show individual wire turns and phase leads. The design has not been validated for manufacturing.

</details>

<details>
<summary>More examples · Walking mech, gyroscope, and lab robot</summary>

<p align="center">
  <img src="docs/assets/mech-r0-walking.gif" width="32%" alt="Mech R0 walking motion preview" />
  <img src="docs/assets/gyroscope.gif" width="32%" alt="Gyroscope model" />
  <img src="docs/assets/desktop-lab-robot-operating-cycle.gif" width="32%" alt="Desktop lab robot simulated operating cycle" />
</p>

</details>

## Quickstart

With Python 3.10 or newer, install [`formacad`](https://pypi.org/project/formacad/). It includes the `opencad` Python module, command-line tool, and OCCT geometry backend. Local modeling needs no server or API key.

```bash
python -m pip install formacad
```

Save this as `flange.py`. It creates a 60 mm flange with a center bore and four mounting holes. Each `circle` takes a radius in millimeters.

```python
from opencad import Part, Sketch

profile = Sketch().circle(30).circle(10, subtract=True)
for center in [(22, 0), (0, 22), (-22, 0), (0, -22)]:
    profile.circle(2.5, center=center, subtract=True)

flange = Part().extrude(profile, depth=6)
```

Run these commands in the same directory to export the solid, its feature tree, a mesh, and a rotating preview.

```bash
opencad run flange.py --export flange.step --tree-output flange.json
opencad run flange.py --export flange.stl --turntable flange.gif
```

For MP4 previews, run `python -m pip install "formacad[video]"` and use `--turntable flange.mp4`. Run `opencad run --help` for all options.

## AI agents

Install the [create-cad-files skill](skills/create-cad-files/SKILL.md) for a compatible agent such as Claude Code, Codex, or OpenCode.

```bash
npx skills add Mapped-Assembly/OpenCAD --skill create-cad-files
```

Try the same part in plain language.

> Make a 60 mm diameter flange, 6 mm thick, with a 20 mm center bore and four evenly spaced 5 mm holes on a 44 mm bolt circle. Give me the Python source, STEP, and STL files.

## Browser app

With [uv](https://docs.astral.sh/uv/), Node.js, and pnpm 10 installed, run these commands in Bash from the repository root.

```bash
pnpm install --frozen-lockfile
pnpm --filter opencad-viewport build
./scripts/run_dev.sh
```

Open the [viewport](http://127.0.0.1:5173) or the [API docs](http://127.0.0.1:8000/docs). Press Ctrl+C to stop both services.

The viewport connects to the local API by default. See the [frontend settings](apps/opencad_viewport/.env.example) for mock data and the [backend settings](.env.example) for model providers. To embed the viewport in your own React app, see [opencad-viewport](packages/opencad-viewport/README.md).

## Robotics

The experimental [URDF Robot Workspace](docs/URDF_VIEWPORT.md) lets you inspect links and preview supported joint positions. It does not simulate forces or verify hardware safety.

- [Import URDF](docs/URDF_IMPORT.md) or [build a robot in Python and export URDF and STL](docs/URDF_EXPORT.md).
- [Define mechanism constraints](docs/ROBOT_CONSTRAINTS.md) and [check forward kinematics](docs/URDF_VERIFICATION.md).
- [Export a ROS 2 package and a static OpenIndustries asset](docs/ROS_OI_HANDOFF.md).

## Documentation

- [Development and testing](CONTRIBUTION.md) · [Architecture](ARCHITECTURE.md) · [Changelog](CHANGELOG.md)
- [Scene interactions](docs/SCENE_INTERACTIONS.md) · [Design artifacts for SimCorrect](docs/CAID_ARTIFACT_CONTRACT.md)
- [Deployment](PRODUCTION.md) · [Security](SECURITY.md) · [Apache 2.0 license](LICENSE)

<details>
<summary>Cite OpenCAD</summary>

```bibtex
@software{mapped_assembly_opencad_2026,
  author = {{Mapped Assembly}},
  title = {OpenCAD: Modular CAD for parametric, programmable, and AI-assisted design},
  year = {2026},
  url = {https://github.com/Mapped-Assembly/OpenCAD},
  note = {Open-source software}
}
```

</details>
