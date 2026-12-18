# OpenCAD

A modular CAD system for parametric, programmable, and AI-assisted design

[![formacad](https://img.shields.io/pypi/v/formacad?label=formacad)](https://pypi.org/project/formacad/)
[![Python](https://img.shields.io/badge/python-3.10%2B-blue)](https://pypi.org/project/formacad/)
[![opencad-viewport](https://img.shields.io/npm/v/opencad-viewport?label=opencad-viewport&logo=npm)](https://www.npmjs.com/package/opencad-viewport)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)

[![The M90 brushless motor opens along its shaft to reveal the rotor, stator, and cooling jacket.](docs/m90/assets/M90.webp)](docs/m90/cad/M90.stl)

**[Explore the M90 motor in 3D](docs/m90/cad/M90.stl)** · [STEP assembly](docs/m90/cad/M90.step?raw=true) · [Python source](docs/m90/cad/motor.py) · [Offline explorer](docs/m90/M90-Explorer.zip?raw=true)

Click the motor to rotate and zoom in GitHub’s STL viewer. Expand a component below for three views, its own 3D model, and the Python code that defines it.

<details>
<summary><strong>01 · Front shield</strong> — 6 vents</summary>

<img width="32%" alt="Front shield, oblique view" src="docs/m90/assets/0-0.webp"> <img width="32%" alt="Front shield, side view" src="docs/m90/assets/0-1.webp"> <img width="32%" alt="Front shield, opposite view" src="docs/m90/assets/0-2.webp">

The pilot flange centers the motor on its mount. The bearing inside the flange supports the output shaft. Look for the six recessed fasteners around the rim.

[Inspect front shield in 3D](docs/m90/cad/01-shield.stl) · [View the source](docs/m90/cad/motor.py#L85-L91)

```python
face = turned(44, 13, 8, 32, 0.65, (6, 38, 2, 0))
for i in range(6):
    a = radians(60*i)
    seat = cq.Solid.makeCylinder(3.55, 4, (38*cos(a), 38*sin(a), 36.6))
    vent = (cq.Workplane().center(26.4, 0).slot2D(16, 6.4, 90).extrude(10)
            .val().translate((0, 0, 31)).rotate(ZERO, AXIS, 30 + 60*i))
    face = face.cut(seat, vent)
```

</details>

<details>
<summary><strong>02 · Output shaft</strong> — 12 mm diameter</summary>

<img width="32%" alt="Output shaft, oblique view" src="docs/m90/assets/1-0.webp"> <img width="32%" alt="Output shaft, side view" src="docs/m90/assets/1-1.webp"> <img width="32%" alt="Output shaft, opposite view" src="docs/m90/assets/1-2.webp">

The machined slot near the tip accepts a key. The key transfers torque from the rotating shaft to a pulley or coupling.

[Inspect output shaft in 3D](docs/m90/cad/02-shaft.stl) · [View the source](docs/m90/cad/motor.py#L102-L105)

```python
shaft = turned(SHAFT_RADIUS, 0, 119, -38, 0.65)
keyway = (cq.Workplane("XZ").center(0, 68).slot2D(21, 3.6, 90)
          .extrude(4).val().translate((0, 8.25, 0)))
shaft = shaft.cut(keyway, cq.Solid.makeCylinder(1.65, 9, (0, 0, 73)))
```

</details>

<details>
<summary><strong>03 · Rotor</strong> — 10 magnets</summary>

<img width="32%" alt="Rotor, oblique view" src="docs/m90/assets/2-0.webp"> <img width="32%" alt="Rotor, side view" src="docs/m90/assets/2-1.webp"> <img width="32%" alt="Rotor, opposite view" src="docs/m90/assets/2-2.webp">

Ten curved permanent magnets surround the hub. They form five pole pairs, so the drive completes five electrical cycles per shaft revolution.

[Inspect rotor in 3D](docs/m90/cad/03-rotor.stl) · [View the source](docs/m90/cad/motor.py#L109-L112)

```python
put(2, "Rotor hub", "iron", turned(15.6, 6, 44, -22, 0.44, (6, 11.4, 2.05, 0)))
put(2, "Permanent magnet", "magnet", arc_band(15.6, 18.9, 360/POLES-2, 40, -20), POLES)
for z in (-22, 20):
    put(2, f"Band {z}", "carbon", turned(19, 15.6, 2, z))
```

</details>

<details>
<summary><strong>04 · Stator</strong> — 12 winding groups</summary>

<img width="32%" alt="Stator, oblique view" src="docs/m90/assets/3-0.webp"> <img width="32%" alt="Stator, side view" src="docs/m90/assets/3-1.webp"> <img width="32%" alt="Stator, opposite view" src="docs/m90/assets/3-2.webp">

The copper windings wrap around twelve stationary teeth. The inner faces of the teeth sit 0.7 mm from the rotor magnets. The three phases create a rotating magnetic field.

[Inspect stator in 3D](docs/m90/cad/04-stator.stl) · [View the source](docs/m90/cad/motor.py#L120-L123)

```python
winding = (cq.Workplane("YZ").rect(10.6, 49.3).extrude(12.6)
           .edges("|X").fillet(4.5).faces(">X").workplane()
           .rect(5.5, 44.3).cutThruAll().val().translate((22.35, 0, 0)))
put(3, "Winding envelope", "copper", winding, SLOTS)
```

</details>

<details>
<summary><strong>05 · Cooling jacket</strong> — 48 fins</summary>

<img width="32%" alt="Cooling jacket, oblique view" src="docs/m90/assets/4-0.webp"> <img width="32%" alt="Cooling jacket, side view" src="docs/m90/assets/4-1.webp"> <img width="32%" alt="Cooling jacket, opposite view" src="docs/m90/assets/4-2.webp">

The jacket fits around the stator. Its axial fins give heat more surface area to escape into the surrounding air.

[Inspect cooling jacket in 3D](docs/m90/cad/05-jacket.stl) · [View the source](docs/m90/cad/motor.py#L127-L131)

```python
put(4, "Jacket", "carbon", turned(41, 38, 64, -32, 0.38))
put(4, "Cooling fin", "carbon", block(4.2, 2.15, 49, (42.9, 0, -1), 0.43), 48)
put(4, "Front rim", "dark", turned(44, 41, 5, 27, 0.35))
put(4, "Index band", "orange", turned(43.8, 41, 3.5, 23.5, 0.18))
put(4, "Rear rim", "iron", turned(44, 41, 6, -32, 0.55))
```

</details>

<details>
<summary><strong>06 · Rear cover</strong> — 3 phase leads</summary>

<img width="32%" alt="Rear cover, oblique view" src="docs/m90/assets/5-0.webp"> <img width="32%" alt="Rear cover, side view" src="docs/m90/assets/5-1.webp"> <img width="32%" alt="Rear cover, opposite view" src="docs/m90/assets/5-2.webp">

The rear bearing supports the back of the shaft. Three insulated leads pass through the cable gland to supply the windings.

[Inspect rear cover in 3D](docs/m90/cad/06-cover.stl) · [View the source](docs/m90/cad/motor.py#L132-L136)

```python
put(5, "Rear cover", "carbon", turned(43.8, 13, 8, -40, 0.8, (6, 38, 2, 0)))
put(5, "Rear bolt", "steel", socket().rotate(ZERO, (1, 0, 0), 180).translate((38, 0, -40)), 6)
put(5, "Rear bearing", "steel", turned(13, 6, 6, -38, 0.3))
put(5, "Dust cap", "iron", turned(22, 0, 3, -43, 0.65))
put(5, "Cable gland", "dark", block(12, 19, 8, (29, 0, -44), 1.2))
```

</details>

<details>
<summary><strong>Rebuild the motor or explore offline</strong></summary>

To open the [offline explorer](docs/m90/M90-Explorer.zip?raw=true), unzip the archive and open `M90-Explorer.html` in a browser. You can switch views and save individual meshes without installing OpenCAD or running JavaScript.

To rebuild the assembly from a checkout, run these commands from the repository root with Python 3.10 or newer.

```bash
python -m pip install .
python docs/m90/cad/motor.py
```

The script writes `M90.step` to the current directory. The STEP and STL files represent each winding as a solid envelope. Individual wire turns and phase leads appear only in the renders. This design study has not been validated for manufacturing.

</details>

<details>
<summary>More examples · Walking mech, gyroscope, and lab robot</summary>

<p align="center">
  <img src="docs/assets/mech-r0-walking.gif" width="32%" alt="Mech R0 walking motion preview" />
  <img src="docs/assets/gyroscope.gif" width="32%" alt="Gyroscope model" />
  <img src="docs/assets/desktop-lab-robot-operating-cycle.gif" width="32%" alt="Desktop lab robot simulated operating cycle" />
</p>

</details>

## Install for Claude, Codex, OpenCode, OpenClaw, or NemoClaw

Install the OpenCAD skill for Claude, Codex, OpenCode, or OpenClaw with one
command:

```bash
npx skills add caid-technologies/OpenCAD
```

OpenClaw also discovers `skills/create-cad-files` directly when this repository
is its workspace. OpenCode can discover the checked-in adapters under both
`.opencode/skills` and `.agents/skills`.

For a running NemoClaw sandbox, install the canonical skill from a checkout of
this repository (replace `my-assistant` with the sandbox name):

```bash
nemoclaw my-assistant skill install ./skills/create-cad-files
```

Then ask the agent normally:

```text
Create a 72 mm round spray bottle and give me STEP and STL files.
```

The agent writes the parametric source, builds real OCCT geometry, validates
the artifacts, and returns clickable file paths. No manual Python or CLI work
is required from the user. The repository also ships provider-native manifests
under `.codex-plugin/` and `.claude-plugin/`.

## Components

- `opencad.kernel` — geometry kernel and typed operation registry
- `opencad.solver` — 2D sketch constraint solving (SolveSpace + Python fallback)
- `opencad.tree` — parametric feature-tree DAG (CRUD + rebuild + stale propagation)
- `opencad_agent` — AI agent that plans and executes operations
- `opencad_server` — FastAPI transport mounting all of the above
- `opencad-viewport` — publishable React + Three.js component library (npm)

## Layout

The root Python project builds one distribution, `formacad`, containing the
CAD core, modelling agent, and HTTP backend. Source modules retain their
existing locations and imports. The React viewport is a separate npm package.

```text
packages/
├── opencad/             # formacad: kernel, solver, tree, fluent API, CLI
│   ├── src/             #   transport-independent geometry modules
│   └── tests/
├── opencad-agent/       # formacad: LLM modelling on the core
│   ├── src/             #   opencad_agent modules
│   └── tests/
└── opencad-viewport/    # npm: opencad-viewport — React component library
    └── src/             #   react/three are peer deps, never bundled
apps/
├── backend/             # formacad: HTTP backend
│   ├── src/             #   opencad_server: routers, app factory, HTTP client
│   └── tests/
└── opencad_viewport/    # reference app hosting the components (not published)
scripts/                 # Development and smoke-test scripts
```

CI tests each source component and the full installed distribution. Import
boundary tests keep geometry and agent code independent of the HTTP layer.

## Quickstart

**Prereqs:** Python 3.11+ and Node.js 18+

### 1. Install

The single Python distribution is named `formacad`. Once published, install it
with:

```bash
pip install formacad
```

Python imports remain
`opencad`, `opencad_agent`, and `opencad_server`; the CLI remains `opencad`.

This includes the OCCT geometry backend for STEP/STL export, the modelling
agent and its LiteLLM dependency, and the FastAPI HTTP backend. Agent calls
require provider credentials. Basic CAD construction runs locally:

```python
from opencad import Part, Sketch

plate = Part().extrude(Sketch().rect(80, 30), depth=4)
plate.fillet(edges="all", radius=1.0)
```

The command remains `opencad`, for example
`opencad run model.py --export model.step`.

The React components ship separately on npm:

```bash
npm install opencad-viewport react react-dom three @react-three/fiber @react-three/drei
```

React, Three.js, and the react-three packages are peer dependencies — they are
singleton-sensitive, so the library never bundles them.

For local development from this repository:

```bash
uv sync --all-extras --group test
cp .env.example .env
```

OCCT is included by default. `--all-extras` also installs video encoding and
HTTP streaming support. To install the source directly:

```bash
pip install .
```

### 2. Start backend services

```bash
uv run --package formacad \
  python -m uvicorn opencad_server.app:app --reload --port 8000
```

`opencad_server.app` mounts every service router under one process. To run a
single service standalone, point uvicorn at its router module instead — for
example `opencad_server.kernel_router:app` or `opencad_server.solver_router:app`.

### Run the dev script

To start the backend and frontend together from the repository root:

```bash
cd apps/opencad_viewport
pnpm install
cd ../..
./scripts/run_dev.sh
```

This starts:

- backend: `http://127.0.0.1:8000`
- frontend: `http://127.0.0.1:5173`

The launcher syncs the backend server, LLM, and OCCT dependencies before startup.

Press `Ctrl+C` to stop both services.

Optional environment overrides:

```bash
BACKEND_HOST=0.0.0.0 BACKEND_PORT=8000 FRONTEND_HOST=0.0.0.0 FRONTEND_PORT=5173 ./scripts/run_dev.sh
```

### 3. Check health

```bash
curl -s http://127.0.0.1:8000/kernel/healthz   # → {"status":"ok"}
curl -s http://127.0.0.1:8000/agent/healthz
curl -s http://127.0.0.1:8000/solver/healthz
curl -s http://127.0.0.1:8000/tree/healthz
```

### 4. Start the frontend

```bash
pnpm install                             # from the repository root
pnpm --filter opencad-viewport build     # build the component library first
pnpm --filter opencad-viewport-app dev   # → http://localhost:5173
```

The **Robot pick-and-place demo** runs a scene of independent machines/objects with
`MOVE`, `GRASP`, `PLACE`, and `RELEASE` interactions. It includes playback,
scrubbing, collision checks that stop invalid motion, and JSON scene saving. See [Scene interactions](docs/SCENE_INTERACTIONS.md)
for the Python and React APIs.

The viewport uses **mock geometry/solver data** by default (no backend required for those flows).
Chat targets the live agent service by default; set `VITE_USE_CHAT_MOCK=true` if you explicitly want mocked chat output.
Set `VITE_USE_MOCK=false` to connect the rest of the viewport to the live services above.

### 5. Run with Docker

Build the backend image from the repository root so Docker can see the Python
project metadata and backend package files:

```bash
docker build -f apps/backend/Dockerfile -t opencad-backend .
```

Build the frontend image from the repository root too — the app depends on the
`opencad-viewport` workspace library:

```bash
docker build -f apps/opencad_viewport/Dockerfile -t opencad-frontend .
```

Run the backend API on port `8000`:

```bash
docker run --rm -p 8000:8000 opencad-backend
```

Run the frontend on port `5173`:

```bash
docker run --rm -p 5173:80 opencad-frontend
```

By default, the frontend image is built with `VITE_BASE_URL=http://localhost:8000`
and live API calls enabled. To point the frontend at another API URL or enable
mock mode, pass build args:

```bash
docker build \
  -f apps/opencad_viewport/Dockerfile \
  -t opencad-frontend \
  --build-arg VITE_BASE_URL=http://localhost:8000 \
  --build-arg VITE_USE_MOCK=false \
  --build-arg VITE_USE_CHAT_MOCK=false \
  .
```

## Robotics: URDF import (experimental)

OpenCAD now imports local **URDF robot descriptions** into its typed assembly
hierarchy, preserving joint names/types, poses, limits, visual and collision
geometry references, and SI inertial metadata. Meshes remain referenced assets,
not parametric B-reps. This import does **not** yet run joint motion or physics.

```bash
opencad import urdf path/to/robot.urdf --asset-root path/to --output robot.opencad.json
```

Python: `from opencad.robotics import import_urdf`.

See [URDF import and limitations](docs/URDF_IMPORT.md) and
[the implementation issue](https://github.com/Mapped-Assembly/OpenCAD/issues/2).

## Robotics: generate and export URDF (experimental)

OpenCAD supports typed robot authoring, URDF import, and deterministic URDF
generation with portable STL bundles. The same `RobotDescription` model is used
for both directions; exported links, origins, joint limits, geometry references,
and SI inertial data remain explicit and inspectable. This is **not** a
physics or kinematics certification.

```python
from opencad.robotics import RobotBuilder, RobotGeometry, RobotVisual, export_urdf
robot = (RobotBuilder("demo")
         .add_link("base", visuals=[RobotVisual(geometry=RobotGeometry(kind="box", size_mm=(40, 40, 20)))])
         .add_link("tip")
         .add_joint("hinge", "base", "tip", joint_type="revolute",
                    limits={"lower": -1, "upper": 1, "effort": 2, "velocity": 1})
         .build())
export_urdf(robot, "demo.urdf")
```

```bash
opencad export urdf imported.opencad.json --output robot.urdf
```

See [URDF generation, units and limitations](docs/URDF_EXPORT.md) and
[URDF import](docs/URDF_IMPORT.md).

### Interactive URDF Robot Workspace

The reference app offers a dedicated **URDF Robot Workspace** for importing
local URDF/ZIP assemblies, viewing per-link geometry, inspecting joint
kinematics, adjusting supported joint values, and exporting portable URDF/STL
bundles. Existing CAD feature history remains independent. Closed-loop and
unsupported joint mechanisms are labeled as **unvalidated**, not simulated.

See [robot viewport instructions and browser verification](docs/URDF_VIEWPORT.md).

### ROS 2 package and OpenIndustries robot handoff

Export a complete ROS2 robot-description package with
`package://<package>/meshes/<sha256>.stl` paths, a versioned provenance
contract, and an OpenIndustries v1 static robot asset:

```bash
opencad export ros-package my-robot.opencad.json \
  --package-name my_robot_description \
  --output /tmp/my_robot_description
```

The OpenIndustries asset retains the URDF link hierarchy and separate visual
occurrences, converting OpenCAD Z-up/mm to OI Y-up/m. The geometry is a neutral
configuration **not verified** for kinematics, closed-loop constraints, forces
or safe hardware motion.

See [ROS/OI handoff guide](docs/ROS_OI_HANDOFF.md), and
[issue #9](https://github.com/Mapped-Assembly/OpenCAD/issues/9).

## Configuration

Runtime defaults are documented in `.env.example`.

- `OPENCAD_ENABLE_DOCS=true|false` toggles OpenAPI/docs route exposure.
- `OPENCAD_CORS_ALLOW_ORIGINS` sets a comma-separated browser origin allowlist.
- `OPENCAD_KERNEL_BACKEND=analytic|occt` selects the kernel backend.
- `OPENCAD_SOLVER_BACKEND=auto|solvespace|python` selects the solver backend.

For production, disable docs and set a strict CORS origin list.

## Security

Use TLS + authentication at your reverse proxy/API gateway.
Do not commit `.env` files, tokens, or private datasets.
See `SECURITY.md` for coordinated vulnerability reporting.

## Testing

Run the whole workspace:

```bash
uv sync --all-packages --all-extras --group test
uv run --no-sync python -m pytest
```

Without `--all-extras` the OCCT backend is absent, and the tests that need real
B-rep geometry skip rather than fail — so the suite still reports green while
leaving the native kernel untested.

Or test one package with only its own dependencies installed — this is what CI
does, and it is what keeps the core independent of the backend:

```bash
uv sync --package formacad --extra occt --group test
cd packages/opencad && uv run --no-sync --package formacad --project ../.. python -m pytest
```

## Headless Scripting

OpenCAD now includes a first-class in-process API for scripting workflows with automatic feature-tree logging.

```python
from opencad import Part, Sketch

part = Part()
sketch = Sketch().rect(10, 20).circle(3, subtract=True)
part.extrude(sketch, depth=5).fillet(edges="top", radius=0.5)
part.export("output.step")
```

Every fluent call appends a built `FeatureNode` to the in-memory DAG, so headless runs are recoverable.
Fluent sketches also persist `entities` + `profile_order` metadata in the sketch node, matching agent-path ordering semantics for deterministic profile reconstruction.

## CAID Design Artifact

OpenCAD can export a versioned JSON artifact for SimCorrect. The artifact carries the feature tree, named parameters, and simulation tags; SimCorrect returns structured parameter patches against those names.

```python
from opencad import Part, Sketch

part = Part(name="forearm").extrude(Sketch().rect(30, 4), depth=4)
part.export_design_artifact(
    "caid-design.json",
    artifact_id="forearm-demo",
    parameters={"forearm_length": {"value": 0.30, "unit": "m", "role": "geometry"}},
    simulation_tags=[
        {"name": "right_forearm", "kind": "body", "target": "r_forearm"},
        {"name": "forearm_length", "kind": "parameter", "target": "link2_length"},
    ],
)
```

## CLI

```bash
opencad build model.json --output model.built.json
opencad run model.py --export output.step --tree-output output-tree.json
opencad run model.py --export output.stl --tree-output output-tree.json
```

STEP and STL export use the native OCCT backend. Install it with
`uv sync --extra occt`; the CLI's default `--backend auto` mode selects it
automatically whenever `--export` is requested. The analytic backend can be
selected explicitly for tree-only validation with `--backend analytic`, but it
does not produce user-deliverable CAD files.

### Turntable preview

`--turntable` renders the model rotating a full 360° about the vertical axis
and writes it as an animated GIF, or an MP4 when asked. It runs headless — no
browser, no display server, no GPU — so it works anywhere the CLI does. GIFs
use a transparent background and neutral grayscale model shading; MP4 output
uses a light matte because the browser-compatible video stream has no alpha.

![Transparent grayscale turntable of a drone STEP assembly](docs/assets/drone-assembly-turntable.gif)

*A 2 MB drone STEP assembly rendered as a 60-frame transparent GIF.*

```bash
opencad run model.py --export part.step --turntable part.gif
opencad run model.py --turntable part.mp4 --turntable-frames 90
```

The format follows the file extension unless `--turntable-format` overrides it.
`--turntable-frames` (default 60), `--turntable-fps` (25), `--turntable-size`
(640x480), and `--turntable-deflection` (0.1) tune the output; frame size is
rounded up to even dimensions because H.264 requires it.

GIF needs only Pillow (`uv sync --extra render`). MP4 additionally needs a
bundled ffmpeg (`uv sync --extra video`) and reports which extra to install if
it is missing. Like `--export`, a turntable requires the OCCT backend, since
the analytic backend cannot tessellate.

The same thing is available in-process, for callers that should not shell out:

```python
from opencad import Part, TurntableOptions, get_default_context

Part().box(30, 12, 5)
context = get_default_context()
context.export_turntable(
    context.last_shape_id,
    "part.gif",
    options=TurntableOptions(frames=90, width=800, height=600),
)
```

## Agent skill

The installable `create-cad-files` skill lives under `skills/create-cad-files`.
Small repository adapters under `.agents/skills`, `.claude/skills`, and
`.opencode/skills` make the same workflow available automatically while
developing OpenCAD. OpenClaw reads the canonical `skills/` directory directly,
and NemoClaw can upload that directory with `nemoclaw <sandbox> skill install`.
Every integration uses the same instructions, scripts, and references. The
skill turns a dimensional request into an OpenCAD Python model, then atomically
exports and validates STEP, STP, or STL.

## Documentation

- [CHANGELOG.md](CHANGELOG.md) - release notes
- [CONTRIBUTING.md](CONTRIBUTING.md) - development and contract workflow
- [docs/CAID_ARTIFACT_CONTRACT.md](docs/CAID_ARTIFACT_CONTRACT.md) - artifact and patch semantics
- [docs/RECONSTRUCTION_AND_UPGRADE_PLAN.md](docs/RECONSTRUCTION_AND_UPGRADE_PLAN.md) - local reconstruction status and CAID upgrade plan

- [PRODUCTION.md](PRODUCTION.md) — deployment, routes, and verification
- [ARCHITECTURE.md](ARCHITECTURE.md) — component design and API contracts
- [TOPOLOGY.md](TOPOLOGY.md) — topology reference stability (open research question)
- [SECURITY.md](SECURITY.md) — vulnerability reporting and hardening baseline

## Citation

If you use OpenCAD in research, publications, or other academic work, please cite the project:

```bibtex
@software{mapped_assembly_opencad_2026,
  author = {{Mapped Assembly}},
  title = {OpenCAD: Modular CAD for parametric, programmable, and AI-assisted design},
  year = {2026},
  url = {https://github.com/Mapped-Assembly/Open-CAD},
  note = {Open-source software}
}
```
