# Contribution

## Development Setup

Use uv for the Python distribution and pnpm for the viewport workspace.
Install from the repository root.

```bash
uv sync --all-extras --group test
pnpm install
```

OCCT and agent/backend dependencies are included by default. `--all-extras`
also installs video encoding and HTTP streaming support.

## Verification

Run these before proposing changes:

```bash
uv run --no-sync python -m pytest
pnpm --filter opencad-viewport test
pnpm --filter opencad-viewport build
pnpm --filter opencad-viewport-app build
```

## Layout

The root `pyproject.toml` builds one Python distribution from three source
directories. The viewport remains a separate npm library.

| Path | Distribution | Notes |
|------|--------------|-------|
| `packages/opencad` | `formacad` (PyPI) | kernel, solver, tree, fluent API, CLI |
| `packages/opencad-agent` | `formacad` (PyPI) | LLM agent |
| `packages/opencad-viewport` | `opencad-viewport` (npm) | React components |
| `apps/backend` | `formacad` (PyPI) | FastAPI transport |
| `apps/opencad_viewport` | — | reference app, private |

The dependency arrow runs core ← agent ← backend and never reverses. The core
packages must not import FastAPI, Starlette, httpx, uvicorn, python-dotenv, or
`opencad_server`; `apps/backend/tests/test_core_boundary.py` enforces this, and
CI runs each component's tests against the consolidated installation.

Build the distribution from the repository root with `uv build`.

## Integration Contract

OpenCAD owns the CAID design artifact:

- `DesignArtifact`: feature tree, named parameters, and simulation tags.
- `DesignPatch`: structured parameter updates from SimCorrect.
- `Part.export_design_artifact(...)`: writes the handoff JSON.

Keep this contract small, versioned, and test-covered. Do not add problem-specific fields until a SimCorrect problem needs them.

The written contract lives in `docs/CAID_ARTIFACT_CONTRACT.md`.

## Generated Files

Do not commit local virtualenvs, build outputs, mock STEP exports, or ad hoc generated artifacts unless they are intentional fixtures.
