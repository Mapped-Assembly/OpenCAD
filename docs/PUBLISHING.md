# Publishing FormaCAD

The root project builds one Python distribution, `formacad`. It includes the
`opencad`, `opencad_agent`, and `opencad_server` modules and the `opencad` command.

## One-time PyPI setup

In the PyPI account that will own the project, open
<https://pypi.org/manage/account/publishing/> and add a pending GitHub publisher:

| Field | Value |
|---|---|
| PyPI project name | `formacad` |
| GitHub owner | `Mapped-Assembly` |
| Repository name | `OpenCAD` |
| Workflow filename | `publish-pypi.yml` |
| Environment name | `pypi` |

If `formacad` already exists under your account, add the same trusted publisher
under that project's Publishing settings instead.

The GitHub environment is `pypi`. Authentication uses GitHub's short-lived OIDC
identity; no PyPI API token or GitHub secret is required.

## Release

1. Update the version in the root `pyproject.toml` and
   `packages/opencad/src/opencad/version.py`; refresh `uv.lock`.
2. Commit and push the release changes.
3. Publish a GitHub release with tag `formacad-v<VERSION>` pointing at that commit.
4. The `Publish FormaCAD to PyPI` workflow verifies the tag/version, runs tests,
   builds the wheel from the source distribution, validates metadata, and publishes.
5. Verify the version and files at `https://pypi.org/project/formacad/`.

The earlier `v0.2.5` tag is the historical OpenCAD split-package release.
Use `formacad-v0.2.5` for the initial consolidated distribution.

After correcting a trusted-publisher error, rerun the failed publishing job.
The workflow can also be dispatched against a `formacad-v*` tag. Branch runs
are skipped, and published versions cannot be overwritten on PyPI.
