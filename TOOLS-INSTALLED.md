# Tools installed for this project

| What | Why | Uninstall |
|---|---|---|
| Python 3.12 venv at `~/.venvs/snapmaker-u1-camera-mount` (cadquery 2.8, matplotlib, cairosvg) | Build and render the case. Kept outside Dropbox so ~1 GB of site-packages doesn't sync. | `rm -rf ~/.venvs/snapmaker-u1-camera-mount` |
| trimesh + manifold3d (in the project venv) | Mesh booleans on downloaded STLs (cable clip pad) and plate layout | `uv pip uninstall --python ~/.venvs/snapmaker-u1-camera-mount/bin/python trimesh manifold3d` |
