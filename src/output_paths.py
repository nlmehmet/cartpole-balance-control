"""Shared CLI output policy: never silently overwrite experiment evidence."""
from pathlib import Path


def prepare_output(directory, names):
    path = Path(directory)
    path.mkdir(parents=True, exist_ok=True)
    collisions = [name for name in names if (path / name).exists() or (path / name).is_symlink()]
    if collisions:
        raise FileExistsError("Output already exists: " + ", ".join(collisions))
    return path
