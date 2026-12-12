"""Versioned cloth dispatch; historical spring packages keep their original runtime."""
import json
from pathlib import Path
from .cloth_legacy import ClothAdapter as LegacyClothAdapter, springs


class ClothAdapter:
    def __new__(cls, simulation, asset, *args, **kwargs):
        manifest = json.loads((Path(asset)/"manifest.json").read_text())
        if manifest.get("physics_engine") == "native_surface":
            from .surface import SurfaceAdapter
            return SurfaceAdapter(simulation, asset, *args, **kwargs)
        return LegacyClothAdapter(simulation, asset, *args, **kwargs)
