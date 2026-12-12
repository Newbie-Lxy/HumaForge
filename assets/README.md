# HumaForge Assets

This collection combines generated and collected assets under a shared index. More assets will be added in later releases.

The library contains 454 USD entries that passed dependency-closure and USD-loading checks: 131 generated entries and 323 collected entries. The associated task pack includes 106 task-specific USD entries under `humadojo/portable_assets`; these overlap with the library and are not added to the unique-asset total.

Use `index.json` to locate an asset and its `manifest.json` for origin, validation scope and source terms. `root` paths are relative to this directory. All mesh, texture and USD-layer dependencies of indexed entries are local; Isaac supplies the listed built-in shader modules. No historic generation-run directory is needed to load their geometry/materials.

Geometry, materials, collision shapes and authored joints are packaged together. Generated entries include physical specifications. Selected assets also include force-law helpers listed in their manifests. The HumaDojo runtime connects task-specific passive mechanisms. Additional dynamics may require a compatible simulator.

The index contains 454 distinct asset IDs. Source license notices are included with the release. More assets will be added in later updates.

## Open an asset

Isaac/Omniverse can open the USD path listed in `index.json` directly. From a Python environment with Pixar USD installed:

```python
from autobench.asset_library import AssetLibrary
library = AssetLibrary()
asset = library.list()[0]["asset_id"]
stage = library.open(asset)
print(library.path(asset))
```

To compose assets into a new USD scene:

```python
from pxr import Usd, UsdGeom
scene = Usd.Stage.CreateNew("example.usda")
UsdGeom.SetStageMetersPerUnit(scene, 1)
UsdGeom.SetStageUpAxis(scene, "Z")
library.add_to_stage(scene, asset, "/World/Object", position=(0, 0, 0))
scene.GetRootLayer().Save()
```

Keep the asset folders together with `index.json`. Shader caches are generated on the user's machine; they are not included or needed in the release.

The bundled `resource_inventory.json` makes these entries available to the system's `resources.search` and `resources.inspect` tools. `scripts/configure.py` connects this library through the `asset_library` setting. Search metadata includes measured rest-pose dimensions and authored joint types.
