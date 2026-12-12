# HumaForge Assets

This collection combines generated and collected assets under a shared index. More assets will be added in later releases.

The library contains 454 USD entries that passed dependency-closure and USD-loading checks: 131 generated entries and 323 collected entries. The associated task pack includes 106 task-specific USD entries under `humadojo/portable_assets`; these overlap with the library and are not added to the unique-asset total.

Use `index.json` to locate an asset and its `manifest.json` for origin, validation scope and source terms. `root` paths are relative to this directory. All mesh, texture and USD-layer dependencies of indexed entries are local; Isaac supplies the listed built-in shader modules. No historic generation-run directory is needed to load their geometry/materials.

USD loading does not validate dynamic behavior. Some generated mechanisms need passive-force adapters. See each manifest for available mechanism helpers. Asset-specific limitations remain in the manifests.

The index contains 454 distinct asset IDs. Source license notices are included with the release. More assets will be added in later updates.
