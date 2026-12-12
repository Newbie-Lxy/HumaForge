"""Native surface bundle CLI; ordinary generation dependencies stay isolated."""
import argparse
import json
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from autobench.providers.native_soft import surface_bundle, fluid_bundle, restyle_surface
from autobench.providers.cloth import _build_legacy as build
p = argparse.ArgumentParser()
p.add_argument("--asset", type=Path)
p.add_argument("--spec", type=Path)
p.add_argument("--out", type=Path, required=True)
p.add_argument("--kind", choices=["surface", "fluid"], default="surface")
p.add_argument("--appearance", type=Path, help="Portable scanned textile maps and provenance")
p.add_argument("--refinement", type=int, default=0)
p.add_argument("--fabric-profile", choices=["cotton_jersey", "cotton_woven", "terry_towel", "bedding_sheet"])
p.add_argument("--tint", type=float, nargs=3)
a = p.parse_args()
if bool(a.asset) == bool(a.spec):
    p.error("Choose one source asset or structured specification")
request = json.loads(a.spec.read_text()) if a.spec else None
if a.kind == "fluid":
    if request is None:
        p.error("Fluid build requires --spec")
    print(fluid_bundle(request, a.out))
    raise SystemExit(0)
source = a.asset
material = None
if source and json.loads((source/"manifest.json").read_text()).get("physics_engine") == "native_surface":
    if a.fabric_profile or a.refinement:
        raise ValueError("Geometry reuse is appearance-only; physical changes require a fresh physical candidate")
    print(restyle_surface(source, a.out, tint=a.tint, appearance=a.appearance))
    raise SystemExit(0)
if source is None:
    geometry = dict(request)
    material = geometry.pop("surface_material", None)
    a.fabric_profile = geometry.pop("fabric_profile", a.fabric_profile)
    a.refinement = geometry.pop("refinement", a.refinement)
    engine = geometry.pop("physics_engine", "native_surface")
    if engine != "native_surface":
        raise ValueError("This build command creates native surface packages only")
    source = build(geometry, ROOT/"workspace/cloth_assets",
                   garment_python=sys.executable, garment_root=ROOT/"third_party/GarmentCode")
if a.appearance is None:
    manifest = json.loads((source/"manifest.json").read_text())
    if manifest["parameters"].get("material", "cotton") == "cotton" and manifest["provider"] != "import":
        a.appearance = ROOT/"assets/materials/cotton_jersey"
print(surface_bundle(source, a.out, request=request, appearance=a.appearance, refinement=a.refinement,
                     material=material, fabric_profile=a.fabric_profile,
                     tint=a.tint or (request or json.loads((source/"manifest.json").read_text())["parameters"]).get("color")))
