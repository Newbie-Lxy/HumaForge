"""Versioned native surface asset conversion; preserves source packages intact."""
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import numpy as np
from .cloth import sha, write, usd_mesh


def restyle_surface(source, cache, *, tint=None, appearance=None, request=None):
    """Appearance-only variant: byte-identical simulation mesh and physics."""
    source = Path(source)
    original = json.loads((source/"manifest.json").read_text())
    if original.get("physics_engine") != "native_surface":
        raise ValueError("Appearance reuse requires an existing native surface asset")
    for name, digest in original["file_hashes"].items():
        if sha(source/name) != digest:
            raise ValueError("Source package changed: "+name)
    if tint is not None:
        tint = np.asarray(tint, dtype=float)
        if tint.shape != (3,) or not np.isfinite(tint).all() or np.any((tint < 0)|(tint > 1)):
            raise ValueError("Tint must contain three finite values in [0,1]")
        tint = tint.tolist()
    else:
        tint = original.get("fabric_tint")
    if appearance is not None:
        appearance = Path(appearance)
        if not (appearance/"provenance.json").is_file():
            raise ValueError("Appearance requires maps and provenance.json")
    identity = dict(source_manifest_sha256=sha(source/"manifest.json"), tint=tint,
                    appearance=({str(p.relative_to(appearance)):sha(p)
                        for p in sorted(appearance.rglob("*")) if p.is_file()} if appearance else None),
                    method="appearance-only; preserve simulation mesh/physics byte for byte",
                    builder=sha(__file__))
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
    destination = Path(cache)/key[:20]
    if destination.exists():
        cached = json.loads((destination/"manifest.json").read_text())
        if not all(sha(destination/n)==h for n,h in cached["file_hashes"].items()):
            raise ValueError("Cached variant changed")
        return destination
    destination.parent.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix=".restyle-partial-", dir=destination.parent))
    shutil.copytree(source, out, dirs_exist_ok=True)
    if appearance:
        shutil.rmtree(out/"fabric", ignore_errors=True)
        shutil.copytree(appearance, out/"fabric")
    manifest = dict(original, content_hash=key, fabric_tint=tint,
                    geometry_reused_from=original["content_hash"], appearance_only_variant=True,
                    reuse=identity)
    if appearance:
        manifest["scanned_fabric"] = "fabric"
    if tint is not None:
        manifest["parameters"] = dict(original["parameters"], color=tint)
        if not manifest.get("scanned_fabric"):
            from PIL import Image
            y, x = np.mgrid[:256, :256]
            weave = .88+.12*np.sin(x*np.pi/2)*np.sin(y*np.pi/2)
            Image.fromarray(np.uint8(np.clip(weave[:, :, None]*np.asarray(tint)*255, 0, 255))).save(out/"weave.png")
            appearance_meta = json.loads((out/"appearance.json").read_text())
            write(out/"appearance.json", dict(appearance_meta, color=tint))
    write(out/"request.json", request or {"operation":"appearance-only restyle", **identity})
    write(out/"reuse.json", {"mesh_sha256":sha(source/"mesh.npz"),
          "physics_sha256":sha(source/"physics.json"), "offline_generation_invoked":False,
          "metric_fitting_invoked":False, "geometry_source_id":original["content_hash"]})
    manifest["file_hashes"] = {str(p.relative_to(out)):sha(p) for p in out.rglob("*")
                              if p.is_file() and p.name != "manifest.json"}
    write(out/"manifest.json", manifest)
    out.rename(destination)
    return destination


def surface_bundle(source, cache, material=None, request=None, appearance=None, refinement=0, tint=None,
                   fabric_profile=None):
    from autobench.runtime.surface import DEFAULT_MATERIAL
    source = Path(source)
    original = json.loads((source/"manifest.json").read_text())
    preset = original.get("parameters", {}).get("material", "cotton")
    thickness = .002 if preset == "terry" else .001
    baseline = dict(DEFAULT_MATERIAL, surface_thickness=thickness,
                    density=original["physics"]["mass_kg"] /
                            (original["topology"]["area_m2"]*thickness))
    if fabric_profile:
        from .fabric_profiles import surface_material
        baseline = surface_material(fabric_profile)
    material = dict(baseline, **(material or {}))
    if refinement not in (0, 1):
        raise ValueError("Only one audited midpoint refinement level is supported")
    if set(material) != set(DEFAULT_MATERIAL):
        raise ValueError("Unknown surface material field")
    if any(not np.isfinite(x) or x <= 0 for x in material.values()):
        raise ValueError("Surface material parameters must be positive and finite")
    if material["poissons_ratio"] >= .5:
        raise ValueError("Poisson ratio must be less than 0.5")
    identity = dict(source_sha256=sha(source/"manifest.json"), material=material,
                    refinement=refinement, fabric_tint=tint, fabric_profile=fabric_profile,
                    geometry_builder=sha(Path(__file__).with_name("surface_geometry.py")),
                    reference_builder=sha(Path(__file__).with_name("surface_reference.py")),
                    builder=sha(__file__), schema="cloth.surface.107.3.v1")
    if appearance:
        appearance = Path(appearance)
        identity["appearance"] = {str(p.relative_to(appearance)): sha(p)
                                  for p in sorted(appearance.rglob("*")) if p.is_file()}
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
    out = Path(cache)/key[:20]
    if out.exists():
        m = json.loads((out/"manifest.json").read_text())
        for name, digest in m["file_hashes"].items():
            if sha(out/name) != digest:
                raise ValueError("Surface package was modified: "+name)
        return out
    # Failed fits remain inspectable in a hidden partial directory, never under
    # a valid content-addressed asset ID. Publish only after all checks succeed.
    destination = out
    out.parent.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix=".surface-partial-", dir=out.parent))
    shutil.copytree(source, out, dirs_exist_ok=True)
    shutil.copyfile(source/"manifest.json", out/"legacy_manifest.json")
    mesh = np.load(out/"mesh.npz")
    metric_report = {"rest_source": "mesh.npz/rest", "initial_source": "mesh.npz/initial",
                     "warning": "3D rest embedding is used; 2D paper metric is audited, not silently substituted"}
    if (out/"pattern_metric.npz").exists():
        from .surface_reference import fit_reference
        metric = np.load(out/"pattern_metric.npz")
        e = metric["edges"]
        ratio = np.linalg.norm(mesh["rest"][e[:, 0]]-mesh["rest"][e[:, 1]], axis=1)/metric["lengths"]
        metric_report["rest_to_pattern_length_ratio_quantiles"] = np.quantile(ratio, [0, .05, .5, .95, 1]).tolist()
        initial = mesh["initial"].copy()
        lengths = metric["lengths"]
        rest, fit_report = fit_reference(initial, mesh["faces"], e, lengths)
        metric_report.update(fit_report)
        shutil.copyfile(out/"mesh.npz", out/"source_mesh.npz")
        # GarmentCode stores original face-varying paper UVs in centimetres.
        # Preserve seams; a single vertex UV cannot represent sewn panel seams.
        garment = np.load(out/"garment.npz", allow_pickle=False)
        np.savez(out/"mesh.npz", rest=rest, initial=rest.copy(), faces=mesh["faces"],
                 uv=mesh["uv"], rest_areas=mesh["rest_areas"],
                 face_uv_m=garment["face_uv"]*.01)
    write(out/"rest_metric_audit.json", metric_report)
    refined_topology = None
    if refinement:
        from .surface_geometry import subdivide
        from .cloth import topology
        data = dict(np.load(out/"mesh.npz"))
        refined, parents = subdivide(data)
        np.savez(out/"mesh.npz", **refined)
        np.savez(out/"refinement.npz", midpoint_parent_vertices=parents,
                 face_parent_indices=np.tile(np.arange(len(data["faces"])), 4))
        _, refined_topology = topology(refined["initial"], refined["faces"])
        semantics = json.loads((out/"semantics.json").read_text())
        semantics["boundary_loops"] = refined_topology["boundary_loops"]
        for key, vertices in semantics.get("labels", {}).items():
            members = set(vertices)
            semantics["labels"][key] = vertices+[
                len(data["rest"])+i for i, (u, v) in enumerate(parents)
                if int(u) in members and int(v) in members]
        semantics["refinement"] = "Conforming midpoint split; original vertex indices preserved"
        write(out/"semantics.json", semantics)
        if (out/"sewing.json").exists():
            sewing = json.loads((out/"sewing.json").read_text())
            shutil.copyfile(out/"sewing.json", out/"source_sewing.json")
            def panels(labels):
                result = set()
                for label in ([labels] if isinstance(labels, str) else labels):
                    if label.startswith("stitch_"):
                        result.update(e["panel"] for e in sewing["stitches"][int(label.split("_")[1])])
                    else:
                        result.add(label)
                return result
            old = sewing["vertex_panel_mapping"]
            mapping = old.copy()
            for u, v in parents:
                shared = panels(old[int(u)]) & panels(old[int(v)])
                if not shared:
                    raise ValueError("Refined edge has no common source panel")
                mapping.append(sorted(shared))
            sewing["vertex_panel_mapping"] = mapping
            write(out/"sewing.json", sewing)
    write(out/"physics.json", {"engine": "native_surface", "material": material,
        "mass_kg": float(np.load(out/"mesh.npz")["rest_areas"].sum()*material["surface_thickness"]*material["density"]),
        "self_collision": True, "contact_offset_m": .003, "rest_offset_m": .001,
        "solver_iterations": 32, "gravity_m_s2": 9.81, "adhesion": "none",
        "attachments": [], "remeshing": False,
        "not_implemented_in_107_3": ["surfaceStretchStiffness", "surfaceShearStiffness"],
        "calibration": "engineering candidate; see run evidence, not measured fabric"})
    write(out/"request.json", request or original["parameters"])
    # A small portable textile albedo, generated mathematically without external services.
    from PIL import Image
    y, x = np.mgrid[:256, :256]
    weave = .88 + .12*np.sin(x*np.pi/2)*np.sin(y*np.pi/2)
    color = np.asarray(original["parameters"].get("color", [.1, .4, .6]))
    Image.fromarray(np.uint8(np.clip(weave[:, :, None]*color*255, 0, 255))).save(out/"weave.png")
    write(out/"appearance.json", {"color": color.tolist(), "texture": "weave.png",
        "roughness": .85, "uv": "original vertex UV", "source": "procedural 256px weave"})
    if appearance:
        shutil.copytree(appearance, out/"fabric")
    updated = np.load(out/"mesh.npz")
    usd_mesh(out/"visual.usda", updated["initial"], updated["faces"], updated["uv"], color)
    manifest = dict(original, schema="cloth.surface.107.3.v1", content_hash=key,
        surface_material=material, physics_engine="native_surface", native_render_shell=True,
        physics=json.loads((out/"physics.json").read_text()),
        rest_model=metric_report,
        runtime_asset={"format": "native_surface", "manifest": "manifest.json",
                       "mesh": "mesh.npz", "usd": "visual.usda", "motion": "deformable"},
        validated_capabilities=["source_patterns_preserved", "connected_surface_with_openings"],
        validation={"dynamics": "requires per-asset probe; build is not acceptance"})
    if appearance:
        manifest["scanned_fabric"] = "fabric"
        if tint is not None:
            manifest["fabric_tint"] = list(tint)
    if fabric_profile:
        from .fabric_profiles import PROFILES
        manifest["fabric_profile"] = dict(name=fabric_profile, **PROFILES[fabric_profile],
            status="engineering candidate; not measured-fabric calibration",
            limitations=["isotropic elasticity", "no filled-quilt compression"])
    if refined_topology:
        manifest["topology"] = refined_topology
        manifest["dimensions_m"] = refined_topology["dimensions_m"]
        manifest["refinement"] = refinement
    manifest["file_hashes"] = {str(p.relative_to(out)): sha(p) for p in out.rglob("*")
                               if p.is_file() and p.name != "manifest.json"}
    write(out/"manifest.json", manifest)
    out.rename(destination)
    return destination


def sleeve_bundle(shirt, cache, side="right"):
    """Extract sewn sleeve triangles by original panel/stitch membership."""
    from .cloth import topology
    shirt = Path(shirt)
    src = json.loads((shirt/"manifest.json").read_text())
    sewing = json.loads((shirt/"sewing.json").read_text())
    labels = []
    for memberships in sewing["vertex_panel_mapping"]:
        if isinstance(memberships, str):
            memberships = [memberships]
        expanded = set()
        for name in memberships:
            if name.startswith("stitch_"):
                expanded.update(e["panel"] for e in sewing["stitches"][int(name.split("_")[1])])
            else:
                expanded.add(name)
        labels.append(expanded)
    mesh = np.load(shirt/"mesh.npz")
    keep = np.array([any(p.startswith(side+"_sleeve") for p in
                        labels[int(t[0])] & labels[int(t[1])] & labels[int(t[2])])
                     for t in mesh["faces"]])
    used = np.unique(mesh["faces"][keep])
    index = np.full(len(mesh["rest"]), -1, dtype=int)
    index[used] = np.arange(len(used))
    faces = index[mesh["faces"][keep]]
    _, top = topology(mesh["initial"][used], faces)
    if top["components"] != 1 or len(top["boundary_loops"]) != 2:
        raise ValueError(f"Extracted sleeve must be connected with two real openings: components={top['components']}, boundaries={[len(x) for x in top['boundary_loops']]}, faces={len(faces)}")
    key = hashlib.sha256((sha(shirt/"manifest.json")+side+sha(__file__)).encode()).hexdigest()
    out = Path(cache)/key[:20]
    out.mkdir(parents=True, exist_ok=False)
    extra = {"face_uv_m": mesh["face_uv_m"][keep]} if "face_uv_m" in mesh else {}
    np.savez(out/"mesh.npz", rest=mesh["rest"][used], initial=mesh["initial"][used],
             faces=faces, uv=mesh["uv"][used], rest_areas=mesh["rest_areas"][keep], **extra)
    write(out/"semantics.json", {"boundary_loops": top["boundary_loops"],
                                "source_vertex_indices": used.tolist(),
                                "source_face_indices": np.where(keep)[0].tolist(),
                                "source_panels": [side+"_sleeve_f", side+"_sleeve_b"]})
    for name in ("weave.png", "appearance.json", "physics.json"):
        shutil.copyfile(shirt/name, out/name)
    physics = json.loads((out/"physics.json").read_text())
    material = src["surface_material"]
    physics["mass_kg"] = float(mesh["rest_areas"][keep].sum()*
                               material["density"]*material["surface_thickness"])
    write(out/"physics.json", physics)
    if src.get("scanned_fabric"):
        shutil.copytree(shirt/src["scanned_fabric"], out/src["scanned_fabric"])
    usd_mesh(out/"visual.usda", mesh["initial"][used], faces, mesh["uv"][used],
             src["parameters"].get("color", [.7, .2, .1]))
    manifest = dict(src, category="sleeve", name=side+"_sleeve", content_hash=key,
                    physics=physics,
                    topology=top, dimensions_m=top["dimensions_m"],
                    source={"derived_from": src["content_hash"], "method": "panel/stitch membership crop"},
                    validated_capabilities=["connected_mesh_two_openings"])
    manifest["file_hashes"] = {str(p.relative_to(out)): sha(p) for p in out.rglob("*") if p.is_file()}
    write(out/"manifest.json", manifest)
    return out


def fluid_bundle(spec, cache):
    """Finite initial water and compound-collider container recipe."""
    allowed = {"name", "samples", "spacing_m", "density_kg_m3", "isosurface", "instruction", "container_shape"}
    if set(spec)-allowed:
        raise ValueError("Unknown fluid parameter")
    samples = spec.get("samples", [12, 12, 12])
    if len(samples) != 3 or any(type(n) is not int or not 1 <= n <= 40 for n in samples):
        raise ValueError("samples must be three integers in [1,40]")
    spacing, density = float(spec.get("spacing_m", .006)), float(spec.get("density_kg_m3", 1000.))
    if not .003 <= spacing <= .01 or not 500 <= density <= 1500 or np.prod(samples) > 20000:
        raise ValueError("Fluid probe scale exceeds validated authoring bounds")
    if max(samples[:2])*spacing > .11 or samples[2]*spacing > .115:
        raise ValueError("Initial water must fit in the source cavity")
    nx, ny, nz = samples
    shape = spec.get("container_shape", "round")
    if shape not in ("box", "round"):
        raise ValueError("container_shape must be box or round")
    if shape == "round" and np.hypot((nx-1)*spacing/2, (ny-1)*spacing/2) > .054:
        raise ValueError("Initial water grid does not fit round cup")
    initial = np.array([((i-(nx-1)/2)*spacing, (j-(ny-1)/2)*spacing, .025+k*spacing)
                        for k in range(nz) for j in range(ny) for i in range(nx)], np.float32)
    mass = density*spacing**3
    key = hashlib.sha256(json.dumps({"spec": spec, "builder": sha(__file__)}, sort_keys=True).encode()).hexdigest()
    out = Path(cache)/key[:20]
    if (out/"manifest.json").exists():
        manifest = json.loads((out/"manifest.json").read_text())
        if not all(sha(out/f) == h for f, h in manifest["file_hashes"].items()):
            raise ValueError("Cached water bundle changed")
        return out
    out.mkdir(parents=True, exist_ok=False)
    np.savez(out/"initial.npz", positions=initial, velocities=np.zeros_like(initial))
    write(out/"request.json", spec)
    physics = {"samples": samples, "spacing_m": spacing, "density_kg_m3": density,
               "container_shape": shape,
               "particle_mass_kg": mass, "mass_kg": float(len(initial)*mass), "particle_count": len(initial),
               "mass_convention": "107.3 documented cube: density * (2 * fluidRestOffset)^3",
               "gravity_m_s2": 9.81, "friction": .2, "adhesion": 0., "viscosity": .001,
               "solver_iterations": 16, "rest_offset_m": spacing/(2*.6),
               "contact_offset_m": spacing/(2*.99*.6),
               "particle_contact_offset_m": spacing/(2*.99*.6), "fluid_rest_offset_m": spacing/2}
    write(out/"physics.json", physics)
    write(out/"containers.json", {"source": {"type": "compound_round_cup" if shape == "round" else "compound_box_cup",
        "cavity_m": [.12, .12, .14], "radial_wall_segments": 32 if shape == "round" else None,
        "wall_m": .01, "rigid_mass_kg": .15, "open_top": True},
        "target": {"type": "compound_box_basin", "cavity_m": [.26, .26, .08], "static": True}})
    write(out/"render.json", {"isosurface": bool(spec.get("isosurface", True)),
        "smoothing": False, "anisotropy": True, "water_ior": 1.333, "bounded_process": True,
        "smoothing_status": "Disabled until separate simulationPoints readback is verified"})
    m = {"schema": "fluid.pbd.107.3.v1", "asset_kind": "fluid", "provider": "procedural",
         "name": spec.get("name", "finite_water"), "content_hash": key, "parameters": spec,
         "physics": physics, "dimensions_m": [.14, .14, .15],
         "source": {"url": "https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.3/dev_guide/particles/particles.html",
                    "license": "project-generated geometry; installed NVIDIA runtime is not redistributed"},
         "runtime_asset": {"format": "native_fluid", "manifest": "manifest.json", "initial": "initial.npz"},
         "validated_capabilities": [], "validation": "Requires native runtime acceptance"}
    m["file_hashes"] = {p.name: sha(p) for p in out.iterdir() if p.is_file()}
    write(out/"manifest.json", m)
    return out
