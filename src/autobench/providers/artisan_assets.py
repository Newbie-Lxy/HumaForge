"""Read-only asset normalization; runtime paths remain local configuration."""
from __future__ import annotations
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

def describe_capabilities():
    return {"provider":"artisan", "schema_version":"1", "interactive":True,
        "joint_types":["fixed","revolute","continuous","prismatic"],
        "units":{"length":"m","mass":"kg","time":"s","angle":"rad"},
        "frame":{"handedness":"right","up":"+Z","front":"+Y","quaternion":"wxyz"},
        "generation_driver":"codex_session", "paid_api_fallback":False,
        "couplings":"Source SDK can author them; unvalidated backend mappings must reject, not silently drop.",
        "stages":["intake","blueprint","coding","review","compile","motion","physics","export"],
        "acceptance":"Asset gate evidence and robot task evidence are separate."}

def search(root, required_joint_type=None):
    root=Path(root)
    manifest=root/"results/accepted_robot_assets.json"
    result=[]
    for asset in json.loads(manifest.read_text())["assets"]:
        urdf=root/asset["urdf"]
        info=normalize(urdf, asset["id"], root/asset["operation_annotations"])
        if required_joint_type and not any(j["type"]==required_joint_type for j in info["joints"]): continue
        result.append(info | {"historical_acceptance":asset,"manifest_source":str(manifest)})
    return result

def normalize(urdf, asset_id, manipulation=None):
    urdf=Path(urdf).resolve(); root=ET.parse(urdf).getroot()
    links=[]; joints=[]; resources=[]
    for node in root.findall("link"):
        mass=node.find("inertial/mass")
        links.append({"semantic_id":f"{asset_id}/part/{node.attrib['name']}",
            "source_link":node.attrib["name"],
            "mass_kg":float(mass.attrib["value"]) if mass is not None else None})
    for node in root.findall("joint"):
        axis=node.find("axis"); limits=node.find("limit"); dynamics=node.find("dynamics")
        origin=node.find("origin")
        xyz=[float(v) for v in origin.attrib.get("xyz","0 0 0").split()] if origin is not None else [0.,0.,0.]
        r,p,y=([float(v) for v in origin.attrib.get("rpy","0 0 0").split()] if origin is not None else [0.,0.,0.])
        cr,sr=math.cos(r/2),math.sin(r/2); cp,sp=math.cos(p/2),math.sin(p/2); cy,sy=math.cos(y/2),math.sin(y/2)
        quat=[cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy]
        joints.append({"semantic_id":f"{asset_id}/joint/{node.attrib['name']}",
            "source_joint":node.attrib["name"], "type":node.attrib["type"],
            "parent_link":node.find("parent").attrib["link"],
            "child_link":node.find("child").attrib["link"],
            "pose":{"parent_frame":node.find("parent").attrib["link"],"xyz":xyz,"quaternion_wxyz":quat},
            "axis":[float(v) for v in axis.attrib["xyz"].split()] if axis is not None else None,
            "limits":{k:float(v) for k,v in limits.attrib.items()} if limits is not None else None,
            "dynamics":{k:float(v) for k,v in dynamics.attrib.items()} if dynamics is not None else None,
            "backend_checks":"unverified by normalization"})
    for node in root.findall(".//mesh"):
        filename=node.attrib["filename"]
        if filename.startswith("package://"):
            resources.append({"uri":filename,"sha256":None,"unresolved":True}); continue
        path=(urdf.parent/filename).resolve()
        resources.append({"uri":filename,"sha256":hashlib.sha256(path.read_bytes()).hexdigest()})
    operations=json.loads(Path(manipulation).read_text()) if manipulation else None
    return {"id":asset_id,"type":"AssetBundle","schema_version":"1",
        "source":{"format":"urdf","path":str(urdf),"sha256":hashlib.sha256(urdf.read_bytes()).hexdigest()},
        "links":links,"joints":joints,"resources":resources,"operations":operations,
        "binding_map":{j["semantic_id"]:{"urdf_joint":j["source_joint"],"usd_prim":None,"runtime_index":None} for j in joints},
        "unknown":["USD/runtime mapping until backend import","contact interaction success until simulation"]}
