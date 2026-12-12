"""Load the editable reference scene and apply the selected instance."""
import json
from pathlib import Path
import random

from task_seed_instances import apply

ROOT = Path(__file__).resolve().parent
PEDALS = {"gas": "油门", "brake": "刹车", "clutch": "离合"}


def set_pedals(scene, seed):
    order = random.Random(f"C04-single-sequence-v2:{seed}").sample(list(PEDALS), 3)
    previous = scene["pedal_order"]
    for label in scene["labels"]:
        if label["text"] == "  >  ".join(previous).upper():
            label["text"] = "  >  ".join(order).upper()
    design = scene["design"]
    instruction = design["public_instruction"]
    design["public_instruction"] = instruction.replace(
        " → ".join(PEDALS[key] for key in previous),
        " → ".join(PEDALS[key] for key in order),
    )
    for i, key in enumerate(order, 1):
        design["scoring"]["items"][i]["label"] = f"第{i}步：{PEDALS[key]}"
        design["interaction_sequence"][i - 1] = PEDALS[key] + "踩到底并松开"
    scene["pedal_order"] = design["pedal_order"] = order


def scene(task, *, seed=1001):
    spec = json.loads((ROOT / "scenes" / f"{task}.json").read_text())
    spec["design"] = json.loads((ROOT / "tasks" / f"{task}.json").read_text())
    spec["seed"] = int(seed)
    if task == "C04":
        set_pedals(spec, int(seed))
    return apply(spec)
