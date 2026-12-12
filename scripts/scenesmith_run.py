#!/usr/bin/env python3
"""Run the unmodified SceneSmith floor-plan workflow with a local model provider.

Restarting at the initial waiting checkpoint is safe: no scene mutation has yet
occurred. Later checkpoints require a new output directory/revision; existing
side effects are never silently replayed as a general resume guarantee.
"""
import argparse
import asyncio
import dataclasses
import json
import logging
import os
import socket
import sys
from pathlib import Path


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--source", type=Path, required=True)
    p.add_argument("--workspace", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--project", default="scenesmith_room")
    p.add_argument("--revision", type=int, default=1)
    p.add_argument("--prompt", required=True)
    p.add_argument("--wait-timeout", type=float, default=3600)
    p.add_argument("--budget-group")
    args = p.parse_args()
    # This wrapper supports an explicit safe checkpoint, not arbitrary replay of
    # partially completed room tools. Completed invocations are immutable.
    invocation_path = args.output/"invocation.json"
    if invocation_path.exists():
        old = json.loads(invocation_path.read_text())
        if (old["prompt"],old["project"],old["revision"]) != (args.prompt,args.project,args.revision):
            raise ValueError("Output directory belongs to different frozen inputs; use a new candidate directory")
        if (args.output/"completed.json").exists():
            print("Existing completed native SceneSmith result: " + str(args.output/"completed.json"))
            return
        if any((args.output/"model_calls").glob("*.consumed.json")):
            raise RuntimeError("Cannot replay partially consumed tools; retain evidence and resume from a validated scene checkpoint or new candidate")
    sys.path[:0] = [str(args.source.resolve()), str(Path(__file__).resolve().parents[1]/"src")]
    # No upstream model fallback or remote tracing. Retrieval isn't needed for
    # this room-only run; bundled upstream materials provide the two finishes.
    for name in ("OPENAI_API_KEY", "OPENAI_TRACING_KEY", "GOOGLE_API_KEY", "ANTHROPIC_API_KEY"):
        os.environ.pop(name, None)
    os.environ["OPENAI_AGENTS_DISABLE_TRACING"] = "1"
    original_connect = socket.socket.connect
    def local_only(sock, address):
        if isinstance(address, tuple) and address[0] not in {"127.0.0.1", "localhost", "::1"}:
            raise RuntimeError("SceneSmith Codex run blocks external network: " + str(address[0]))
        return original_connect(sock, address)
    socket.socket.connect = local_only

    from agents import set_tracing_disabled
    from omegaconf import OmegaConf
    from autobench.jobs import atomic_json
    from autobench.providers.scenesmith_codex import CodexSceneSmithProvider
    from scenesmith.floor_plan_agents.stateful_floor_plan_agent import StatefulFloorPlanAgent
    from scenesmith.utils.logging import ConsoleLogger

    set_tracing_disabled(True)
    args.output.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, handlers=[logging.StreamHandler(),
                        logging.FileHandler(args.output/"runner.log")])
    cfg = OmegaConf.merge(
        OmegaConf.load(args.source/"configurations/floor_plan_agent/base_floor_plan_agent.yaml"),
        OmegaConf.load(args.source/"configurations/floor_plan_agent/stateful_floor_plan_agent.yaml"))
    cfg.openai.service_tier = None
    cfg.materials.use_retrieval_server = False
    cfg.session_memory.enabled = False
    cfg.session_memory.intra_turn_observation_stripping.enabled = False
    cfg.rendering.render_size = 512
    cfg.rendering.blender_server_port_range = [8520, 8530]
    for entry in cfg.agents.values():
        entry.max_turns = 30
    provider = CodexSceneSmithProvider(args.workspace, args.project, args.revision,
                                     args.output/"model_calls", budget_group=args.budget_group,
                                     wait_timeout=args.wait_timeout)
    class LocalFloorPlanAgent(StatefulFloorPlanAgent):
        def _create_run_config(self):
            original = super()._create_run_config()
            return dataclasses.replace(original, model_provider=provider, tracing_disabled=True)
    atomic_json(args.output/"invocation.json", {
        "prompt": args.prompt, "project": args.project, "revision": args.revision,
        "entrypoint": "StatefulFloorPlanAgent.generate_house_layout",
        "configuration": OmegaConf.to_container(cfg, resolve=True),
        "upstream_source": str(args.source.resolve()), "paid_api_enabled": False,
        "scope": "native room floor-plan workflow; furniture stage not requested"})
    agent = LocalFloorPlanAgent(cfg=cfg, logger=ConsoleLogger(args.output))
    try:
        layout = asyncio.run(agent.generate_house_layout(args.prompt, args.output/"floor_plans"))
        atomic_json(args.output/"completed.json", {"layout": layout.to_dict(),
                                                  "job_state": "completed"})
    finally:
        agent.cleanup()


if __name__ == "__main__":
    main()
