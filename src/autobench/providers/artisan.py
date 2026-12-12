"""Artisan's original provider contract backed by durable local DecisionJobs.

No remote client, credential lookup, nested Codex process, or paid fallback exists.
Original messages (including media), tools and system prompt are kept verbatim.
"""
from __future__ import annotations
import asyncio
import hashlib
import json
from pathlib import Path
from autobench.jobs import JobStore

RESPONSE_SCHEMA = {"type": "object", "required": ["content", "tool_calls"],
    "properties": {"content": {"type": "string"}, "tool_calls": {"type": "array",
      "items": {"type": "object", "required": ["name", "arguments"],
        "properties": {"name": {"type": "string"}, "arguments": {"type": "object"}},
        "additionalProperties": False}}}, "additionalProperties": False}

class ArtisanJobProvider:
    supports_native_cost_compaction = False

    def __init__(self, workspace, project_id, revision, role="artisan.design", model_id="gpt-6-astra", budget_group=None, **kwargs):
        self.store = JobStore(Path(workspace))
        self.project_id, self.revision, self.role = project_id, revision, role
        # Model id is only used by Artisan's original display/cost registry.
        # Actual model identity is supplied by the current session's worker.
        self.model_id = model_id
        self.budget_group = budget_group

    def build_request_preview(self, *, system_prompt, messages, tools):
        return {"driver": "codex_session", "paid_api_enabled": False,
                "message_count": len(messages), "tool_count": len(tools)}

    async def prepare_next_request(self, **kwargs):
        from pipeline.llm.base import PrepareRequestResult
        return PrepareRequestResult()

    async def close(self):
        pass

    async def generate_with_tools(self, system_prompt, messages, tools):
        media = []
        def collect(value):
            if isinstance(value, list):
                for item in value: collect(item)
            elif isinstance(value, dict):
                if value.get("type") == "input_image" and value.get("image_path"):
                    path = Path(value["image_path"]).resolve()
                    blob = path.read_bytes()
                    sha = hashlib.sha256(blob).hexdigest()
                    cache = self.store.root / "media" / (sha + path.suffix)
                    cache.parent.mkdir(parents=True, exist_ok=True)
                    if not cache.exists(): cache.write_bytes(blob)
                    media.append({"original_path": str(path), "frozen_path": str(cache),
                                  "sha256": sha, "bytes": len(blob)})
                for item in value.values(): collect(item)
        collect(messages)
        context = {"system_prompt": system_prompt, "messages": messages, "tools": tools,
                   "media_manifest": media,
                   "provider_contract": "artisan.generate_with_tools.v1",
                   "paid_api_enabled": False,
                   "worker_instruction": "Return one assistant turn. Request only listed tools; the original Artisan harness executes them. Never claim tools were executed."}
        digest = hashlib.sha256(json.dumps(context, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
        from .recovery import resolve_native_job
        job = self.store.create(self.project_id, self.revision, self.role,
            "Answer the frozen Artisan internal provider request", context=context,
            output_schema=RESPONSE_SCHEMA,
            budget_group=self.budget_group,
            idempotency_key=f"{self.project_id}:{self.revision}:{self.role}:{digest}")
        job = resolve_native_job(self.store, job)
        result = await asyncio.to_thread(self.store.wait, job["job_id"])
        if result["status"] != "completed":
            raise RuntimeError(f"Artisan DecisionJob {job['job_id']}: {result['status']}")
        response = result["output"]
        names = {t.get("function", t)["name"] for t in tools}
        calls = []
        for i, call in enumerate(response["tool_calls"]):
            if call["name"] not in names:
                raise ValueError(f"Unknown Artisan tool: {call['name']}")
            calls.append({"id": f"call_{job['job_id']}_{i}", "type": "function",
                "function": {"name": call["name"], "arguments": json.dumps(call["arguments"], ensure_ascii=False)}})
        execution = result.get("execution", {})
        driver = execution.get("driver", "unknown")
        paid_calls = execution.get("paid_api_calls")
        if paid_calls is None and (execution.get("offline_contract") is True or driver in {"codex_session", "codex"}):
            paid_calls = 0
        return {"content": response["content"], "tool_calls": calls, "usage": None,
            "_meta": {"driver": driver, "job_id": job["job_id"],
                      "worker_execution": execution, "actual_tokens": execution.get("usage", execution.get("tokens")),
                      "actual_cost": execution.get("cost_usd"), "paid_api_calls": paid_calls,
                      "native_usage_note": "Native usage remains unavailable; actual worker accounting is preserved separately."}}

def install(workspace, project_id, revision, budget_group=None):
    """Replace only factory aliases in this process, leaving upstream files intact."""
    import importlib
    for module_name, role in (("pipeline.llm.factory", "artisan.generic"),
            ("pipeline.agents._llm", "artisan.generic"),
            ("pipeline.agents.design_harness", "artisan.design"),
            ("pipeline.harness_sdk", "artisan.coding"),
            ("pipeline.harness_review", "artisan.review")):
        module = importlib.import_module(module_name)
        def factory(config, _role=role, **kwargs):
            return ArtisanJobProvider(workspace, project_id, revision, role=_role,
                                      model_id=config.model_id or "gpt-6-astra", budget_group=budget_group)
        module.create_provider_client = factory
