"""SceneSmith's Agents SDK model boundary backed exclusively by durable Codex jobs.

Import this module inside the isolated SceneSmith environment. No credentials or
HTTP clients are created. Images, function schemas and native response items are
retained, rather than converted into a text-only prompt.
"""
from __future__ import annotations

import asyncio
import dataclasses
import json
import time
from pathlib import Path

from agents import Model, ModelProvider
from agents.items import ModelResponse
from agents.usage import Usage
from openai.types.responses import ResponseFunctionToolCall, ResponseOutputMessage

from autobench.jobs import JobStore, atomic_json, digest


def plain(value):
    if hasattr(value, "model_dump"):
        return plain(value.model_dump(mode="json"))
    if dataclasses.is_dataclass(value):
        return plain(dataclasses.asdict(value))
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    # Timeout configuration is metadata, never model/media payload.
    if hasattr(value, "as_dict"):
        return plain(value.as_dict())
    raise TypeError(f"Cannot preserve request value: {type(value).__name__}")


def execution_metadata(result):
    execution=plain(result.get('execution',{}))
    driver=execution.get('driver')
    codex=driver in {'codex','codex_session','current_codex_session'}
    offline=execution.get('offline_contract') is True
    return {'actual_driver':driver,'execution':execution,
            'model':execution.get('model_returned') or execution.get('model') or execution.get('model_requested'),
            'usage':execution.get('usage'),'tokens':execution.get('tokens'),
            'cost_usd':execution.get('cost_usd'),
            'paid_api_calls':0 if codex or offline else execution.get('paid_api_calls'),
            'offline_contract':execution.get('offline_contract')}


class CodexSceneSmithModel(Model):
    def __init__(self, provider, model_name):
        self.provider = provider
        self.model_name = model_name

    async def get_response(self, system_instructions, input, model_settings,
                           tools, output_schema, handoffs, tracing, **kwargs):
        if handoffs:
            raise NotImplementedError("SceneSmith Codex handoffs require explicit support")
        if any(kwargs.get(k) is not None for k in ("previous_response_id", "conversation_id", "prompt")):
            raise NotImplementedError("Remote conversation/prompt references cannot be resolved by a local Codex job")
        native_schema = (output_schema.json_schema() if output_schema and
                         not output_schema.is_plain_text() else None)
        context = {
            "system_instructions": system_instructions,
            "messages": plain(input),
            "tools": [{"type": "function", "name": t.name,
                       "description": t.description,
                       "parameters": plain(t.params_json_schema),
                       "strict": t.strict_json_schema} for t in tools],
            "structured_output_schema": native_schema,
            "model_settings": plain(model_settings),
            "requested_upstream_model": self.model_name,
            "response_contract": "Native Responses output items: message or function_call",
            "call_site": "SceneSmith StatefulFloorPlanAgent -> agents.Runner -> Model.get_response",
        }
        # Old native probes used a context-only key. Keep those resumable in the
        # same revision; new work namespaces keys by revision so a legitimate
        # new project snapshot can issue an otherwise identical model request.
        legacy_key = "scenesmith:" + digest(context)
        key = "scenesmith:" + str(self.provider.revision) + ':' + digest(context)
        with self.provider.store.db() as db:
            existing=db.execute('SELECT revision FROM jobs WHERE key=?',
                (self.provider.project_id+':'+legacy_key,)).fetchone()
            if existing and existing[0]==self.provider.revision:key=legacy_key
        from .recovery import resolve_native_job
        job = self.provider.store.create(
            self.provider.project_id, self.provider.revision,
            role="scenesmith.internal", objective="Execute the frozen native SceneSmith model request",
            context=context,
            output_schema={"type": "object", "required": ["items"],
                           "properties": {"items": {"type": "array", "minItems": 1}}},
            budget_group=self.provider.budget_group, idempotency_key=key)
        job = resolve_native_job(self.provider.store, job)
        atomic_json(self.provider.evidence_dir / "waiting.json", {
            "job_id": job["job_id"], "input_digest": job["input_digest"],
            "paid_api_enabled": False, "checkpoint": "before_model_response"})
        started = time.monotonic()
        result = await asyncio.to_thread(self.provider.store.wait, job["job_id"],
                                        poll_seconds=0.2, timeout=self.provider.wait_timeout)
        if result["status"] != "completed":
            raise RuntimeError(f"SceneSmith model job {job['job_id']}: {result['status']}")
        items = []
        for item in result["output"]["items"]:
            if item.get("type") == "function_call":
                if item["name"] not in {t.name for t in tools}:
                    raise ValueError("Model requested an unavailable SceneSmith tool")
                items.append(ResponseFunctionToolCall.model_validate(item))
            elif item.get("type") == "message":
                items.append(ResponseOutputMessage.model_validate(item))
            else:
                raise NotImplementedError(f"Unsupported native response: {item.get('type')}")
        atomic_json(self.provider.evidence_dir / (job["job_id"] + ".consumed.json"), {
            "job_id": job["job_id"], "input_digest": job["input_digest"],
            "response_item_types": [v.type for v in items],
            "waiting_wall_seconds": time.monotonic() - started,
            **execution_metadata(result),
            "sdk_usage_note": "SDK requires numeric counters; zero is a sentinel, true usage unknown"})
        return ModelResponse(output=items, usage=Usage(requests=1),
                             response_id="codex_" + job["job_id"])

    async def stream_response(self, *args, **kwargs):
        raise NotImplementedError("SceneSmith Codex bridge supports non-streaming calls only")
        yield


class CodexSceneSmithProvider(ModelProvider):
    def __init__(self, workspace, project_id, revision, evidence_dir,
                 budget_group=None, wait_timeout=3600):
        self.store = JobStore(workspace)
        self.project_id, self.revision = project_id, revision
        self.budget_group = budget_group or project_id
        self.evidence_dir = Path(evidence_dir)
        self.evidence_dir.mkdir(parents=True, exist_ok=True)
        self.wait_timeout = wait_timeout

    def get_model(self, model_name=None):
        return CodexSceneSmithModel(self, model_name or "codex-session")
