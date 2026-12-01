"""Documented ROSA workflow bridge for discovered built-in skills.

Only workflows created by this process can be controlled. An RPC timeout never
implies that a physical action stopped; job status and workflow id are retained.
"""
import asyncio
import json


async def current(view, timeout=2.0):
    async def read():
        async with view.subscribe() as subscription:
            async for snapshot in subscription:
                if snapshot.kind == "current":
                    return snapshot.value
                if snapshot.kind == "completed":
                    break
        raise RuntimeError("state_unavailable")
    return await asyncio.wait_for(read(), timeout)


class BehaviorBridge:
    ALLOWED = {"Navigation", "Localization", "Lift"}

    def __init__(self, context, unwrap, jsonable):
        from rosa.behavior import (SkillCatalog, WorkflowRepository, WorkflowScheduler,
                                   CreateWorkflowInput, SkillRef)
        self.catalog = context.get_system_service(SkillCatalog, "skill-catalog")
        self.repository = context.get_system_service(WorkflowRepository, "workflow-repository")
        self.scheduler = context.get_system_service(WorkflowScheduler, "workflow-scheduler")
        self.CreateWorkflowInput = CreateWorkflowInput
        self.SkillRef = SkillRef
        self.unwrap, self.jsonable = unwrap, jsonable
        self.jobs = {}
        self.lock = asyncio.Lock()

    async def dispatch(self, method, params):
        if method == "skills.list":
            return {"skills": self.jsonable(self.unwrap(await self.catalog.list_skills(None)))}
        if method == "skills.start":
            kind, ident = params.get("skill"), params.get("action_id")
            if kind not in self.ALLOWED or not isinstance(ident, str) or not ident:
                raise ValueError("invalid_skill_or_action_id")
            instruction = params.get("instruction")
            if not isinstance(instruction, dict):
                raise ValueError("instruction_required")
            async with self.lock:
                if ident in self.jobs:
                    raise ValueError("duplicate_action_id")
                if any(j["state"] not in ("succeeded", "failed", "stopped") for j in self.jobs.values()):
                    raise RuntimeError("workflow_active_or_state_unknown")
                found = self.unwrap(await self.catalog.list_skills(None))
                matches = [s for s in found if s.metadata.skill_id == kind]
                # Resolve package/version on the robot; never guess between docs examples.
                if not matches or len({s.package_id for s in matches}) != 1:
                    raise RuntimeError("skill_missing_or_ambiguous:" + kind)
                selected = max(matches, key=lambda s: s.metadata.version if s.metadata.version is not None else -1)
                ref = self.SkillRef(package_id=selected.package_id, skill_id=kind,
                                    version=selected.metadata.version)
                workflow = self.unwrap(await self.repository.create_workflow(self.CreateWorkflowInput(
                    name="Phanthy Motus " + ident, skill_ref=ref, description="Cruzr Y1 driver",
                    icon=None, preset_instruction=json.dumps(instruction, allow_nan=False))))
                job = {"action_id": ident, "workflow_id": workflow.id, "skill": kind,
                       "state": "starting", "result": None}
                self.jobs[ident] = job
                # Preserve workflow id even if start returns an ambiguous transport error.
                try:
                    self.unwrap(await self.scheduler.start_workflow(workflow.id))
                except Exception:
                    job["state"] = "unknown"
                    raise
                job["state"] = "running"
                return dict(job)
        ident = params.get("action_id")
        if ident not in self.jobs:
            raise ValueError("unknown_action_id")
        job = self.jobs[ident]
        if method == "skills.status" and job["state"] in ("succeeded", "failed", "stopped"):
            return dict(job)
        if method == "skills.status":
            status = (await current(self.scheduler.observe_workflow_status(job["workflow_id"]))).skill_status
            state = status.state.name
            job.update(state=state, result=self.jsonable(status.result),
                       progress=self.jsonable(status.progress))
            return dict(job)
        operations = {"skills.pause": self.scheduler.pause_workflow,
                      "skills.resume": self.scheduler.resume_workflow,
                      "skills.stop": self.scheduler.stop_workflow}
        if method in operations:
            self.unwrap(await operations[method](job["workflow_id"]))
            return {**job, "accepted": True}
        raise ValueError("unknown_method")
