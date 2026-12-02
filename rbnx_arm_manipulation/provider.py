"""Package-local lifecycle entry; no sibling workspace imports."""

import importlib
import json
from pathlib import Path
from robonix_api import Err, Ok, Service
from .motion import ArmManipulation
from .wire import AtlasClient, respond

provider = Service(
    id="arm_manipulation",
    namespace="robonix/service/arm_manipulation",
    pkg_root=Path(__file__).resolve().parents[1],
)
component = None
client = None


@provider.on_init
def initialize(config):
    global component, client
    try:
        bindings = {
            group: config[key] for group, key in {"arm": "arm_provider_id"}.items()
        }
        bindings["description"] = config.get(
            "robot_description_provider_id", config["arm_provider_id"]
        )
        client = AtlasClient(provider, bindings)
        component = ArmManipulation(config, client)
        return Ok()
    except Exception as error:
        return Err(str(error))


@provider.on_activate
def activate():
    return Ok() if component is not None else Err("Provider must be initialized")


@provider.on_shutdown
@provider.on_deactivate
def shutdown():
    if client is not None:
        client.close()
    return Ok()


def dispatch(tool, request):
    if component is None:
        raise RuntimeError("Provider must be initialized")
    handler = getattr(component, tool)
    return (
        handler(json.loads(request.request_json))
        if hasattr(request, "request_json")
        else handler()
    )


TOOLS = {
    "ensure_ready": (
        "Exchange",
        "Check arm readiness; optionally enable once through the configured standard arm primitive and verify measured ready/stationary feedback. request_json: auto_enable (default false), timeout_s (default 10). Does not move, clear faults or switch control modes.",
    ),
    "inspect": (
        "Empty",
        "Read measured arm readiness, capabilities and configured motion backend; no enabling or movement.",
    ),
    "plan_motion": (
        "Exchange",
        "Check the supplied poses/segments with the configured backend; returns the actual check level. No movement.",
    ),
    "move_to_pose": (
        "Exchange",
        "Start a configured free/linear move to an SI base-frame pose. Poll status; command acceptance is not arrival.",
    ),
    "move_to_joints": (
        "Exchange",
        "Start an SI joint-target move using the configured arm. Poll status to measured completion.",
    ),
    "move_to_named": (
        "Exchange",
        "Move to a deployment-owned named pose at the supplied speed_scale. Poll status to completion.",
    ),
    "status": (
        "Exchange",
        "Read the specified asynchronous motion operation; failures may include error_code and diagnostics.",
    ),
    "stop": (
        "Empty",
        "Explicitly stop the arm and verify measured stationary feedback. Does not stop or release the end effector.",
    ),
    "cancel": (
        "Exchange",
        "Cancel the specified active motion and confirm its final status.",
    ),
}


def register(tool, message, description):
    types = importlib.import_module("pick_pilot_mcp")
    response_type = getattr(types, message + "_Response")

    async def handler(request):
        return await respond(response_type, dispatch, tool, request)

    handler.__name__ = tool
    handler.__annotations__ = {
        "request": getattr(types, message + "_Request"),
        "return": response_type,
    }
    provider.mcp("robonix/service/arm_manipulation" + "/" + tool, description=description)(
        handler
    )


for name, (message, description) in TOOLS.items():
    register(name, message, description)

if __name__ == "__main__":
    provider.run()
