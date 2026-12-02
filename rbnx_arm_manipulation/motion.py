"""Model/trajectory and explicitly limited native motion backends."""

from collections import OrderedDict
import threading
import time

import numpy as np

from .geometry import finite_vector
from .scene import Workcell, bounded, near


class ArmManipulation:
    def __init__(self, config, client):
        self.workcell = Workcell(config)
        self.client = client
        self.targets = OrderedDict()
        self.lock = threading.RLock()

    def inspect(self):
        state = self.client.call("arm", "state_snapshot")
        capabilities = self.client.call("arm", "arm_capabilities")
        backend = self.workcell.config["motion_backend"]
        available = (
            backend == "native_pose"
            and self.workcell.config.get("allow_native_pose") is True
            and all(
                capabilities.get(name)
                for name in ("native_pose_move", "native_linear_move", "stop")
            )
            and capabilities["frame_id"] == self.workcell.frame
        )
        model_available = (
            backend == "model_trajectory"
            and capabilities.get("execute_trajectory") is True
            and capabilities.get("frame_id") == self.workcell.frame
        )
        available |= model_available
        return {
            **state,
            "motion_backend": backend,
            "available": available,
            "enable_supported": capabilities.get("ensure_enabled") is True,
            "check_level": "sampled_collision"
            if model_available
            else "endpoint_only"
            if available
            else "unavailable",
        }

    def ensure_ready(self, request):
        """Optionally enable once, then verify fresh ready/stationary feedback."""
        auto_enable = request.get("auto_enable", False)
        if type(auto_enable) is not bool:
            raise ValueError("INVALID_CONFIG: auto_enable must be boolean")
        timeout = bounded(request.get("timeout_s", 10.0), 0.1, 60, "enable timeout")
        with self.lock:
            state = self.inspect()
            if not state["available"]:
                raise ValueError("MISSING_CAPABILITY: motion backend is unavailable")
            if state["faults"] or not state["stationary"]:
                raise ValueError(
                    f"DEVICE_NOT_READY: enable requires a stationary, fault-free arm: {state['faults']}"
                )
            if state["enabled"]:
                if not state["ready"]:
                    raise ValueError("DEVICE_NOT_READY: enabled arm is not ready")
                return {**state, "enable_attempted": False}
            if not auto_enable:
                raise ValueError(
                    "DEVICE_NOT_READY: arm is disabled; automatic enable is off"
                )
            if not state["enable_supported"]:
                raise ValueError(
                    "MISSING_CAPABILITY: arm does not advertise optional arm/ensure_enabled"
                )
            deadline = time.monotonic() + timeout
            try:
                self.client.call("arm", "ensure_enabled")
            except ValueError:
                # A semantic rejection is definitive; never replay it here.
                raise
            except Exception as error:
                raise ValueError(
                    f"ENABLE_OUTCOME_UNKNOWN: enable request was not confirmed: {error}"
                ) from error
            while True:
                try:
                    state = self.inspect()
                except Exception as error:
                    raise ValueError(
                        f"ENABLE_OUTCOME_UNKNOWN: cannot verify enabled feedback: {error}"
                    ) from error
                if not state["available"] or state["faults"]:
                    raise ValueError(
                        f"DEVICE_NOT_READY: arm is not ready after enable: {state['faults']}"
                    )
                if state["enabled"] and state["ready"] and state["stationary"]:
                    if time.monotonic() > deadline:
                        raise ValueError("ENABLE_TIMEOUT: arm readiness was confirmed after the configured enable budget")
                    return {**state, "enable_attempted": True}
                if time.monotonic() >= deadline:
                    raise ValueError(
                        "ENABLE_OUTCOME_UNKNOWN: enable was issued but ready feedback was not confirmed before timeout"
                    )
                time.sleep(0.1)

    def _model(self):
        from .robot_model import ModelPlanner

        description = self.client.call("description", "model")
        if description.get("collision_model_complete") is not True:
            raise ValueError(
                "MISSING_CAPABILITY: publish a complete robot, tool and workcell collision model"
            )
        return ModelPlanner(description, self.workcell)

    def _require_ready(self):
        state = self.inspect()
        if not state["available"]:
            raise ValueError(
                "MISSING_CAPABILITY: configured motion backend is unavailable"
            )
        if not state["enabled"] or not state["ready"]:
            raise ValueError(
                f"DEVICE_NOT_READY: enabled={state['enabled']}, faults={state['faults']}"
            )
        return state

    def _check_pose(self, value):
        value = self.workcell.validate_pose(value)
        self.client.exchange("arm", "check_pose", {"pose": value})
        return value

    def plan_motion(self, request):
        state = self._require_ready()
        if not 1 <= len(request["poses"]) <= 65:
            raise ValueError("Expected one to 65 poses")
        if self.workcell.config["motion_backend"] == "model_trajectory":
            planner = self._model()
            route = planner.plan(
                state["joints_rad"],
                request.get(
                    "segments",
                    [{"pose": value, "path": "free"} for value in request["poses"]],
                ),
            )
            return {
                "check_level": "sampled_collision",
                "poses_checked": len(request["poses"]),
                "joint_waypoints": len(route),
            }
        for value in request["poses"]:
            self._check_pose(value)
        return {"check_level": "endpoint_only", "poses_checked": len(request["poses"])}

    def _start(self, method, payload, target):
        bounded(payload["speed_scale"], 0.01, self.workcell.max_speed, "speed_scale")
        response = self.client.exchange("arm", method, payload)
        operation_id = response["run_id"]
        self.targets[operation_id] = {
            **target,
            "backend": self.workcell.config["motion_backend"],
        }
        if len(self.targets) > 128:
            self.targets.popitem(last=False)
        return {
            "operation_id": operation_id,
            "state": response["state"],
            "check_level": "sampled_collision"
            if self.workcell.config["motion_backend"] == "model_trajectory"
            else "endpoint_only",
        }

    def _execute(self, planner, route, speed, target):
        trajectory = planner.trajectory(route, speed)
        return self._start(
            "execute_trajectory",
            {"trajectory": trajectory, "speed_scale": speed},
            target,
        )

    def move_to_pose(self, request):
        with self.lock:
            state = self._require_ready()
            path = request["path"]
            if path not in ("free", "linear"):
                raise ValueError("Unknown path type")
            if path == "linear":
                self.workcell.validate_pose(state["pose"])
            target = self.workcell.validate_pose(request["pose"])
            if self.workcell.config["motion_backend"] == "model_trajectory":
                planner = self._model()
                route = planner.plan(
                    state["joints_rad"], [{"pose": target, "path": path}]
                )
                return self._execute(
                    planner, route, request["speed_scale"], {"pose": target}
                )
            self._check_pose(target)
            payload = {
                "pose": target,
                "path": path,
                "speed_scale": request["speed_scale"],
            }
            return self._start("native_move_pose", payload, {"pose": target})

    def move_to_joints(self, request):
        with self.lock:
            current = self._require_ready()
            joints = finite_vector(
                request["joints_rad"], len(current["joints_rad"]), "joints_rad"
            ).tolist()
            if self.workcell.config["motion_backend"] == "model_trajectory":
                planner = self._model()
                start = np.asarray(current["joints_rad"])
                route = [start, *planner.joint_path(start, np.asarray(joints))]
                return self._execute(
                    planner, route, request["speed_scale"], {"joints_rad": joints}
                )
            return self._start(
                "native_move_joints",
                {"joints_rad": joints, "speed_scale": request["speed_scale"]},
                {"joints_rad": joints},
            )

    def move_to_named(self, request):
        with self.lock:
            self._require_ready()
            pose = self.workcell.named_pose(request["pose_name"])
            joints = self.workcell.named_joints(request["pose_name"])
            if joints is None:
                return self.move_to_pose(
                    {
                        "pose": pose,
                        "path": "free",
                        "speed_scale": request["speed_scale"],
                    }
                )
            if self.workcell.config["motion_backend"] == "model_trajectory":
                return self.move_to_joints(
                    {"joints_rad": joints, "speed_scale": request["speed_scale"]}
                )
            payload = {"joints_rad": joints, "speed_scale": request["speed_scale"]}
            return self._start("native_move_joints", payload, {"pose": pose})

    def status(self, request):
        key = request["operation_id"]
        with self.lock:
            target = self.targets.get(key)
        if target is None:
            return {
                "operation_id": key,
                "state": "OUTCOME_UNKNOWN",
                "message": "Motion ID unavailable",
            }
        method = (
            "trajectory_status"
            if target["backend"] == "model_trajectory"
            else "native_motion_status"
        )
        raw = self.client.exchange("arm", method, {"operation_id": key})
        state = {"UNKNOWN": "OUTCOME_UNKNOWN", "NOT_FOUND": "OUTCOME_UNKNOWN"}.get(
            raw["state"], raw["state"]
        )
        result = {
            "operation_id": key,
            "state": state,
            "message": raw.get("message", ""),
        }
        for field in ("error_code", "diagnostics"):
            if field in raw:
                result[field] = raw[field]
        if state != "SUCCEEDED":
            return result
        measured = self.client.call("arm", "state_snapshot")
        result["pose"] = measured["pose"]
        if "pose" in target:
            matched = near(
                measured["pose"],
                target["pose"],
                self.workcell.distance,
                self.workcell.angle,
            )
        else:
            matched = max(
                abs(np.asarray(measured["joints_rad"]) - target["joints_rad"])
            ) <= np.radians(0.5)
        if not (matched and measured["stationary"] and measured["ready"]):
            result.update(
                state="FAILED", message="Arrival failed the measured pose or idle check"
            )
        return result

    def stop(self):
        with self.lock:
            result = self.client.call("arm", "stop_motion")
            actual = self.client.call("arm", "state_snapshot")
            return {
                "stopped": bool(result["stopped"] and actual["stationary"]),
                "pose": actual["pose"],
            }

    def cancel(self, request):
        with self.lock:
            status = self.status(request)
            if status["state"] in ("PENDING", "RUNNING"):
                self.stop()
                return self.status(request)
            return status
