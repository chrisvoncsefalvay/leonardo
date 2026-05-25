"""Runtime sticky-grasp support for the dVRK suturing scene.

Thin curved needles are a bad first target for pure contact-friction grasping.
This helper makes teleop usable by creating a temporary fixed joint when a PSM
jaw closes near the needle, then removing the joint when that jaw opens.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


@dataclass(frozen=True)
class GripperSpec:
    side: str
    anchor_body_path: str
    jaw_left_body_path: str
    jaw_right_body_path: str
    jaw_left_path: str
    jaw_right_path: str


class SutureGraspRuntime:
    def __init__(
        self,
        stage: Usd.Stage,
        cfg: dict[str, Any],
        close_threshold: float = 30.0,
        release_threshold: float = 55.0,
        distance_threshold: float = 0.08,
    ):
        self.stage = stage
        self.close_threshold = close_threshold
        self.release_threshold = release_threshold
        self.distance_threshold = distance_threshold
        self.grippers = {
            "left": self._make_gripper_spec("left", cfg["arms"]["left"]),
            "right": self._make_gripper_spec("right", cfg["arms"]["right"]),
        }
        grasp_cfg = cfg.get("suture_task", {}).get("runtime_grasp", {})
        self.needle_roots = grasp_cfg.get("needle_roots", ["/World/Task/NeedleThread"])
        self.needle_bodies = self._find_needle_bodies()
        self.held_joints: dict[str, Sdf.Path] = {}

        UsdGeom.Scope.Define(stage, "/World/Task/RuntimeGrasps")

    def update(self, arm_actions: dict[str, dict[str, float]]) -> None:
        for side, action in arm_actions.items():
            if side not in self.grippers:
                continue
            gripper = float(action.get("gripper", 100.0))
            if side in self.held_joints:
                if gripper >= self.release_threshold:
                    self.release(side)
                continue
            if gripper <= self.close_threshold:
                self.try_grasp(side)

    def try_grasp(self, side: str) -> bool:
        spec = self.grippers[side]
        gripper_pos = self._gripper_position(spec)
        if gripper_pos is None:
            return False

        nearest = None
        nearest_dist = float("inf")
        for needle_body in self.needle_bodies:
            needle_pos = self._world_translation(needle_body)
            if needle_pos is None:
                continue
            dist = (needle_pos - gripper_pos).GetLength()
            if dist < nearest_dist:
                nearest = needle_body
                nearest_dist = dist

        if nearest is None or nearest_dist > self.distance_threshold:
            return False

        self._attach(side, spec.anchor_body_path, nearest)
        return True

    def force_grasp(self, side: str, needle_body: str | None = None) -> bool:
        """Attach a side to a needle body for scripted resets or smoke tests."""
        if side not in self.grippers:
            return False
        if needle_body is None:
            if not self.needle_bodies:
                return False
            needle_body = self.needle_bodies[0]
        self._attach(side, self.grippers[side].anchor_body_path, needle_body)
        return True

    def release(self, side: str) -> None:
        joint_path = self.held_joints.pop(side, None)
        if joint_path:
            self.stage.RemovePrim(joint_path)

    def release_all(self) -> None:
        for side in list(self.held_joints):
            self.release(side)

    def held_sides(self) -> list[str]:
        return sorted(self.held_joints)

    def held_needle_for_side(self, side: str) -> str | None:
        joint_path = self.held_joints.get(side)
        if joint_path is None:
            return None
        prim = self.stage.GetPrimAtPath(joint_path)
        if not prim:
            return None
        attr = prim.GetAttribute("dvrkLeIsaac:needleBody")
        return attr.Get() if attr else None

    def _make_gripper_spec(self, side: str, arm_cfg: dict[str, Any]) -> GripperSpec:
        joint_paths = arm_cfg["joint_paths"]
        jaw_left_body = "/".join(joint_paths["jaw_left"].split("/")[:-1])
        jaw_right_body = "/".join(joint_paths["jaw_right"].split("/")[:-1])
        return GripperSpec(
            side=side,
            anchor_body_path=jaw_left_body,
            jaw_left_body_path=jaw_left_body,
            jaw_right_body_path=jaw_right_body,
            jaw_left_path=joint_paths["jaw_left"],
            jaw_right_path=joint_paths["jaw_right"],
        )

    def _find_needle_bodies(self) -> list[str]:
        bodies: list[str] = []
        for root_path in self.needle_roots:
            root = self.stage.GetPrimAtPath(root_path)
            if not root:
                continue
            for prim in Usd.PrimRange(root):
                schemas = prim.GetAppliedSchemas()
                if "PhysicsRigidBodyAPI" not in schemas:
                    continue
                path = str(prim.GetPath())
                graspable = prim.GetAttribute("dvrkLeIsaac:graspable")
                if graspable and graspable.Get():
                    bodies.append(path)
        return bodies

    def _attach(self, side: str, gripper_body: str, needle_body: str) -> None:
        joint_path = Sdf.Path(f"/World/Task/RuntimeGrasps/{side}_needle_grasp")
        self.stage.RemovePrim(joint_path)

        joint = UsdPhysics.FixedJoint.Define(self.stage, joint_path)
        joint.CreateBody0Rel().SetTargets([Sdf.Path(gripper_body)])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(needle_body)])

        gripper_xf = self._world_transform(gripper_body)
        needle_xf = self._world_transform(needle_body)
        if gripper_xf is not None and needle_xf is not None:
            needle_pos = needle_xf.ExtractTranslation()
            local0 = gripper_xf.GetInverse().Transform(needle_pos)
            joint.CreateLocalPos0Attr(Gf.Vec3f(float(local0[0]), float(local0[1]), float(local0[2])))
            joint.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))

        self.held_joints[side] = joint_path
        prim = joint.GetPrim()
        prim.CreateAttribute("dvrkLeIsaac:graspSide", Sdf.ValueTypeNames.Token).Set(side)
        prim.CreateAttribute("dvrkLeIsaac:needleBody", Sdf.ValueTypeNames.String).Set(needle_body)

    def _gripper_position(self, spec: GripperSpec) -> Gf.Vec3d | None:
        left = self._world_translation(spec.jaw_left_body_path)
        right = self._world_translation(spec.jaw_right_body_path)
        if left is not None and right is not None:
            return Gf.Vec3d((left[0] + right[0]) * 0.5, (left[1] + right[1]) * 0.5, (left[2] + right[2]) * 0.5)
        return left if left is not None else right

    def _world_translation(self, prim_path: str) -> Gf.Vec3d | None:
        transform = self._world_transform(prim_path)
        if transform is None:
            return None
        return transform.ExtractTranslation()

    def _world_transform(self, prim_path: str) -> Gf.Matrix4d | None:
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            return None
        xformable = UsdGeom.Xformable(prim)
        if not xformable:
            return None
        return xformable.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
