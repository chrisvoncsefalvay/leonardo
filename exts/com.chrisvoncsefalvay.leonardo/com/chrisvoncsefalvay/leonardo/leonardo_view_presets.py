"""LeOnardo task-focused camera and viewport helpers."""

from __future__ import annotations

from typing import Any

from pxr import Gf, Sdf, Usd, UsdGeom


LEONARDO_OVERVIEW_CAMERA = "/World/Cameras/leonardo_45_task_view"
LEONARDO_REVERSE_CAMERA = "/World/Cameras/leonardo_reverse_task_view"
LEONARDO_VIEW_CAMERAS = (LEONARDO_OVERVIEW_CAMERA, LEONARDO_REVERSE_CAMERA)
LEGACY_CAMERA_ROOTS = ("/World/Camera", "/World/Cameras")


def hide_camera_prims(stage: Usd.Stage) -> int:
    """Hide camera prims in the stage viewport while keeping them usable."""
    hidden = 0
    for prim in stage.Traverse():
        if prim.GetTypeName() != "Camera":
            continue
        imageable = UsdGeom.Imageable(prim)
        imageable.CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        prim.CreateAttribute("dvrkLeIsaac:hiddenCameraProp", Sdf.ValueTypeNames.Bool).Set(True)
        hidden += 1
    return hidden


def add_camera(
    stage: Usd.Stage,
    path: str,
    *,
    translate: tuple[float, float, float],
    rotate_xyz: tuple[float, float, float],
    focal_length: float,
    focus_distance: float,
    horizontal_aperture: float = 14.5,
) -> UsdGeom.Camera:
    camera = UsdGeom.Camera.Define(stage, path)
    xform = UsdGeom.Xformable(camera.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*translate))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*rotate_xyz))
    camera.CreateFocalLengthAttr(float(focal_length))
    camera.CreateFocusDistanceAttr(float(focus_distance))
    camera.CreateHorizontalApertureAttr(float(horizontal_aperture))
    UsdGeom.Imageable(camera.GetPrim()).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
    camera.GetPrim().CreateAttribute("dvrkLeIsaac:viewPreset", Sdf.ValueTypeNames.Token).Set("leonardo_dual")
    return camera


def ensure_task_view_cameras(stage: Usd.Stage) -> tuple[str, str]:
    """Author task-framing cameras that work across the suture/training scenes."""
    add_camera(
        stage,
        LEONARDO_OVERVIEW_CAMERA,
        translate=(0.31, -0.22, 1.02),
        rotate_xyz=(62.0, 0.0, 28.0),
        focal_length=46.0,
        focus_distance=0.58,
    )
    add_camera(
        stage,
        LEONARDO_REVERSE_CAMERA,
        translate=(-0.20, 0.61, 0.98),
        rotate_xyz=(62.0, 0.0, -143.0),
        focal_length=54.0,
        focus_distance=0.50,
    )
    return LEONARDO_VIEW_CAMERAS


def apply_leonardo_view_stage(stage: Usd.Stage) -> dict[str, Any]:
    """Install hidden cameras and return a small JSON-friendly summary."""
    cameras = ensure_task_view_cameras(stage)
    hidden = hide_camera_prims(stage)
    world = stage.GetPrimAtPath("/World")
    if world:
        world.CreateAttribute("dvrkLeIsaac:dualViewportPreset", Sdf.ValueTypeNames.Token).Set("leonardo_dual")
    return {
        "hidden_camera_prims": hidden,
        "overview_camera": cameras[0],
        "reverse_camera": cameras[1],
    }
