"""USD material helpers for the LeOnardo dVRK visual modes."""

from __future__ import annotations

from typing import Any


I4H_DVRK_PSM_USD = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
    "Assets/Isaac/Healthcare/0.5.0/132c82d/Robots/dVRK/PSM/psm.usd"
)
I4H_STAINLESS_MDL = "http://omniverse-content-production.s3.us-west-2.amazonaws.com/Materials/vMaterials_2/Metal/Stainless_Steel_Milled.mdl"

MATERIAL_MODE_CHROMATIC = "chromatic_overlay"
MATERIAL_MODE_I4H_REALISTIC = "i4h_realistic"
MATERIAL_MODE_SOURCE = "source_asset"

MATERIAL_MODE_OPTIONS: tuple[tuple[str, str], ...] = (
    (MATERIAL_MODE_CHROMATIC, "Chromatic overlay"),
    (MATERIAL_MODE_I4H_REALISTIC, "Realistic dVRK (i4h)"),
    (MATERIAL_MODE_SOURCE, "Source asset"),
)

MATERIAL_MODE_LABELS = tuple(label for _, label in MATERIAL_MODE_OPTIONS)

_LOOK_ROOT = "/World/Looks/LeOnardoDVRK"
_OVERRIDE_ATTR = "dvrkLeIsaac:materialOverride"


def material_mode_index(mode: str | None) -> int:
    normalized = normalize_material_mode(mode)
    for index, (candidate, _) in enumerate(MATERIAL_MODE_OPTIONS):
        if candidate == normalized:
            return index
    return 0


def material_mode_from_label(label: str) -> str:
    for mode, candidate in MATERIAL_MODE_OPTIONS:
        if label == candidate:
            return mode
    return normalize_material_mode(label)


def material_label(mode: str | None) -> str:
    normalized = normalize_material_mode(mode)
    for candidate, label in MATERIAL_MODE_OPTIONS:
        if candidate == normalized:
            return label
    return MATERIAL_MODE_LABELS[0]


def normalize_material_mode(mode: str | None) -> str:
    if not mode:
        return MATERIAL_MODE_CHROMATIC
    normalized = str(mode).strip().lower().replace(" ", "_").replace("-", "_")
    aliases = {
        "chromatic": MATERIAL_MODE_CHROMATIC,
        "chromatic_overlay": MATERIAL_MODE_CHROMATIC,
        "orientation_overlay": MATERIAL_MODE_CHROMATIC,
        "realistic": MATERIAL_MODE_I4H_REALISTIC,
        "realistic_dvrk": MATERIAL_MODE_I4H_REALISTIC,
        "realistic_dvrk_i4h": MATERIAL_MODE_I4H_REALISTIC,
        "i4h": MATERIAL_MODE_I4H_REALISTIC,
        "i4h_realistic": MATERIAL_MODE_I4H_REALISTIC,
        "source": MATERIAL_MODE_SOURCE,
        "source_asset": MATERIAL_MODE_SOURCE,
        "asset": MATERIAL_MODE_SOURCE,
    }
    return aliases.get(normalized, MATERIAL_MODE_CHROMATIC)


def material_mode_from_config(config: dict[str, Any]) -> str:
    return normalize_material_mode(config.get("scene", {}).get("psm_material_mode"))


def apply_configured_psm_material_mode(stage, config: dict[str, Any], mode_override: str | None = None) -> str:
    scene_cfg = config.get("scene", {})
    robots = scene_cfg.get("robots", {})
    left = robots.get("left", {}).get("prim")
    right = robots.get("right", {}).get("prim")
    if not left or not right:
        raise RuntimeError("config is missing scene.robots left/right PSM prim paths")
    mode = normalize_material_mode(mode_override) if mode_override is not None else material_mode_from_config(config)
    scene_cfg["psm_material_mode"] = mode
    return apply_psm_material_mode(stage, str(left), str(right), mode)


def apply_psm_material_mode(stage, left_prim: str, right_prim: str, mode: str) -> str:
    normalized = normalize_material_mode(mode)
    if normalized == MATERIAL_MODE_CHROMATIC:
        return apply_chromatic_overlay(stage, left_prim, right_prim)
    if normalized == MATERIAL_MODE_I4H_REALISTIC:
        return apply_i4h_realistic_materials(stage, left_prim, right_prim)
    if normalized == MATERIAL_MODE_SOURCE:
        clear_leonardo_materials(stage, left_prim)
        clear_leonardo_materials(stage, right_prim)
        return "source asset materials"
    raise ValueError(f"unknown material mode: {mode}")


def apply_chromatic_overlay(stage, left_prim: str, right_prim: str) -> str:
    from pxr import Gf

    clear_leonardo_materials(stage, left_prim)
    clear_leonardo_materials(stage, right_prim)
    left_mat = _preview_material(
        stage,
        "/World/Looks/LeftPSMOrange",
        Gf.Vec3f(0.95, 0.42, 0.12),
        roughness=0.36,
        metallic=0.25,
    )
    right_mat = _preview_material(
        stage,
        "/World/Looks/RightPSMGreen",
        Gf.Vec3f(0.12, 0.62, 0.28),
        roughness=0.42,
        metallic=0.18,
    )
    _bind_material(stage, left_prim, left_mat, stronger=True, mark=True)
    _bind_material(stage, right_prim, right_mat, stronger=True, mark=True)
    _set_robot_material_source(stage, left_prim, MATERIAL_MODE_CHROMATIC)
    _set_robot_material_source(stage, right_prim, MATERIAL_MODE_CHROMATIC)
    return "chromatic overlay"


def apply_i4h_realistic_materials(stage, left_prim: str, right_prim: str) -> str:
    clear_leonardo_materials(stage, left_prim)
    clear_leonardo_materials(stage, right_prim)
    materials = _i4h_material_library(stage)
    left_count = _bind_i4h_by_visual_role(stage, left_prim, materials)
    right_count = _bind_i4h_by_visual_role(stage, right_prim, materials)
    _set_robot_material_source(stage, left_prim, MATERIAL_MODE_I4H_REALISTIC)
    _set_robot_material_source(stage, right_prim, MATERIAL_MODE_I4H_REALISTIC)
    return f"realistic dVRK i4h materials ({left_count + right_count} visual bindings)"


def clear_leonardo_materials(stage, root_path: str) -> int:
    from pxr import Usd

    root = stage.GetPrimAtPath(root_path)
    if not root:
        return 0
    cleared = 0
    for prim in Usd.PrimRange(root):
        rel = prim.GetRelationship("material:binding")
        targets = [str(target) for target in rel.GetTargets()] if rel else []
        marker = prim.GetAttribute(_OVERRIDE_ATTR)
        marked = bool(marker and marker.HasAuthoredValue())
        should_clear = marked or any(_is_leonardo_material_target(target) for target in targets)
        if rel and should_clear:
            try:
                rel.ClearTargets(True)
            except TypeError:
                rel.SetTargets([])
            cleared += 1
        if marker and marker.HasAuthoredValue():
            marker.Clear()
    return cleared


def _is_leonardo_material_target(target: str) -> bool:
    return target.startswith(_LOOK_ROOT) or target in {
        "/World/Looks/LeftPSMOrange",
        "/World/Looks/RightPSMGreen",
    }


def _set_robot_material_source(stage, prim_path: str, mode: str) -> None:
    from pxr import Sdf

    prim = stage.GetPrimAtPath(prim_path)
    if not prim:
        return
    prim.CreateAttribute("dvrkLeIsaac:materialMode", Sdf.ValueTypeNames.Token).Set(mode)
    if mode == MATERIAL_MODE_I4H_REALISTIC:
        prim.CreateAttribute("dvrkLeIsaac:i4hMaterialSource", Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath(I4H_DVRK_PSM_USD)
        )


def _bind_i4h_by_visual_role(stage, root_path: str, materials: dict[str, Any]) -> int:
    from pxr import Usd

    root = stage.GetPrimAtPath(root_path)
    if not root:
        raise RuntimeError(f"missing PSM prim: {root_path}")

    count = 0
    for prim in Usd.PrimRange(root):
        if prim.GetTypeName() not in {"Mesh", "GeomSubset"}:
            continue
        path = str(prim.GetPath())
        lower = path.lower()
        if "/visuals/" not in lower:
            continue
        material = _material_for_visual_path(lower, materials)
        if material is None:
            continue
        _bind_material(stage, path, material, mark=True)
        count += 1
    return count


def _material_for_visual_path(path_lower: str, materials: dict[str, Any]):
    if "tool_" in path_lower or "grip" in path_lower:
        return materials["stainless"]
    if "main_insert" in path_lower or "main_insertion" in path_lower:
        return materials["grey"]
    if "pitch_end" in path_lower:
        return materials["dark_warm"]
    if "/yaw/" in path_lower or "_yaw/" in path_lower:
        return materials["black"]
    if "/base/" in path_lower or "_base/" in path_lower:
        return materials["grey"]
    return None


def _i4h_material_library(stage) -> dict[str, Any]:
    from pxr import Gf

    return {
        "black": _omnipbr_material(stage, f"{_LOOK_ROOT}/material_black", Gf.Vec3f(0.0314, 0.0314, 0.0314)),
        "grey": _omnipbr_material(stage, f"{_LOOK_ROOT}/material_grey", Gf.Vec3f(0.8, 0.8, 0.8)),
        "dark_warm": _omnipbr_material(
            stage,
            f"{_LOOK_ROOT}/material_warm_dark",
            Gf.Vec3f(0.24705882, 0.23921569, 0.20392157),
        ),
        "stainless": _stainless_material(stage, f"{_LOOK_ROOT}/Stainless_Steel_Milled"),
    }


def _omnipbr_material(stage, path: str, color, *, roughness: float = 0.45, metallic: float = 0.0):
    from pxr import Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
    shader.GetPrim().CreateAttribute("info:implementationSource", Sdf.ValueTypeNames.Token).Set("sourceAsset")
    shader.GetPrim().CreateAttribute("info:mdl:sourceAsset", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("OmniPBR.mdl"))
    shader.GetPrim().CreateAttribute("info:mdl:sourceAsset:subIdentifier", Sdf.ValueTypeNames.Token).Set("OmniPBR")
    shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(color)
    shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic_constant", Sdf.ValueTypeNames.Float).Set(float(metallic))
    shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")

    fallback = UsdShade.Shader.Define(stage, f"{path}/PreviewFallback")
    fallback.CreateIdAttr("UsdPreviewSurface")
    fallback.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
    fallback.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    fallback.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    mat.CreateSurfaceOutput().ConnectToSource(fallback.ConnectableAPI(), "surface")
    return mat


def _stainless_material(stage, path: str):
    from pxr import Gf, Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
    shader.GetPrim().CreateAttribute("info:implementationSource", Sdf.ValueTypeNames.Token).Set("sourceAsset")
    shader.GetPrim().CreateAttribute("info:mdl:sourceAsset", Sdf.ValueTypeNames.Asset).Set(
        Sdf.AssetPath(I4H_STAINLESS_MDL)
    )
    shader.GetPrim().CreateAttribute("info:mdl:sourceAsset:subIdentifier", Sdf.ValueTypeNames.Token).Set(
        "Stainless_Steel_Milled"
    )
    shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")

    fallback = UsdShade.Shader.Define(stage, f"{path}/PreviewFallback")
    fallback.CreateIdAttr("UsdPreviewSurface")
    fallback.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.8941, 0.8941, 0.8863))
    fallback.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.18)
    fallback.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.9)
    mat.CreateSurfaceOutput().ConnectToSource(fallback.ConnectableAPI(), "surface")
    return mat


def _preview_material(stage, path: str, color, *, roughness: float, metallic: float):
    from pxr import Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/PreviewSurface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _bind_material(stage, prim_path: str, material, *, stronger: bool = False, mark: bool = False) -> None:
    from pxr import Sdf, UsdShade

    prim = stage.GetPrimAtPath(prim_path)
    if not prim:
        raise RuntimeError(f"missing prim for material binding: {prim_path}")
    binding = UsdShade.MaterialBindingAPI.Apply(prim)
    if stronger:
        binding.Bind(material, UsdShade.Tokens.strongerThanDescendants)
    else:
        binding.Bind(material)
    if mark:
        prim.CreateAttribute(_OVERRIDE_ATTR, Sdf.ValueTypeNames.Token).Set("leonardo")
