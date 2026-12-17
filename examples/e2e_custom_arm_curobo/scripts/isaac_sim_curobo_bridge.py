"""Isaac Sim 6.2 standalone bridge for custom_arm cuRobo E2E with SSOT scenario_targets.yaml, ROS 2 Jazzy, and RTX capture."""

from __future__ import annotations

import argparse
import os
import queue
import re
import signal
import subprocess
import threading
from pathlib import Path

from isaacsim import SimulationApp

_parser = argparse.ArgumentParser(add_help=False)
_parser.add_argument("--portable-root", default=os.environ.get("ISAAC_KIT_PORTABLE_ROOT", ""))
_args, _ = _parser.parse_known_args()
if _args.portable_root:
    os.environ["ISAAC_KIT_PORTABLE_ROOT"] = _args.portable_root

_extra_args = []
_portable_root = os.environ.get("ISAAC_KIT_PORTABLE_ROOT", "")
if _portable_root:
    _extra_args += ["--portable-root", _portable_root]

CONFIG = {
    "headless": True,
    "width": 1280,
    "height": 720,
    "renderer": "RayTracedLighting",
    "extra_args": _extra_args,
}
simulation_app = SimulationApp(CONFIG)

import carb
import numpy as np
import omni.graph.core as og
import omni.replicator.core as rep
import omni.usd
import yaml
from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension
from PIL import Image
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade

enable_extension("isaacsim.ros2.bridge")
enable_extension("isaacsim.asset.importer.urdf")
enable_extension("isaacsim.code_editor.python_server")
for _ in range(4):
    simulation_app.update()

BASE_DIR = Path(__file__).resolve().parent.parent
ROBOT_INFRA_E2E = Path(
    os.environ.get("E2E_CUSTOM_ARM_DIR", "/workspace/robot-infra/examples/e2e_custom_arm")
)
PKG_DIR = ROBOT_INFRA_E2E / "ros2_ws" / "src" / "custom_arm_moveit_config"
URDF_SRC = PKG_DIR / "urdf" / "custom_arm.urdf"
SCENARIO_YAML = Path(
    os.environ.get("E2E_SCENARIO_YAML", str(ROBOT_INFRA_E2E / "spec" / "scenario_targets.yaml"))
)
TEX_DIR = ROBOT_INFRA_E2E / "textures"
URDF_RESOLVED = "/tmp/custom_arm_curobo_isaac.urdf"
USD_OUT = "/tmp/e2e_custom_arm_curobo.usd"
PHASE_MARKER_FILE = "/tmp/curobo_e2e/phase_marker.txt"
RECORD_STATE_FILE = "/tmp/curobo_e2e/record_state.txt"
ASSETS_DIR = BASE_DIR.parent.parent / "doc" / "assets" / "e2e-curobo"
MP4_OUT = ASSETS_DIR / "e2e_curobo_arm.mp4"

KEYFRAME_MAP = {
    "home": "04a_isaac_home.png",
    "target1": "04b_isaac_target1.png",
    "target2": "04c_isaac_target2.png",
    "target3": "04d_isaac_target3.png",
}


def resolve_urdf_paths(src_path: Path, dst_path: str) -> str:
    text = src_path.read_text(encoding="utf-8")
    mesh_root = str(PKG_DIR / "meshes")
    text = re.sub(r"package://custom_arm_moveit_config/meshes", mesh_root, text)
    Path(dst_path).write_text(text, encoding="utf-8")
    return dst_path


def configure_rtx_aces() -> None:
    settings = carb.settings.get_settings()
    settings.set("/rtx/post/tonemapping/op", 4)
    settings.set("/rtx/post/tonemapping/enabled", True)
    settings.set("/rtx/indirectDiffuse/enabled", True)
    settings.set("/rtx/reflections/enabled", True)


def build_studio_environment(stage, scenario: dict) -> None:
    from pxr import PhysxSchema, UsdPhysics

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    physics_scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    physics_scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    physics_scene.CreateGravityMagnitudeAttr().Set(9.81)
    px = PhysxSchema.PhysxSceneAPI.Apply(physics_scene.GetPrim())
    px.CreateEnableCCDAttr().Set(True)
    px.CreateEnableStabilizationAttr().Set(True)
    px.CreateSolverTypeAttr().Set("TGS")

    floor_prim = UsdGeom.Mesh.Define(stage, "/World/StudioFloor")
    floor_prim.CreatePointsAttr([(-6, -6, 0), (6, -6, 0), (6, 6, 0), (-6, 6, 0)])
    floor_prim.CreateFaceVertexCountsAttr([4])
    floor_prim.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    floor_prim.CreateNormalsAttr([(0, 0, 1)] * 4)

    floor_mat = UsdShade.Material.Define(stage, "/World/Looks/StudioFloorMat")
    floor_shader = UsdShade.Shader.Define(stage, "/World/Looks/StudioFloorMat/PBRShader")
    floor_shader.CreateIdAttr("UsdPreviewSurface")
    floor_shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.14, 0.16, 0.19))
    floor_shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.70)
    floor_shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.08)
    floor_mat.CreateSurfaceOutput().ConnectToSource(floor_shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI(floor_prim.GetPrim()).Bind(floor_mat)

    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(950.0)
    dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))

    sun = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
    sun.CreateIntensityAttr(2900.0)
    sun.CreateAngleAttr(2.0)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.98, 0.94))
    sun.AddRotateXYZOp().Set(Gf.Vec3f(45.0, 25.0, 135.0))

    obs = scenario["obstacle"]
    obs_prim = UsdGeom.Cube.Define(stage, f"/World/{obs['name']}")
    obs_prim.CreateSizeAttr(1.0)
    obs_xf = UsdGeom.XformCommonAPI(obs_prim)
    obs_xf.SetTranslate(Gf.Vec3d(*[float(v) for v in obs["position"]]))
    obs_xf.SetScale(Gf.Vec3f(*[float(v) for v in obs["size"]]))
    UsdPhysics.CollisionAPI.Apply(obs_prim.GetPrim())

    obs_rgb = [float(v) for v in obs["color_rgb"]]
    obs_mat = UsdShade.Material.Define(stage, "/World/Looks/ObstacleMat")
    obs_sh = UsdShade.Shader.Define(stage, "/World/Looks/ObstacleMat/PBRShader")
    obs_sh.CreateIdAttr("UsdPreviewSurface")
    obs_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*obs_rgb))
    obs_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.35)
    obs_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.20)
    obs_mat.CreateSurfaceOutput().ConnectToSource(obs_sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI(obs_prim.GetPrim()).Bind(obs_mat)

    for tgt in scenario["targets"]:
        name = tgt["name"]
        pos = [float(v) for v in tgt["position"]]
        rgb = [float(v) for v in tgt["color_rgb"]]
        sphere = UsdGeom.Sphere.Define(stage, f"/World/Targets/{name}")
        sphere.CreateRadiusAttr(0.032)
        sphere.AddTranslateOp().Set(Gf.Vec3d(*pos))

        mat = UsdShade.Material.Define(stage, f"/World/Looks/{name}Mat")
        shader = UsdShade.Shader.Define(stage, f"/World/Looks/{name}Mat/PBRShader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(rgb[0] * 0.40, rgb[1] * 0.40, rgb[2] * 0.40)
        )
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.22)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI(sphere.GetPrim()).Bind(mat)


def import_arm_urdf(urdf_path: str) -> str:
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    from pxr import UsdPhysics

    imported_usd = "/tmp/e2e_custom_arm_curobo_imported.usd"
    config = URDFImporterConfig(
        urdf_path=urdf_path,
        usd_path=imported_usd,
        fix_base=True,
        merge_fixed_joints=False,
    )
    if hasattr(config, "self_collision"):
        config.self_collision = True
    importer = URDFImporter(config)
    usd_out = importer.import_urdf()
    omni.usd.get_context().open_stage(usd_out)
    for _ in range(4):
        simulation_app.update()

    stage = omni.usd.get_context().get_stage()
    arm_prim = stage.GetPrimAtPath("/custom_arm")
    if arm_prim.IsValid() and arm_prim.GetVariantSets().HasVariantSet("Physics"):
        arm_prim.GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
    for jname in ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]:
        jprim = stage.GetPrimAtPath(f"/custom_arm/Physics/{jname}")
        if jprim.IsValid():
            drv = UsdPhysics.DriveAPI.Apply(jprim, "angular")
            drv.CreateStiffnessAttr(6000.0)
            drv.CreateDampingAttr(600.0)
            drv.CreateMaxForceAttr(800.0)
    for _ in range(2):
        simulation_app.update()
    return "/custom_arm"


def bind_textured_materials(stage, arm_prim_path: str) -> None:
    link_tex_map = {
        "base_link": ("carbon_fiber.png", 0.35, 0.45),
        "link_1": ("brushed_titanium.png", 0.85, 0.28),
        "link_2": ("safety_orange_band.png", 0.30, 0.35),
        "link_3": ("brushed_titanium.png", 0.85, 0.28),
        "link_4": ("electric_cyan_band.png", 0.30, 0.30),
        "link_5": ("brushed_titanium.png", 0.85, 0.28),
        "link_6": ("panel_seams.png", 0.70, 0.35),
    }
    for link_name, (tex_file, metallic, roughness) in link_tex_map.items():
        tex_path = str(TEX_DIR / tex_file)
        if not os.path.exists(tex_path):
            continue
        mat_path = f"/World/Looks/{link_name}_TexMat"
        mat = UsdShade.Material.Define(stage, mat_path)
        shader = UsdShade.Shader.Define(stage, f"{mat_path}/PBRShader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)

        tex_reader = UsdShade.Shader.Define(stage, f"{mat_path}/DiffuseTex")
        tex_reader.CreateIdAttr("UsdUVTexture")
        tex_reader.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(tex_path)
        tex_reader.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        tex_reader.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        tex_reader.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)

        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
            tex_reader.ConnectableAPI(), "rgb"
        )
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")

        link_prim = stage.GetPrimAtPath(f"{arm_prim_path}/{link_name}")
        if link_prim.IsValid():
            UsdShade.MaterialBindingAPI(link_prim).Bind(
                mat, UsdShade.Tokens.strongerThanDescendants
            )


def find_articulation_root(stage) -> str:
    from pxr import UsdPhysics

    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    base_prim = stage.GetPrimAtPath("/custom_arm/base_link")
    if base_prim.IsValid():
        UsdPhysics.ArticulationRootAPI.Apply(base_prim)
        return "/custom_arm/base_link"
    return "/custom_arm"


def setup_ros2_omnigraph(arm_prim_path: str) -> None:
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/World/ROS2Bridge", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
                ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
                ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
                ("SubscribeJointState.outputs:execOut", "ArticulationController.inputs:execIn"),
                ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
                ("SubscribeJointState.outputs:positionCommand", "ArticulationController.inputs:positionCommand"),
                ("SubscribeJointState.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
                ("SubscribeJointState.outputs:effortCommand", "ArticulationController.inputs:effortCommand"),
                ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
            ],
            keys.SET_VALUES: [
                ("PublishClock.inputs:topicName", "/clock"),
                ("PublishJointState.inputs:topicName", "/joint_states"),
                ("PublishJointState.inputs:targetPrim", [Sdf.Path(arm_prim_path)]),
                ("SubscribeJointState.inputs:topicName", "/joint_command"),
                ("ArticulationController.inputs:targetPrim", [Sdf.Path(arm_prim_path)]),
                ("PublishTF.inputs:topicName", "/tf"),
                ("PublishTF.inputs:targetPrims", [Sdf.Path(arm_prim_path)]),
            ],
        },
    )


def setup_hero_camera(stage):
    cam_prim = UsdGeom.Camera.Define(stage, "/World/HeroCamera")
    cam_prim.CreateFocalLengthAttr(22.0)
    eye = Gf.Vec3d(2.35, -1.95, 1.15)
    target = Gf.Vec3d(0.24, 0.0, 0.54)
    up = Gf.Vec3d(0.0, 0.0, 1.0)
    view_mat = Gf.Matrix4d().SetLookAt(eye, target, up)
    UsdGeom.Xformable(cam_prim).AddTransformOp().Set(view_mat.GetInverse())

    rep.orchestrator.set_capture_on_play(False)
    rp = rep.create.render_product("/World/HeroCamera", (1280, 720))
    rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annot.attach([rp])
    return rgb_annot


def capture_rgb_frame(rgb_annot) -> np.ndarray | None:
    rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
    data = rgb_annot.get_data()
    if data is None or getattr(data, "size", 0) == 0:
        return None
    arr = np.asarray(data, dtype=np.uint8)
    if arr.ndim == 3 and arr.shape[2] == 4:
        arr = arr[:, :, :3]
    return np.ascontiguousarray(arr)


def save_annotator_png(rgb_annot, out_path: Path) -> None:
    arr = capture_rgb_frame(rgb_annot)
    if arr is None:
        return
    out_path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(arr).save(str(out_path))


class AsyncVideoRecorder:
    """Non-blocking background thread piping raw 1280x720 RGB frames to ffmpeg + saving PNGs."""

    def __init__(self, mp4_path: Path, fps: int = 20) -> None:
        self._q: queue.Queue = queue.Queue(maxsize=64)
        self._mp4_path = mp4_path
        self._fps = fps
        self._proc: subprocess.Popen | None = None
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def _ensure_ffmpeg(self) -> None:
        if self._proc is not None:
            return
        self._mp4_path.parent.mkdir(parents=True, exist_ok=True)
        self._proc = subprocess.Popen(
            [
                "ffmpeg", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                "-s", "1280x720", "-r", str(self._fps), "-i", "-",
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "21",
                "-preset", "fast", "-movflags", "+faststart", str(self._mp4_path),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    def _worker(self) -> None:
        while True:
            item = self._q.get()
            if item is None:
                break
            kind, payload, path = item
            if kind == "frame":
                self._ensure_ffmpeg()
                if self._proc and self._proc.stdin:
                    try:
                        self._proc.stdin.write(payload.tobytes())
                    except BrokenPipeError:
                        pass
            elif kind == "png" and path is not None:
                path.parent.mkdir(parents=True, exist_ok=True)
                Image.fromarray(payload).save(str(path))
            self._q.task_done()

    def push_frame(self, arr: np.ndarray) -> None:
        try:
            self._q.put_nowait(("frame", arr, None))
        except queue.Full:
            pass

    def push_png(self, arr: np.ndarray, out_path: Path) -> None:
        try:
            self._q.put_nowait(("png", arr, out_path))
        except queue.Full:
            pass

    def close(self) -> None:
        self._q.put(None)
        self._thread.join(timeout=10.0)
        if self._proc is not None:
            if self._proc.stdin:
                self._proc.stdin.close()
            self._proc.wait(timeout=15)


def main() -> None:
    os.makedirs("/tmp/curobo_e2e", exist_ok=True)
    ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    for f in (PHASE_MARKER_FILE, RECORD_STATE_FILE):
        if os.path.exists(f):
            os.remove(f)

    scenario = yaml.safe_load(SCENARIO_YAML.read_text(encoding="utf-8"))
    resolved_urdf = resolve_urdf_paths(URDF_SRC, URDF_RESOLVED)
    arm_prim_path = import_arm_urdf(resolved_urdf)
    stage = omni.usd.get_context().get_stage()
    configure_rtx_aces()
    build_studio_environment(stage, scenario)
    bind_textured_materials(stage, arm_prim_path)
    art_root_path = find_articulation_root(stage)
    setup_ros2_omnigraph(art_root_path)
    omni.usd.get_context().save_as_stage(USD_OUT)

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0)
    stage = omni.usd.get_context().get_stage()
    rgb_annotator = setup_hero_camera(stage)
    world.reset()
    for _ in range(60):
        world.step(render=True)
    save_annotator_png(rgb_annotator, ASSETS_DIR / "03_isaac_curobo_scene.png")

    step_idx = 0
    captured_phases = set()
    stop_file = "/tmp/curobo_e2e_stop_isaac"
    if os.path.exists(stop_file):
        os.remove(stop_file)
    recorder = AsyncVideoRecorder(MP4_OUT, fps=20)

    while simulation_app.is_running() and not os.path.exists(stop_file):
        world.step(render=True)
        step_idx += 1
        rec_state = ""
        if os.path.exists(RECORD_STATE_FILE):
            try:
                rec_state = Path(RECORD_STATE_FILE).read_text(encoding="utf-8").strip()
            except OSError:
                pass
        if rec_state == "recording" and step_idx % 3 == 0:
            arr = capture_rgb_frame(rgb_annotator)
            if arr is not None:
                recorder.push_frame(arr)
        if os.path.exists(PHASE_MARKER_FILE):
            try:
                phase = Path(PHASE_MARKER_FILE).read_text(encoding="utf-8").strip()
                if phase in KEYFRAME_MAP and phase not in captured_phases:
                    arr = capture_rgb_frame(rgb_annotator)
                    if arr is not None:
                        recorder.push_png(arr, ASSETS_DIR / KEYFRAME_MAP[phase])
                    captured_phases.add(phase)
            except OSError:
                pass

    recorder.close()
    signal.signal(signal.SIGALRM, lambda *_: os._exit(0))
    signal.alarm(15)
    simulation_app.close()
    signal.alarm(0)


if __name__ == "__main__":
    main()
