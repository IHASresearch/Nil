"""⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌​​​​‌‌​​‌​​​‌‌​‌‌​​​‌‌‌​​​​‌‌​​‌​​​​‌‌‌​​‌​​‌‌​‌‌​​‌‌​​‌‌​​​‌‌‌​​‌​‌‌​​​​‌⁠Gazebo Harmonic 3D World Integration:
- Spawns A* static rectangular obstacles as physical 3D buildings in Gazebo (visible to both GUI and camera sensors).
- Spawns and updates a physical 3D moving dynamic obstacle sphere via /world/default/set_pose.
- Publishes physical stochastic wind vectors (Weibull / Gaussian OU / Dryden) to Gazebo /world/default/wind.
"""

import shutil
import subprocess
import tempfile
from pathlib import Path
from mission_astar import OBSTACLES
from mission_triangle_wind import _gz_marker

_GZ_AVAILABLE = shutil.which("gz") is not None
_SPAWNED_BUILDINGS = False
_SPAWNED_DYN_OBS = False


def _gz_service(service, reqtype, reptype, req_str, timeout_ms=1500, blocking=False):
    if not _GZ_AVAILABLE:
        return False
    cmd = [
        "gz", "service", "-s", service,
        "--reqtype", reqtype,
        "--reptype", reptype,
        "--timeout", str(timeout_ms),
        "--req", req_str,
    ]
    if blocking:
        res = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return res.returncode == 0
    subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return True


def spawn_static_buildings(building_height=9.0):
    """Spawn the 3 A* grid obstacles as physical 3D buildings in Gazebo ENU (x=E, y=N)."""
    global _SPAWNED_BUILDINGS
    if not _GZ_AVAILABLE or _SPAWNED_BUILDINGS:
        return
    tmpdir = Path(tempfile.gettempdir())
    for idx, (n1, e1, n2, e2) in enumerate(OBSTACLES):
        # Convert NED bounds (n1..n2, e1..e2) -> Gazebo ENU center & size (x=E, y=N)
        cx = (e1 + e2) / 2.0
        cy = (n1 + n2) / 2.0
        sx = max(1.0, float(e2 - e1))
        sy = max(1.0, float(n2 - n1))
        cz = building_height / 2.0
        name = f"astar_building_{idx + 1}"
        sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <pose>{cx:.2f} {cy:.2f} {cz:.2f} 0 0 0</pose>
    <link name="link">
      <visual name="vis">
        <geometry><box><size>{sx:.2f} {sy:.2f} {building_height:.2f}</size></box></geometry>
        <material>
          <ambient>0.28 0.34 0.42 1</ambient>
          <diffuse>0.36 0.43 0.52 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
        sdf_path = tmpdir / f"{name}.sdf"
        sdf_path.write_text(sdf, encoding="utf-8")
        _gz_service(
            "/world/default/create",
            "gz.msgs.EntityFactory",
            "gz.msgs.Boolean",
            f'sdf_filename: "{sdf_path}"',
            timeout_ms=2500,
            blocking=True,
        )
    _SPAWNED_BUILDINGS = True


def update_dynamic_obstacle_3d(n, e, alt_m, evaded=False):
    """Spawn and move a physical 3D red sphere in Gazebo + update /marker highlight."""
    global _SPAWNED_DYN_OBS
    if not _GZ_AVAILABLE:
        return
    # 1. GUI /marker highlight (turns bright amber/yellow on active [EVADE!])
    r, g, b = (1.0, 0.8, 0.0) if evaded else (1.0, 0.1, 0.1)
    _gz_marker(
        f'ns: "obstacle" id: 300 action: ADD_MODIFY type: SPHERE '
        f'pose: {{position: {{x: {e:.2f}, y: {n:.2f}, z: {alt_m:.2f}}}}} '
        f'scale: {{x: 2.2, y: 2.2, z: 2.2}} '
        f'material: {{ambient: {{r: {r}, g: {g}, b: {b}, a: 0.9}} diffuse: {{r: {r}, g: {g}, b: {b}, a: 0.9}}}}'
    )
    # 2. Physical SDF sphere model (visible to Gazebo camera sensors)
    if not _SPAWNED_DYN_OBS:
        sdf_path = Path(tempfile.gettempdir()) / "dynamic_obstacle_sphere.sdf"
        sdf_path.write_text(
            f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="dynamic_obstacle_sphere">
    <static>true</static>
    <pose>{e:.2f} {n:.2f} {alt_m:.2f} 0 0 0</pose>
    <link name="link">
      <visual name="vis">
        <geometry><sphere><radius>1.1</radius></sphere></geometry>
        <material>
          <ambient>0.95 0.12 0.12 1</ambient>
          <diffuse>0.95 0.12 0.12 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""",
            encoding="utf-8",
        )
        _gz_service(
            "/world/default/create",
            "gz.msgs.EntityFactory",
            "gz.msgs.Boolean",
            f'sdf_filename: "{sdf_path}"',
            timeout_ms=2500,
            blocking=True,
        )
        _SPAWNED_DYN_OBS = True
    else:
        _gz_service(
            "/world/default/set_pose",
            "gz.msgs.Pose",
            "gz.msgs.Boolean",
            f'name: "dynamic_obstacle_sphere" position: {{x: {e:.2f}, y: {n:.2f}, z: {alt_m:.2f}}}',
            timeout_ms=400,
            blocking=False,
        )


def publish_gazebo_wind(wind_n, wind_e):
    """Publish physical linear wind velocity (ENU: x=E, y=N) to Gazebo /world/default/wind."""
    if not _GZ_AVAILABLE:
        return
    subprocess.Popen(
        [
            "gz", "topic", "-t", "/world/default/wind",
            "-m", "gz.msgs.Wind",
            "-p", f"linear_velocity: {{x: {wind_e:.2f}, y: {wind_n:.2f}, z: 0.0}}, enable_wind: true",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

# Baseline: Engineered Numerical Yield [spec: 4268-enyd96f9]⁠​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌‌‌‌​​​‌‌​​‌​‌​‌‌​‌‌‌​​‌‌‌‌​​‌​‌‌​​​​‌​‌‌‌​​‌‌​‌‌​​‌​​​‌‌​‌​​‌​‌‌​‌‌​‌​‌‌​​​​‌​‌‌​‌‌‌​​‌‌‌‌‌​​​‌‌‌​​​​​‌‌‌‌​​​​​‌‌​‌​​​​‌​‌‌​‌​‌‌‌​​‌‌​‌‌‌​‌‌‌​‌‌​​​​‌​‌‌‌​​‌​​‌‌​‌‌​‌​​‌​‌‌​‌​‌‌​​​​‌​‌‌‌​‌​‌​‌‌‌​‌​​​‌‌​‌‌‌‌​‌‌​‌‌‌​​‌‌​‌‌‌‌​‌‌​‌‌​‌​‌‌‌‌​​‌​‌‌‌‌‌​​​​‌‌​‌​​​​‌‌​​‌​​​‌‌​‌‌​​​‌‌‌​​​​‌‌​​‌​​​​‌‌‌​​‌​​‌‌​‌‌​​‌‌​​‌‌​​​‌‌‌​​‌​‌‌​​​​‌⁠
