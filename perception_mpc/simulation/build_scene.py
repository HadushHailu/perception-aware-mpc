"""Build a portable MJCF from the pinned Menagerie robot and scene configuration."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from perception_mpc.paths import ROOT, CONFIG_DIR
from perception_mpc.simulation.placement_support import support_height


def vec(values):
    return " ".join(f"{x:.8g}" for x in values)


def build(config_path=None, *, config=None):
    if config_path is not None and config is not None:
        raise ValueError("Provide a scene path or scene dictionary, not both")
    c = json.loads(json.dumps(config)) if config is not None else json.loads(Path(config_path or CONFIG_DIR/"scene_config.json").read_text())
    root = ET.parse(ROOT / "vendor/franka_emika_panda/panda.xml").getroot()
    root.set("model", "perception_aware_manipulation")
    root.find("compiler").set("meshdir", "../vendor/franka_emika_panda/assets")
    root.find("option").set("timestep", str(c["timestep"]))
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1280", offheight="960", azimuth="135", elevation="-25")
    ET.SubElement(visual, "headlight", ambient="0.25 0.25 0.25", diffuse="0.4 0.4 0.4")
    ET.SubElement(visual, "map", znear="0.005", zfar="10")
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="floor_texture", type="2d", builtin="checker",
                  rgb1="0.16 0.19 0.23", rgb2="0.20 0.23 0.27", width="512", height="512")
    ET.SubElement(asset, "material", name="floor_material", texture="floor_texture", texrepeat="6 6", texuniform="true")
    world = root.find("worldbody")
    ET.SubElement(world, "geom", name="floor", type="plane", size="3 3 0.05", material="floor_material")
    ET.SubElement(world, "light", name="key_light", pos="0 -0.6 2.7", dir="0 0 -1",
                  diffuse=vec(c["lighting"]["key_diffuse"]), castshadow="true")
    ET.SubElement(world, "light", name="fill_light", pos="0.6 1.2 2.2", dir="0 -0.5 -1",
                  diffuse=vec(c["lighting"]["fill_diffuse"]), castshadow="false")
    table = c["table"]
    x, y = table["center_xy"]
    sx, sy = table["size_xy"]
    z, thickness = table["height"], table["thickness"]
    ET.SubElement(world, "geom", name="table_top", type="box", pos=vec([x, y, z-thickness/2]),
                  size=vec([sx/2, sy/2, thickness/2]), rgba="0.62 0.52 0.37 1", friction="0.8 0.005 0.0001")
    for i, (dx, dy) in enumerate([(-1,-1), (-1,1), (1,-1), (1,1)]):
        ET.SubElement(world, "geom", name=f"table_leg_{i}", type="box",
                      pos=vec([x+dx*(sx/2-.08), y+dy*(sy/2-.08), (z-thickness)/2]),
                      size=vec([.035, .035, (z-thickness)/2]), rgba="0.22 0.25 0.29 1")
    world.find("body[@name='link0']").set("pos", vec([*c["robot_base_xy"], z]))
    hand = world.find(".//body[@name='hand']")
    ET.SubElement(hand, "site", name="grasp_site", pos="0 0 0.103", size="0.006", rgba="0.2 0.8 0.9 1", group="4")
    mount = ET.SubElement(hand, "body", name="wrist_camera_mount", pos="0.065 0 0.015")
    ET.SubElement(mount, "geom", name="camera_housing", type="box", size="0.022 0.038 0.014",
                  rgba="0.10 0.13 0.17 1", mass="0.075", contype="0", conaffinity="0")
    # Tilt the optical axis 12 degrees toward the gripper center. The side-mounted
    # camera otherwise places a held object just beyond the horizontal FoV.
    ET.SubElement(mount, "camera", name="wrist_rgbd", pos="0 0 0.016", xyaxes="0.9781476 0 0.2079117 0 -1 0", fovy=str(c["camera"]["fovy"]))
    ET.SubElement(world, "camera", name="overview", pos="1.55 -1.85 1.85", xyaxes="0.792 0.610 0 -0.225 0.292 0.930", fovy="48")
    ET.SubElement(world, "camera", name="top", pos="0.2 0 2.6", xyaxes="1 0 0 0 1 0", fovy="55")
    obj = c["object"]
    object_z = z + obj["size"][2]/2 + 0.001
    body = ET.SubElement(world, "body", name="object", pos=vec([*obj["position_xy"], object_z]))
    ET.SubElement(body, "freejoint", name="object_free")
    ET.SubElement(body, "geom", name="object_geom", type="box", size=vec([s/2 for s in obj["size"]]),
                  mass=str(obj["mass"]), rgba="0.93 0.40 0.08 1", friction="1 0.005 0.0001", condim="4")
    # Disabled in the scene viewer. Transport experiments explicitly enable this
    # ideal rigid grasp after resetting the robot and object to compatible poses.
    ET.SubElement(root.find("equality"), "weld", name="transport_grasp", body1="hand", body2="object",
                  relpose="0 0 0.103 1 0 0 0", active="false", solref="0.005 1")
    for obstacle in c["obstacles"]:
        body = ET.SubElement(world, "body", name=obstacle["name"], pos=vec([*obstacle["position_xy"], z+obstacle["size"][2]/2]), mocap="true")
        ET.SubElement(body, "geom", name=obstacle["name"]+"_geom", type="box",
                      size=vec([s/2 for s in obstacle["size"]]), rgba="0.39 0.47 0.58 1")
    support_qpos = []
    if c.get("placement_support"):
        support = c["placement_support"]
        support_qpos = [*support["position_xy"], z+support["size"][2]/2, 1, 0, 0, 0]
        base = ET.SubElement(world, "body", name="placement_support", pos=vec(support_qpos[:3]))
        ET.SubElement(base, "freejoint", name="placement_support_free")
        ET.SubElement(base, "geom", name="placement_support_geom", type="box",
                      size=vec([v/2 for v in support["size"]]), mass=str(support["mass"]),
                      rgba="0.2 0.45 0.8 1", friction="1 0.005 0.0001", condim="4")
    target_z = support_height(c)
    target = c["target"]
    ET.SubElement(world, "geom", name="target_region", type="box", pos=vec([*target["position_xy"], target_z+.0005]),
                  size=vec([s/2 for s in target["size_xy"]]+[.0005]), rgba="0.18 0.72 0.38 0.5", contype="0", conaffinity="0")
    ET.SubElement(world, "site", name="target_center", pos=vec([*target["position_xy"], target_z+obj["size"][2]/2]),
                  size="0.008", rgba="0.1 0.9 0.3 1", group="4")
    key = root.find("keyframe/key")
    key.set("qpos", vec(c["home_joints"]+[.04,.04]+obj["position_xy"]+[object_z,1,0,0,0]+support_qpos))
    key.set("ctrl", vec(c["home_joints"]+[255]))
    path = ROOT / "models/scene.xml"
    path.parent.mkdir(exist_ok=True)
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding="unicode")
    return path, c


if __name__ == "__main__":
    print(build()[0])
