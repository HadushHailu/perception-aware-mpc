"""Interactive scene and headless RGB-D preview. No manipulation controller yet."""
import argparse
import json
import os
import time
from pathlib import Path

from perception_mpc.paths import ROOT
from perception_mpc.simulation.build_scene import build


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Save RGB/depth previews and validate physics")
    parser.add_argument("--seconds", type=float, default=5, help="Headless validation duration")
    parser.add_argument("--config", type=Path)
    args = parser.parse_args()
    if args.headless:
        os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    import numpy as np

    scene, config = build(args.config)
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    if args.headless:
        from PIL import Image
        out = ROOT / "outputs/scene_preview"
        out.mkdir(parents=True,exist_ok=True)
        initial = data.qpos.copy()
        for _ in range(round(args.seconds/model.opt.timestep)):
            mujoco.mj_step(model, data)
        if not np.isfinite(data.qpos).all():
            raise RuntimeError("Nonfinite simulation state")
        warnings = {mujoco.mjtWarning(i).name: int(w.number) for i,w in enumerate(data.warning) if w.number}
        if warnings:
            raise RuntimeError(f"MuJoCo warnings: {warnings}")
        object_id = model.body("object").id
        expected_z = config["table"]["height"] + config["object"]["size"][2]/2
        if abs(data.xpos[object_id, 2]-expected_z) > .005:
            raise RuntimeError("Object did not remain supported by tabletop")
        arm_drift = float(np.max(np.abs(data.qpos[:7]-initial[:7])))
        if arm_drift > .05:
            raise RuntimeError(f"Home pose drift too large: {arm_drift}")
        # Ignore the designed base/table mounting contact when checking interference.
        bad_contacts = []
        for contact in data.contact:
            names = [model.geom(g).name for g in [contact.geom1, contact.geom2]]
            if contact.dist < -.001 and "object_geom" not in names and model.body("link0").id not in model.geom_bodyid[[contact.geom1, contact.geom2]]:
                bad_contacts.append(names)
        if bad_contacts:
            raise RuntimeError(f"Unexpected penetrating contacts: {bad_contacts}")
        w, h = config["camera"]["width"], config["camera"]["height"]
        camera_metadata = {}
        with mujoco.Renderer(model, height=h, width=w) as renderer:
            for name in ["overview", "top", "wrist_rgbd"]:
                renderer.update_scene(data, camera=name)
                Image.fromarray(renderer.render()).save(out/f"{name}.png")
            # Clip distances are scaled by model extent; set the requested meter bounds.
            model.vis.map.znear = config["camera"]["near"] / model.stat.extent
            model.vis.map.zfar = config["camera"]["far"] / model.stat.extent
            renderer.enable_depth_rendering()
            renderer.update_scene(data, camera="wrist_rgbd")
            depth = renderer.render().copy()
            if not np.isfinite(depth).all() or np.min(depth) <= 0:
                raise RuntimeError("Invalid metric depth image")
            np.save(out/"wrist_depth_m.npy", depth)
            # Fixed 0-2 m display scale: nearer surfaces are brighter.
            Image.fromarray(np.uint8(255*(1-np.clip(depth/2, 0, 1)))).save(out/"wrist_depth_preview.png")
            renderer.disable_depth_rendering()
            renderer.enable_segmentation_rendering()
            renderer.update_scene(data, camera="wrist_rgbd")
            segmentation = renderer.render()
            visible = (segmentation[:,:,0] == model.geom("object_geom").id) & (segmentation[:,:,1] == int(mujoco.mjtObj.mjOBJ_GEOM))
            visible_pixels = int(visible.sum())
            if visible_pixels < 50:
                raise RuntimeError(f"Object not visible in wrist camera: {visible_pixels} pixels")
        for name in ["overview", "top", "wrist_rgbd"]:
            cid = model.camera(name).id
            focal = h/(2*np.tan(np.deg2rad(model.cam_fovy[cid])/2))
            camera_metadata[name] = {"K": [[float(focal),0,(w-1)/2],[0,float(focal),(h-1)/2],[0,0,1]],
                                     "position_world": data.cam_xpos[cid].tolist(),
                                     "rotation_world_from_camera": data.cam_xmat[cid].reshape(3,3).tolist()}
        report = {"mujoco_version": mujoco.__version__, "simulated_seconds": float(data.time),
                  "arm_home_drift_rad": arm_drift, "object_position_world": data.xpos[object_id].tolist(),
                  "wrist_object_visible_pixels": visible_pixels, "warnings": warnings,
                  "cameras": camera_metadata, "camera_axes": "MuJoCo: +X right, +Y up, viewing direction -Z",
                  "depth": "Ideal axial depth in meters; no sensor noise model applied"}
        (out/"validation.json").write_text(json.dumps(report, indent=2)+"\n")
        print(json.dumps({k:v for k,v in report.items() if k != "cameras"}, indent=2))
        print(f"Previews saved to {out}")
    else:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer.cam.lookat[:] = [.15, 0, 1.05]
            viewer.cam.distance = 2.4
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -25
            while viewer.is_running():
                start = time.monotonic()
                with viewer.lock():
                    mujoco.mj_step(model, data)
                viewer.sync()
                time.sleep(max(0, model.opt.timestep - (time.monotonic()-start)))


if __name__ == "__main__":
    main()
