"""Public task/scene construction for paired passage-width experiments."""
import copy
import numpy as np
import mujoco


def reset_wall_clearance(model, data):
    """Evaluator-only signed distances for fixture validation before motion."""
    walls=[model.geom(name+"_geom").id for name in ("wall_left","wall_right")]
    robot=[]
    for geom in range(model.ngeom):
        body=model.geom_bodyid[geom]
        while body>0 and model.body(body).name!="link0":
            body=model.body_parentid[body]
        if body>0 and (model.geom_contype[geom] or model.geom_conaffinity[geom]):
            robot.append(geom)
    if not robot:
        raise ValueError("No robot collision geometries found")
    distances=[(float(mujoco.mj_geomDistance(model,data,g,w,1.,None)),g,w)
               for g in robot for w in walls]
    distance,geom,wall=min(distances)
    obj=model.geom("object_geom").id
    object_distance=min(float(mujoco.mj_geomDistance(model,data,obj,w,1.,None)) for w in walls)
    if not np.isfinite([distance,object_distance]).all():
        raise ValueError("Nonfinite reset geometry distance")
    return {"minimum_robot_wall_distance_m":distance,"minimum_object_wall_distance_m":object_distance,
            "robot_body":model.body(model.geom_bodyid[geom]).name,"wall":model.geom(wall).name,
            "robot_collision_geometries":len(robot)}


def passage_scene(base, width, settings):
    dimensions=[width,settings["wall_thickness_m"],settings["wall_length_m"],settings["wall_height_m"]]
    if not np.isfinite(dimensions).all() or min(dimensions)<=0:
        raise ValueError("Passage dimensions must be positive and finite")
    scene=copy.deepcopy(base)
    x,y=settings["center_xy_m"]
    thickness,length,height=dimensions[1:]
    scene["obstacles"]=[{"name":name,"position_xy":[x+sign*(width/2+thickness/2),y],
                          "size":[thickness,length,height]} for name,sign in (("wall_left",-1),("wall_right",1))]
    scene["workspace"]={"object_center_max_z_m":scene["table"]["height"]+settings["object_center_ceiling_above_table_m"]}
    scene["passage"]={"center_x_m":x,"width_m":width,"entry_y_m":y-length/2,
                       "exit_y_m":y+length/2,"wall_top_z_m":scene["table"]["height"]+height}
    return scene


def passage_task(base, settings):
    task=copy.deepcopy(base)
    task.update(name=settings["study"],control_period=settings["control_period_s"],
                timeout_seconds=settings["timeout_seconds"],placement_tolerance_xy_m=settings["placement_tolerance_xy_m"],
                transport_height_above_table=settings["transport_height_above_table_m"],
                transfer_via_xy=copy.deepcopy(settings["transfer_via_xy"]),
                reference_times_s=settings["reference_times_s"],reference_phases=settings["reference_phases"])
    return task
