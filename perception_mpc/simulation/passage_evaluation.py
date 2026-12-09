"""Evaluator-only physical passage crossing and engine-reported object/wall distances."""
import mujoco
import numpy as np


class PassageEvaluation:
    def __init__(self, model, data, scene):
        self.gate=scene["passage"]
        self.object_id=model.body("object").id
        self.object_geom=model.geom("object_geom").id
        self.wall_geoms=[model.geom(o["name"]+"_geom").id for o in scene["obstacles"]]
        self.half=np.asarray(scene["object"]["size"])/2
        self.previous_y=float(data.xpos[self.object_id,1])
        self.started_before=self.previous_y<self.gate["entry_y_m"]
        self.entry=False
        self.exit=False
        self.bypass=False
        self.crossings=[]
        self.minimum_distance=None
        self.minimum_inside_distance=None
        self.minimum_opening_clearance=None

    def update_pose(self, position, rotation, now, signed_wall_distance):
        """Pure scorer, also usable for synthetic crossing/bypass checks."""
        if not np.isfinite(signed_wall_distance):
            raise RuntimeError("Nonfinite object/wall geometry distance")
        extent=np.abs(rotation)@self.half
        clearance=self.gate["width_m"]/2-abs(position[0]-self.gate["center_x_m"])-extent[0]
        below_top=position[2]+extent[2]<=self.gate["wall_top_z_m"]+1e-9
        overlaps=position[1]+extent[1]>=self.gate["entry_y_m"] and position[1]-extent[1]<=self.gate["exit_y_m"]
        fits=clearance>=-1e-9 and below_top
        self.minimum_distance=float(signed_wall_distance) if self.minimum_distance is None else min(self.minimum_distance,float(signed_wall_distance))
        if overlaps:
            self.bypass|=not fits
            self.minimum_inside_distance=float(signed_wall_distance) if self.minimum_inside_distance is None else min(self.minimum_inside_distance,float(signed_wall_distance))
            self.minimum_opening_clearance=float(clearance) if self.minimum_opening_clearance is None else min(self.minimum_opening_clearance,float(clearance))
        for name,plane in (("entry",self.gate["entry_y_m"]),("exit",self.gate["exit_y_m"])):
            if self.previous_y<plane<=position[1]:
                self.crossings.append({"plane":name,"time_s":float(now),"fits":bool(fits),"opening_clearance_m":float(clearance)})
                if name=="entry" and fits:
                    self.entry=True
                if name=="exit" and fits and self.entry:
                    self.exit=True
        self.previous_y=float(position[1])

    def update(self, model, data):
        distance=min(mujoco.mj_geomDistance(model,data,self.object_geom,wall,1.,None) for wall in self.wall_geoms)
        self.update_pose(data.xpos[self.object_id],data.xmat[self.object_id].reshape(3,3),data.time,distance)

    def report(self):
        return {"valid_traversal":bool(self.started_before and self.entry and self.exit and not self.bypass),
                "entry_crossed":self.entry,"exit_crossed":self.exit,"bypass_detected":bool(self.bypass),
                "minimum_object_wall_distance_m":self.minimum_distance,
                "minimum_inside_object_wall_distance_m":self.minimum_inside_distance,
                "minimum_opening_footprint_clearance_m":self.minimum_opening_clearance,
                "crossings":self.crossings}
