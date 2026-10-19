
from perception import Perception
import numpy as np




class Planner:
    def __init__(self, manipulator):
        self.manipulator = manipulator
        self.perceptor = Perception(manipulator)

    def get_clear_task_plan(self, objs):
        '''
        returns a sequential action plan executable by manipulator to place all the objects in the plate
        you can write the plans for specific objects such that plan steps are manipulator function calls, and robust to object location randomization
        '''
        plan = []
        if not objs:
            print("No objects found to plan for.")
            return plan

        # Identify the plate label in objs
        plate_label = "plateId" if "plateId" in objs else ("plate" if "plate" in objs else None)
        if plate_label is None:
            print("Warning: Plate not detected in scene objects!")
            return plan

        # Non-manipulable objects to skip when clearing fruits to the plate
        ignore_labels = {plate_label, "plateId", "plate", "wood_blockId", "wood_block"}

        for obj_label in objs.keys():
            if obj_label in ignore_labels:
                continue
            sub_plan = self.pick_place_object_plan(obj_label, plate_label, objs)
            plan.extend(sub_plan)

        return plan

    def pick_place_object_plan(self, obj_label, place_location_label, objs):
        '''
        returns a sequential action plan executable by manipulator to pick a object and place it at a specified location
        args
            obj_label : label of object to pick
            place_location label : label of object on which the object is to be placed
        '''
        pick_pos, pick_orn = self.perceptor.get_object_pick_pose(obj_label, objs)
        place_pos, place_orn = self.perceptor.get_obj_place_pose(obj_label, place_location_label, objs)

        steps = [
            (self.manipulator.pick_object_from, (pick_pos, pick_orn)),
            (self.manipulator.place_object_at, (place_pos, place_orn)),
        ]
        return steps