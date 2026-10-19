from base import RGBDSensor
from control import Manipulator

from ultralytics import YOLO
import open3d as o3d
import numpy as np
import cv2


class ObjectDetector:
    def __init__(self,):
        self.detector = YOLO("./weights/best.pt")

    def detect_objects(self, rgbImage):
        '''
        returns obj_labels and 2D bounding box the objects in the rgb image
        args
            rgbImage : RGB image containing object to be identified

        please note that due to openCV default BGR convention, you will need to 
        first convert the image to BGR before feeding to the detector
        '''
        bgrImage = cv2.cvtColor(rgbImage, cv2.COLOR_RGB2BGR)
        results = self.detector(bgrImage, verbose=False)

        detections = []
        for result in results:
            for box in result.boxes:
                cls_id = int(box.cls[0].item())
                label = self.detector.names[cls_id]
                bbox = box.xyxy[0].detach().cpu().numpy().astype(np.float32)
                detections.append((label, bbox))

        print("YOLO detections:", detections)
        return detections


class Perception:
    def __init__(self, manipulator:Manipulator):
        self.sensor = RGBDSensor()
        self.obj_detector = ObjectDetector()
        self.manipulator = manipulator
        self.depth_processor = DepthProcessor()
        self._place_counter = 0

    def generate_exploration_poses(self,):
        '''
        returns list of 7D joint poses to explore the scene
        '''
        home = list(self.manipulator.PANDA_HOME_POSITION)
        # Sweep across yaw (joint 0) and adjust pitch/reach (joints 1, 3, 5)
        # to cover the right side, center, and left side (shelf/plate) of the table
        exploration_poses = [
            home,
            # Right side & front-right (fruits region)
            [-0.45, -0.65, 0.0, -2.10, 0.0, 1.45, 0.80],
            [-0.25, -0.50, 0.0, -1.95, 0.0, 1.45, 0.80],
            # Center far & near
            [0.00, -0.45, 0.0, -1.90, 0.0, 1.45, 0.80],
            # Left side (wood block & shelf/plate region)
            [0.45, -0.55, 0.0, -2.00, 0.0, 1.45, 0.80],
            [0.95, -0.65, 0.0, -2.05, 0.0, 1.45, 0.80],
            [1.25, -0.75, 0.0, -2.15, 0.0, 1.40, 0.80],
        ]
        return exploration_poses

    def identify_objects(self, pointcloud_clusters):
        '''
        assigns labels to all object clusters in the pointcloud_clusters
        args
            pointcloud_clusters : clustered pointclouds
        returns
            objs : dictionary containing labels and spatial information of all the objects in the scene
                    {obj_label: obj_pointcloud}
        '''
        objs = {}
        if not pointcloud_clusters:
            return objs

        for cluster in pointcloud_clusters:
            top_pos = self.depth_processor.get_cluster_top_position(cluster)
            self.manipulator.move_in_task_space(top_pos, [np.pi, 0, 0])

            rgbImg, depthImg, T_cb, intrinsics = self.sensor.get_observation(
                self.manipulator.pybullet_client, self.manipulator.pandaId
            )

            # Return to home position after visiting the cluster to avoid collisions
            self.manipulator.move_home()

            detections = self.obj_detector.detect_objects(rgbImg)
            if not detections:
                continue

            # Project the top center of the 3D cluster to the 2D image
            aabb = cluster.get_axis_aligned_bounding_box()
            center = aabb.get_center()
            max_z = aabb.get_max_bound()[2]
            query_pt = np.array([center[0], center[1], max_z])
            u, v = self.depth_processor.project_world_to_image(query_pt, intrinsics, T_cb)

            best_label = None
            best_dist = float('inf')

            # First check bounding boxes that directly contain (u, v), or pick closest center
            for label, bbox in detections:
                x1, y1, x2, y2 = bbox
                bx = 0.5 * (x1 + x2)
                by = 0.5 * (y1 + y2)
                dist = np.hypot(u - bx, v - by)

                inside = (x1 - 15 <= u <= x2 + 15) and (y1 - 15 <= v <= y2 + 15)
                score = dist if inside else dist + 200.0

                if score < best_dist:
                    best_dist = score
                    best_label = label

            if best_label is not None and best_dist < 350.0:
                # If label already exists, keep the cluster with more points or update
                if best_label not in objs or len(cluster.points) > len(objs[best_label].points):
                    objs[best_label] = cluster

        print("Identified scene objects:", list(objs.keys()))
        return objs

    def get_object_pick_pose(self, obj_label:str, objs:dict):
        '''
        returns 6D pose of the queried object: obj_label
        args
            obj_label : query object label
            objs : dictionary containing labels and spatial information of all the objects in the scene
        '''
        if obj_label not in objs and (obj_label + "Id") in objs:
            obj_label = obj_label + "Id"

        cluster = objs[obj_label]
        aabb = cluster.get_axis_aligned_bounding_box()
        center = aabb.get_center()
        pick_pos = [np.float64(center[0]), np.float64(center[1]), np.float64(center[2])]
        pick_orn = [np.pi, 0, 0]
        print("Object pose (world):", pick_pos)
        return pick_pos, pick_orn
    
    def get_obj_place_pose(self, obj_label:str, target_obj_label:str, objs:dict):
        '''
        returns 6D target pose for object to be placed at target object location
        args
            obj_label : to be placed object label
            target_obj_label : label of the object on which object is to be placed
            objs : dictionary containing labels and spatial information of all the objects in the scene
        '''
        if target_obj_label not in objs and (target_obj_label + "Id") in objs:
            target_obj_label = target_obj_label + "Id"

        target_cluster = objs[target_obj_label]
        pts = np.asarray(target_cluster.points)
        max_z = np.max(pts[:, 2])

        # Focus on the top part of the cluster (the plate surface) to compute its XY center
        top_mask = pts[:, 2] >= (max_z - 0.05)
        if np.any(top_mask):
            center_xy = np.mean(pts[top_mask, :2], axis=0)
        else:
            center_xy = target_cluster.get_axis_aligned_bounding_box().get_center()[:2]

        # Small spread offsets on the plate so placed fruits do not knock each other off
        offsets = [
            (0.015, 0.015),
            (-0.015, 0.015),
            (0.015, -0.015),
            (-0.015, -0.015),
            (0.0, 0.0),
        ]
        dx, dy = offsets[self._place_counter % len(offsets)]
        self._place_counter += 1

        place_pos = [
            np.float64(center_xy[0] + dx),
            np.float64(center_xy[1] + dy),
            np.float64(max_z)
        ]
        place_orn = [np.pi, 0, 0]
        return place_pos, place_orn

    # Alias to match both naming conventions in assignment doc and starter code
    get_object_place_pose = get_obj_place_pose
    
    def exlpore_scene(self, exlporation_poses:list[list]):
        '''
        explore the scene using generated exploration poses and return collected pointclouds
        args
            exploration_poses : list with set of proposed 7D joint positions fullfilling environment/scene exploration
        returns
            pointclouds : list of collected pointclouds from the exploration
        '''
        pointclouds = []
        for pose in exlporation_poses:
            self.manipulator.move_joints(pose)
            rgbImg, depthImg, T_cb, intrinsics = self.sensor.get_observation(
                self.manipulator.pybullet_client, self.manipulator.pandaId
            )
            pcd_cam = self.depth_processor.rgbd_to_pointcloud(
                rgbImg, depthImg, intrinsics, self.sensor.IMG_WIDTH, self.sensor.IMG_HEIGHT
            )
            pcd_world = self.depth_processor.transform_pointcloud(pcd_cam, T_cb)
            pointclouds.append(pcd_world)

        self.manipulator.move_home()
        return pointclouds

    explore_scene = exlpore_scene


class DepthProcessor:
    def __init__(self,):
        pass

    def rgbd_to_pointcloud(self, rgb, depth, intrinsics=None, width=640, height=480):
        '''
        returns a colored pointcloud in the camera frame
        args
            rgb : RGB image
            depth : depth image
            intrinsics : list - [fx, fy, cx, cy] : intrinsic parameters from k matrix
        '''
        if intrinsics is None:
            # Default intrinsics for 640x480 FOV=70 aspect=1
            fx, fy, cx, cy = 457.007, 342.755, 320.0, 240.0
        else:
            fx, fy, cx, cy = intrinsics

        v_grid, u_grid = np.indices((height, width), dtype=np.float64)
        Z = depth.astype(np.float64)

        # Keep valid depth points inside near/far range
        valid_mask = (Z > 0.05) & (Z < 1.95)
        u_valid = u_grid[valid_mask]
        v_valid = v_grid[valid_mask]
        z_valid = Z[valid_mask]

        X = (u_valid - cx) * z_valid / fx
        Y = (v_valid - cy) * z_valid / fy
        points = np.stack((X, Y, z_valid), axis=-1)

        colors = rgb[valid_mask].astype(np.float64) / 255.0

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd.colors = o3d.utility.Vector3dVector(colors)
        return pcd

    def transform_pointcloud(self, pointcloud:o3d.geometry.PointCloud, transform):
        '''
        returns a pointcloud transformed in the target transform frame
        args
            pointcloud : 
            transform : 
        returns
            pointcloud_base : pointcloud transformed in the robot base frame
        '''
        pcd_transformed = o3d.geometry.PointCloud(pointcloud)
        pcd_transformed.transform(transform)
        return pcd_transformed

    def register_pointclouds(self, pcds:list):
        '''
        returns a poincloud aligned in a single frame
        args
            pcds : list of pointclouds
        returns
            scene_pointcloud : combined and aligned pointcloud in a single frame from pcds
        '''
        if not pcds:
            return o3d.geometry.PointCloud()

        scene_pointcloud = o3d.geometry.PointCloud(pcds[0])
        threshold = 0.02
        init_trans = np.eye(4)

        for pcd in pcds[1:]:
            if len(pcd.points) == 0:
                continue
            reg_p2p = o3d.pipelines.registration.registration_icp(
                pcd,
                scene_pointcloud,
                threshold,
                init_trans,
                o3d.pipelines.registration.TransformationEstimationPointToPoint()
            )
            aligned_pcd = o3d.geometry.PointCloud(pcd)
            aligned_pcd.transform(reg_p2p.transformation)
            scene_pointcloud += aligned_pcd

        scene_pointcloud = scene_pointcloud.voxel_down_sample(voxel_size=0.004)
        return scene_pointcloud

    def visualize_pointcloud(self, pcds:list[o3d.geometry.PointCloud]):
        '''
        this function will visualize the pointcloud(s) present in the list `pcds`
        args
            pcds: list of pointclouds to be visualized (could be single/multiple pointclouds)
        '''
        if isinstance(pcds, o3d.geometry.PointCloud):
            pcds = [pcds]
        o3d.visualization.draw_geometries(pcds)

    def remove_plane(self, scene_pcd):
        '''
        this function removes a plane that maximally fits a plane equation (criterion)
        args
            scene_pcd : pointcloud of a scene
        '''
        if len(scene_pcd.points) < 3:
            return scene_pcd

        plane_model, inliers = scene_pcd.segment_plane(
            distance_threshold=0.012,
            ransac_n=3,
            num_iterations=1000
        )
        outlier_cloud = scene_pcd.select_by_index(inliers, invert=True)
        return outlier_cloud

    def remove_planes(self, scene_pcd):
        '''
        this function iteratively removes multiple planes from the scene_pcd
        '''
        pcd = o3d.geometry.PointCloud(scene_pcd)
        if len(pcd.points) > 0:
            pcd = pcd.voxel_down_sample(voxel_size=0.004)

        # Iteratively remove the two dominant horizontal planes (ground plane and tabletop)
        for _ in range(2):
            pcd = self.remove_plane(pcd)

        # Remove any residual points below the tabletop surface (table height is ~0.045m)
        pts = np.asarray(pcd.points)
        if len(pts) > 0:
            above_table_idx = np.where(pts[:, 2] > 0.052)[0]
            pcd = pcd.select_by_index(above_table_idx)

        return pcd

    def cluster_objects(self, scene_pcd, robot_base=None):
        '''
        this function clusters the pointcloud
        args
            scene_pcd : merged pointcloud of the scene
        '''
        if len(scene_pcd.points) == 0:
            return []

        labels = np.array(
            scene_pcd.cluster_dbscan(eps=0.032, min_points=25, print_progress=False)
        )
        max_label = labels.max()

        clusters = []
        for cluster_id in range(max_label + 1):
            indices = np.where(labels == cluster_id)[0]
            if len(indices) < 250:
                continue

            cluster_pcd = scene_pcd.select_by_index(indices)
            center = cluster_pcd.get_axis_aligned_bounding_box().get_center()

            # Exclude clusters belonging to the robot arm / base near (0, 0)
            dist_from_base = np.hypot(center[0], center[1])
            if dist_from_base < 0.22:
                continue

            clusters.append(cluster_pcd)

        print(f"Found {len(clusters)} object clusters via DBSCAN.")
        return clusters

    def get_cluster_top_position(self, cluster):
        '''
        args
            cluster : a cluster from the clustered pointcloud which manipulator aims to understand
        '''
        aabb = cluster.get_axis_aligned_bounding_box()
        pts = np.asarray(cluster.points)
        max_z = aabb.get_max_bound()[2]

        # Compute XY center of the top surface of the cluster
        top_pts = pts[pts[:, 2] >= (max_z - 0.04)]
        if len(top_pts) > 0:
            cx, cy = np.mean(top_pts[:, 0]), np.mean(top_pts[:, 1])
        else:
            center = aabb.get_center()
            cx, cy = center[0], center[1]

        # Hover 0.35m above the cluster top (and account for the +0.04m camera X-offset on link 11)
        top_position = [float(cx - 0.04), float(cy), float(max_z + 0.35)]
        return top_position
    
    def project_world_to_image(self, point_world, intrinsics, T_cb):
        """
        args:
            point_world : (x,y,z) in robot base (world) frame
            intrinsics : list [fx, fy, cx, cy] - camera intrinsic parameters
            T_cb: (4x4) transform of camera frame wrt robot base frame
        returns:
            (u, v): pixel coordinates
        """
        fx, fy, cx, cy = intrinsics
        pt_world_h = np.array([point_world[0], point_world[1], point_world[2], 1.0], dtype=np.float64)
        T_bc = np.linalg.inv(T_cb)
        pt_cam = T_bc @ pt_world_h

        X, Y, Z = pt_cam[0], pt_cam[1], pt_cam[2]
        if abs(Z) < 1e-6:
            Z = 1e-6

        u = int(round(fx * (X / Z) + cx))
        v = int(round(fy * (Y / Z) + cy))
        return (u, v)
    