
# Final Lab Assignment

# Overview

- **Overall Aim.** This assignment aims at performing object grasping tasks with a robotic arm. In this assignment, we will work with the realistic setting where the robot will know about its own state but will estimate objects in its workspace by collecting visual-depth observations with an RGB-D camera mounted on the robot arm.
- **Robot with an RGB-D sensor in a table top setting.** Consider a real world table-top environment with a robot arm. The robot perceives the world through an RGB-D camera mounted near its end-effector (commonly referred to as an _eye-in-hand_ configuration). The robot’s goal is to manipulate objects placed on a table in front of the robot. Note that the camera will move with the robot arm and it will be used to estimate the state of the robot’s environment in terms of which objects are present, where are they located and what is their extent.
- **PyBullet as Robot Simulator:** We will use PyBullet to simulate the robot behaviour. Since the setting of the assignment is very close to the real world, access to privileged information from PyBullet is restricted. You are permitted to use only those PyBullet functions necessary for controlling the robot and obtaining its joint states. Functions that provide direct access to ground-truth information, such as object positions, orientations, or segmentation masks (e.g., `p.getBasePositionAndOrientation`, `p.getCameraImage`), must not be used in your implementation. Note that such information would not be available in a real-world setting. You will be provided with a helper function that returns RGB-D observations from the eye-in-hand camera, designed to more closely mimic the outputs of a real-world sensor.
- **Working with point clouds.** The point cloud processing will be done with the **Open3D library (**[https://pypi.org/project/open3d/**](https://pypi.org/project/open3d/**))**. Overall, two capabilities need to be implemented. One that estimates the robot’s world in terms of objects present in the scene. Once, the scene is estimated, the robot should be able to grasp any object in the scene - this will be the second part. The first part will be the majority of the assignment.
- **General Comments.** In order to implement the pipeline some basic stages have been provided. Once you have developed the system, you can improve the system with your own understanding and creativity.
- **Please start the assignment on time.** This assignment builds on experience with past assignments and will require time for experiments. Note that pointers have been provided throughout the assignment and you will need to budget time to read up on algorithms based on the pointers. Hence, please start the assignment early.

# Environment Setup

1. **Starter Code.** The starter code is available below (link). The downloaded zip package has the following structure. Note that you are required to edit **only the files listed in red** below. Do not modify any other file(s).

[link](https://drive.google.co70853402bfc78ea1278f931d5ed2cc7f857006215fbc1a1d4c3b46925ab62b",
  "source_status": "active",m/file/d/1q6GTCAhW4b2aogc5bhySMo283iy_qgdR/view?usp=drive_link)

```yaml
A4
├── src 
│   ├── base.py
│   ├── init_state.json
│   ├── control.py
│   ├── perception.py
│   ├── planning.py
│   ├── main.py
│   ├── weights
│   └── assets
└── a4_2026.yml
```

1. **System Requirements and Conda Environment.**
    1. We strongly suggest using a Linux machine with a display for this assignment. Using a Mac or Windows system may require different setup which we have not focused on. Students may need to work on their own for such alternatives.
    2. Display is required to open PyBullet in GUI mode. If you are working on server, then use X11 forwarding or run PyBullet in Direct mode. For windows and mac, you can use external tools like [MobaXterm](https://mobaxterm.mobatek.net/) and [XQuartz](https://www.xquartz.org/).
    3. Please install [[conda]](https://conda.io/projects/conda/en/latest/user-guide/install/index.html) and set up the environment using environment file given below. Do not add extra packages. Your code will be run in a predefined Linux environment, offline. If you believe additional packages are essential, discuss them on Piazza.

```bash
# Instructions to set up on Linux
cd A4
conda env create -f a4_2026.yml
conda activate a4_2026
```

1. **PyBullet Environment.** The starter code will load the simulation environment consisting of necessary models to define the scene (ground plane, table, robot). The robot arm is mounted with an RGB-D camera. The visual and depth images from the camera can be accessed through an API provided below.
2. **Open3D.** We will be using the [Open3D library](https://www.open3d.org/) for the point cloud processing. This assignment can make use of existing functions from there.

![[Pasted image 20261013161102.png]]

_Figure: Shows the PyBullet initialized environment that appears once the starter code is run._

# Problem Description

The assignment contains two parts. Part I involves development of the perception pipeline for the robot to explore the environment and estimate the objects present in the scene. The estimation is from observations captured from an RGB-D camera mounted on the robot arm. A candidate approach is presented as sub-parts in Part I which involve determining the point cloud, processing it, obtaining object proposals and recognising objects. Please follow the guidelines provided to arrive at an entire pipeline. Part II involves performing picking/placing tasks based on the objects determined in Part I. The guidelines provide an approach to performing perception. Later you may optionally improve the pipeline with your own ideas.

The learning objective of this exercise is to gain experience with a methodology that will allow a robotic agent to operate in a general application domain where it would not be given object extents and location. Hence, keep your implementation general. In other words, you can assume that there is a table top (a planar surface) in front of the robot and the robot is aware of the _types/categories_ of objects can be present. But, do not assume anything about the object locations, so that your approach works for any scene on the table top that the robot may need to interact with.

## Part I: Estimating Objects in the Scene via Sensing

- In this part, you will develop a pipeline that allows a robot to take a observations from the world and determines a geometric model of the interact-able objects and can then perform picking/placing tasks. The robot scans the workspace actively with its RGB-D camera mounted on the robot arm. Initially robot will be at the home position.
- The collected sensory observations can be fused to estimate a coherent environment representation of the scene. The point cloud would then be processed further to determine objects and their class labels.

![[Pasted image 20261013161113.png]]

_Figure: The environment setup, when robot moves to the home position. The images on the left show the RGB-D observations._

This exercise is divided into a sequence of steps to form a pipeline which are detailed next. Your implementation can follow the guidelines provided. Later, you can improve the pipeline with your own ideas.

### Subpart 1(a): Exploration and Recording Multiple Observations from the Arm Mounted Camera

1. **Generation of Sensing Poses.** The robot must first _explore_ its environment to build an understanding of the scene. Implement an approach to decide poses where the robot arm can move and the camera can acquire multiple observations of the table top scene. There can be several strategies for exploration. Further, you are free to design your own strategy. A potential strategy for exploring an environment with multiple viewpoints can consider aspects such as:
    
    - If you change **yaw (left-right turning)**, the robot can explore different sides of the table. Try a 180 degree sweep.
    - If you increase the **number of poses**, the scan becomes more detailed and covers more points.
    - If you change **pitch (up-down tilt)**, the robot can see objects from different heights/angles.
    
    Specifically, please implement the following functions.
    

```python
def generate_exploration_poses (self,):
	   '''  
	   generate scanning posses
	   '''      
	   # TODO
	   pass
```

```jsx
def explore_scene (self, exlporation_poses:list[list]):
    '''
    explore the scene using generated exploration poses and return collected pointclouds
    '''     
    # TODO  
    pass
```

1. **Move robot arm and record data.** Move the robot to each position to obtain an observation.

```python
def move_joints (self, target_joints)

    # TODO    
    pass
```

1. **Capture an image and depth observation (RGB-D).** A function is provided to capture an RGB-D image from the camera mounted on the robot arm. The function returns the RGB image, the aligned depth image, the camera frame to base frame transform, and the camera intrinsics. The image resolution is fixed by the sensor, with width = 640 and height = 480.

```python
#For more details, read base.py
rgbImg, depthImg, T_cb, intrinsics = sensor.get_observation()
```

### Subpart 1(b): Point Cloud Formation

1. **Covert RGB-D data to point cloud in the camera frame.** Each of the collected RGB-D images should be converted to a point cloud (a set of points each with X, Y, Z). From each pixel in the RGB-D _image_ [u, v, depth], form the point cloud point (a collection of 3D points) in camera frame using the following formula:
    
    $X = (u − cx) × Z / fx \\  
    Y = (v − cy) × Z / fy \\  
    Z = depth$
    
2. **Transformation to the World Frame.** Finally, transform the 3D points constituting the point cloud in the camera frame to a point cloud in the world frame. Transforming the point cloud in world frame will enable multiple point clouds of the scene to be combined together. Note that a single point cloud only represents the portion of the scene visible from that specific camera viewpoint. Hence, multiple point clouds captured from different viewpoints are to be combined together in your algorithm. Transform each resulting point from the camera coordinate system to the world coordinate frame using the known camera pose.
    

```python
def rgbd_to_pointcloud(rgb, depth):
    '''    
    Convert depth image to 3D point cloud    
    '''        
    # TODO
    pass
```

![[Pasted image 20261013161128.png]]


*Figure: Visualization. RGB-D to point cloud which is transformed to the world frame.* 


1. **Combining Multiple Partial Point Clouds.** Implement a function to fuse multiple point clouds. Use the Open3D implementation of Iterative Closest Point (ICP) algorithm.

```python
def register_pointclouds(pcds):
    '''    
    Merge point clouds    
    '''        
    # TODO
    pass
```

	![[Pasted image 20261013161252.png]]


_Figure: Example of a merged point cloud after ICP.* 


### Subpart 1(c): Estimating Object Clusters from Point Cloud

Please review the method in the open3D library ([https://www.open3d.org/docs/release/tutorial/geometry/pointcloud.html](https://www.open3d.org/docs/release/tutorial/geometry/pointcloud.html))

1. **Removal of the table and ground plane from point cloud.** In order to identify the objects, first, segment out the table and the ground plane from the point cloud.
    - Plane removal from point clouds is primarily achieved using the RANSAC (Random Sample Consensus) algorithm to iteratively detect and remove the largest planar surface (walls, floors) by calculating the optimal $Ax + By + Cz + D = 0$ equation for a subset of points and filtering those within a defined threshold distance.
    - For this, you need to first load the merged point cloud and apply down sampling to speed up the processing. Use _segment_plane_ to identify the largest plane (ground). Set the parameters. Finally extract the objects by removing the identified planes.

```python
def remove_plane(merged_pc):
	'''
	Use open 3D function here.
	'''
	# Todo
	pass
```

![[Pasted image 20261013161302.png]]
_Figure: Upon plane removal corresponding to the table and the floor, typically only the objects remain._

1. **Perform clustering of the point cloud.** Use the Open3D implementation of a clustering algorithm like [DBSCAN](https://en.wikipedia.org/wiki/DBSCAN).
    - DBSCAN (Density-Based Spatial Clustering of Applications with Noise) clusters point clouds by grouping points in high-density regions and labelling those in sparse regions as noise. Unlike K-means, it does not require you to pre-define the number of clusters and can find clusters of any arbitrary shape.
    - For this, you set the neighbour search radius and minimum points to form a cluster. For every point, find neighbors and mark it as Core, Border and Noise points. Starting from an un-visited Core point, expand a new cluster by recursively adding all neighboring Core points and their neighbors. Assign border points to the nearest cluster or label them as Noise, then repeat until all points are processed.

```python
def cluster_objects(self, extracted_objects_scene, robot_base):
    '''
    use open 3D dbscan
    '''
    # TODO
    pass
```

![[Pasted image 20261013161323.png]]


_Figure: Clustering in the 3D data provides an estimate of the objects present.


### Subpart 1(d): Assigning Classification Label to Clustered Point Clouds to Obtain Scene Objects and their Poses

1. **Using an Object Detector.** Note that RGB-D data has both RGB images and a depth image. To detect objects, we can use an object detector on the RGB image. For this part, let us use the YOLOv8 (from a library from Ultralytics - [details](https://docs.ultralytics.com/models/yolov8/#yolov8-usage-examples)) which is a real-time object detection model which outputs a bounding box for an object identifying its class label also. We have provided you with a trained YOLOv8 model, you can fine tune accordingly. The pre-trained weights are here:
    
    [best.pt](attachment:e120f6d1-bc47-4dc1-82dc-7a832b5f8ce2:best.pt)
    
    To use the pre-trained Yolov8 Model, import the YOLO model from ultralytics and then use it to get object detection masks.
    
    ```python
    from ultralytics import YOLO
    model = YOLO("path to the pre-trained weights")
    ```
    
    - **[Optional]** You can improve the detector with your own data training. Each image must have a corresponding label file as .txt, which contains (class_id, x_center ,y_center, width, height). The training details are also provided. The dataset directory should be structured as follows. Model training instructions appear subsequently.

```yaml
dataset/
 ├── images/
 │    ├── train/
 │    └── val/
 ├── labels/
 │    ├── train/
 │    └── val/
 └── data.yaml
```

```yaml
# Define the yolo model
model = YOLO("yolov8n.pt")
### Train the YOLO Model
model.train(data='./dataset/dataset.yaml', epochs=100, imgsz=640, device='cpu')
```

1. **Use the object detections to classify the corresponding 3D point cloud for an object**

From the previous step, you will have an object detector that can provide object detections for any RGB image captured by the arm. Note that the arm can be moved over a candidate region to identify the object lying under it.

```python
def identify_objects (self, objs_clusters):

 # TODO
 pass
```

Inside this function:

- Implement a function to move the robot arm to move on top of the object cluster. Then capture the image _(you should convert rgbImg to bgrImg before performing detection). Note: you can go to home position after going on top of each cluster to avoid collision with other objects._
- Next, use the object detector to process the image and obtain the bounding box proposals. Note that each image captured may have more than one objects (especially if objects are very close to each other). Use the detections to assigning correct label to the cluster. One way is to get cluster center, project it to the image _(using camera transform and instrincics)_ and find the matching bounding box from detection. You may use the function _cluster.get_axis_aligned_bounding_box()_. Store it for all the objects in objs: dict.

![[Pasted image 20261013161359.png]]

_Figure: Example of a cluster for a spherical object like a circular fruit. Each point in the point cloud has XYZ and colour._

```python
def get_cluster_top_position (self, cluster):
   #TODO
   pass
```

```python
def move_in_task_space (self, target_position):
    # TODO
    
    ''' Use move_joints function to move to joint position '''
    
    pass
```


![[Pasted image 20261013161437.png]]

_Figure: Robot moving to top of an object to capture an observation and find its semantic label_

```python
def detect_objects(model, rgbImg):
	'''
  Capture Image and 
	Use the trained model to assign label
	'''
	#TODO
	pass
```

![[Pasted image 20261013161451.png]]

_Figure: Yolo detections from cluster top position_

```jsx
YOLO detections: [('lemonId', array([     397.87,      372.12,      462.03,      429.86], dtype=float32)), ('orangeId', array([     456.51,      283.53,      547.15,      346.32], dtype=float32)), ('plumId', array([     356.03,      235.37,      418.39,      278.86], dtype=float32)), ('peachId', array([     309.24,      311.04,      375.04,      365.33], dtype=float32))]

```

1. **Knowing where the object is for downstream manipulation.** The above will associate the class information to the point cloud cluster. Next, perform pose estimation by obtaining the 3D pose of the target object in the scene. Use cluster centroid or max height as object pose:

```python
def get_object_pick_pose(self, obj_label:str, objs:dict):
  # TODO
  pass
  
def get_object_place_pose(self, obj_label:str, target_obj_label:str, objs:dict):
  # TODO
  pass
```

Example object pose:

```jsx
Object pose (world): [np.float64(0.43907262384478124), np.float64(-0.2610200090579161), np.float64(0.44650331251025654)]

```

## Part II: Object Manipulation using the Perceived Scene

From Part I, the robot has developed an understanding of which objects are there and where are they located. In this part, we develop the pipeline to perform manipulation on the detected objects.

1. **Manipulating an object.** Implement a function to move to the top of the object and grasp it using the crane grasping method. You will need to reason about the height at which the gripper must go above the object for appropriate picking.

```python
def pick_object_from(self, object_location, object_orientation):
  # TODO
  pass
  
def place_object_at(self, target_location, target_orientation):
  # TODO
  pass
```

1. **Sequential Manipulation.** Now write a top level function that allows multiple objects to be manipulated to complete a task. The task is to put all objects in the plate.

```python
def get_clear_task_plan(self, objs):
  # TODO
  pass
 
def execute_task_plan(self, plan):
	# TODO
	pass
```

# Evaluation Guidelines

The evaluation plan consists of two parts. The first part will be an offline [quantitative evaluation](https://docs.google.com/document/d/1Z04mJRhlD5CxkSR9-tbq5ycTSFIdxmtM4s6yi-gEiCY/edit?usp=sharing) of the pipeline (including goal reaching rate, correctness of plan and the object proposals) across different initial scenes. The second is the viva part for conceptual understanding of your work and additional efforts made by the students. The evaluation plan is approx. and may undergo minor changes.

# Submission Instructions

## Submission Package

- Please submit the required files only. Please check and submit the correct files. Files cannot be changed after submission.
- Describe provide a brief description any innovations and new insights from your implementation. Name the file as **report.pdf** (max. 2 pages). Also, if you decide to do the assignment in pairs, then your report should **clearly mention the contribution** of each student. Both students are expected to contribute equally.
- Please create your **submission package** as follows. Submit a single zip file named _<A4-EntryNumber1-EntryNumber2>.zip or <A4-EntryNumber>.zip_. Upon unzipping, this should yield a single folder with the same name as the zip file.

## Submission Logistics

- **This assignment is to be done individually or in pairs. The choice is entirely yours.**
- The assignment is to be submitted on Google Classroom. Only **ONE** of the team members needs to submit the zip file.
- **The submission date is 11:59 pm on Sunday, November 1st, 2026. Please submit it on time.** Late submission is not allowed.
- Please strictly **adhere** to the input/output syntax specified in the assignment. Please do not modify files beyond the files you are supposed to modify. Failure to do so would cause exclusion from assessment/reduction.

# Other Guidelines

- **Please only submit work from your own efforts.** Do not look at or refer to code written by anyone else. You may discuss the problem, however, the code implementation must be original. Discussion will not be grounds to justify software plagiarism. Please do not copy existing assignment solutions from the internet, your submission will be compared against them using plagiarism detection software. Your report should only discuss aspects you have implemented. Hallucinating results in the report or the viva will also be considered a violation of the Honor code.
- If a lot of discrepancy is observed between your conceptual understanding and what is implemented. For example, if the student cannot explain their own code or algorithm decisions, it will be assumed that the work has not been done with your own effort. Such a case will merit adjustments with respect to other students who understand and can explain their own work. Note: this will be a decision by the instructor based on evaluation inputs.
- Copying and cheating will result in a penalty of at least -10 (absolute). The department and institute guidelines will apply. More severe penalties such as F-grade will follow.
- Please do not post your solutions publicly as it would be considered as a violation of the honour code.

---

> [!summary]- Report
> **Summary**
>
> - Total: 1
> - Completed: 1
> - Skipped: 0
> - Failed: 0
> - Canceled: 0
>
> **Runs**
>
> 1. **Completed** · How Hackers STEAL ANY ACCOUNT Using This Line Of Code
>    - Run: #1
>    - Language: `bn`
>    - Note: `file:/run/media/rtx/Files/Study/Semester 5/AI for Autonomous Agents/LAB/LABFINAL/assignment/auto assign.md`