# Visual servoing

Overview of the visual control interface for the EXTENDER project.

Updated on: 10/19/2026

Prerequisites:
* USB or built-in camera (visible with `ls /dev/video`)
* Ubuntu 24.04
* ROS2 Jazzy
* EXTENDER ISIR project packages: 
  * `/tools/extender_msgs`
  * `/tools/apriltag_detector`
  * `bloom` (optional)
* your own package that publishes on the following topics:
  * "visual_servoing: clear" => `/ui/visual_servoing/clear` `Type: std_msgs/msg/String`
  * "visual_servoing: On" => `/ui/visual_servoing/on` `Type: std_msgs/msg/Bool`
  * "visual_servoing: save" => `/ui/visual_servoing/save`  `Type: std_msgs/msg/String`

<img src="doc/illustration.png" alt="illustration" width="800"/>

Packages :
* `apriltag`  used (v3) : https://github.com/AprilRobotics/apriltag

  | Package | Version | Rôle |
  | :---: | :---: | :---: |
  | ros-jazzy-apriltag | 3.4.5	| AprilTag Library |
  | ros-jazzy-apriltag-ros | 3.4.0	| Wrapper ROS 2 |
  | ros-jazzy-apriltag-msgs	| 2.0.2	| Definitions of ROS 2 Messages |

  *Compared to previous versions, Apriltag3 offers faster detection and greater robustness, while reducing false positives.*

## Install
As part of the Extender project at ISIR, all the necessary packages are installed via “extender_workspace”. However, if this is not the case or if you want to use "visual_servoing" for our own project, here are the links to download and clone all necessary packages :

[visual_servoing](https://github.com/ISIR-EXTENDER/input_interfaces) package: <https://github.com/ISIR-EXTENDER/input_interfaces.git>

[“apriltag_detector”](https://github.com/ISIR-EXTENDER/tools/tree/main/apriltag_detector) and [“extender_msgs”](https://github.com/ISIR-EXTENDER/tools/tree/main/extender_msgs) packages: <https://github.com/ISIR-EXTENDER/tools.git>

*Optional :*

[bloom](https://github.com/ISIR-EXTENDER/bloom) package: <https://github.com/ISIR-EXTENDER/bloom.git>

Command lines : 
```bash
cd ~/workspace_ws/src/
git clone https://github.com/ISIR-EXTENDER/input_interfaces
git clone https://github.com/ISIR-EXTENDER/tools.git
```
*Optional :*
```bash
git clone https://github.com/ISIR-EXTENDER/bloom.git
```
Rebuild your ros2 workspace:
```bash
cd ~/workspace_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select apriltag_detector extender_msgs visual_servoing hand_eye_calibration
```
You should now have this architecture :
```bash
# HOST ~
# your_workspace/
# ├── some other folders
# └── src
#     ├── input_interfaces
#         └── visual_servoing
#     └── tools
#         ├── extender_msgs
#         └── apriltag_detector
```
## Architecture

<img src="doc/architecture.png" alt="architecture" width="1000"/>

*Caption:*
* "hand_eye_calibration" = package used to estimate the camera transformation relative to the gripper frame

* “usb_cam” = a node that returns the camera flow from a USB camera via two topics (‘camera_info’ and “image_raw”)
`ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0`

* “kinova_vision” = a node that returns the camera flow from a USB camera via two topics (‘camera_info’ and “image_raw”)
`ros2 launch kinova_vision kinova_vision.launch.py`

* "cartesian_manager" = your controller node; it returns the transformation tree (TF), including the end-effector frame in the robot’s base

* "/input_interface/bloom" = web interface used here to publish on three topics, represented as buttons. You can use your own package to publish to these same three topics.

## Configuration
The configuration phase allows you to specify all the information the robot needs to perform the desired visual servoing action. This includes:

* in “apriltag_detector”:
  * the size of the AprilTag
  * the number of the camera being used
  * the type of video flow being used (open_cv, usb_cam, kinova_vision)
* in “visual_servoing”:
  * the type of camera used (camera_usb, camera_kinova)
  * the type of robot used (kinova, explorer)
  * the transformation between the gripper frame and the camera frame system
  * the storage of the position(s) of the AprilTag relative to the manipulated object
* the servo position(s) that the robot must achieve relative to the tagged object.

### a/ Configuring the device (one-time setup)
First, you can specify the type of camera and robot being used. 
This allows you to select the correct “YAML” file for the transformation between the robot's gripper and the camera.

Configuration files are named as follows: 
`handeye_tf_<robot_type>_<camera_type>.yaml`

Here are some examples of filenames that include the camera type and robot type in their titles :
* `handeye_tf_explorer_camera_usb.yaml`
* `handeye_tf_kinova_camera_kinova.yaml`
* `handeye_tf_kinova_camera_usb.yaml`

So, to get the correct configuration file, we need to specify the camera type and robot type in the `visual_servoing` package :
`~/workspace_ws/src/input_interfaces/visual_servoing/config/visual_servoing.yaml`
```yaml
visual_servoing:
  ros__parameters:
    camera_type: <to_complet>
    robot_type: <to_complet>
```
Here are a few examples of camera types that could be specified :
| USB camera | Kinova camera | Realsense D435i | OAK-D |
| :---: | :---: | :---: | :---: |
| <img src="doc/logitech_c920_hd.png" alt="logitech_c920_hd" width="200"/> | <img src="doc/kinova_vision.png" alt="camera_kinova" width="200"/> | <img src="doc/realsense_d435i.png" alt="realsense_d435i" width="200"/> | <img src="doc/oak_d.png" alt="oak_d" width="200"/> |
| `camera_type: "camera_usb"` | `camera_type: "camera_kinova"` | `camera_type: "camera_realsense_d435i"` | `camera_type: "camera_oak_d"` |

Here are a few examples of robots types that could be specified :
| Kinova gen3 7dof | Explorer |
| :---: | :---: |
| <img src="doc/kinova_gen3.png" alt="kinova_gen3" width="200"/> | <img src="doc/explorer.png" alt="explorer" width="200"/> |
| `robot_type: “kinova”` | `robot_type: “explorer”` |

This time in `tools/apriltag_detector` package, you must also specify the type of video flow to be processed:

`~/workspace_ws/src/tools/apriltag_detector/config/tags_params.yaml`
```yaml
apriltag_detector:
   ros__parameters:
      video_flow_by: <to_complet>
      camera_id: <to_complet>
```

| USB camera ROS node | Kinova Vision ROS node | Open CV |
| :---: | :---: | :---: |
| <img src="doc/logitech_c920_hd.png" alt="logitech_c920_hd" width="200"/> | <img src="doc/kinova_vision.png" alt="kinova_vision" width="200"/> | <img src="doc/logitech_c920_hd.png" alt="logitech_c920_hd" width="200"/> |
| `video_flow_by: “usb_cam”` | `video_flow_by: "kinova_vision"` | `video_flow_by: "open_cv"` |

Here, you have two options:
* via a ROS node :

  In this case, launch the node in a terminal that publishes the `“/camera_info”` and `“/info_raw”` topics from our camera.
  For example:
    * for `video_flow_by: “kinova_vision”`:
      ```bash
      ros2 launch kinova_vision kinova_vision.launch.py
      ```
    * for `video_flow_by: “usb_cam”`:
      ```bash
      ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0
      ```
  The `“/camera_info”` and `“/info_raw”` topics currently in use are as follows:
  ```yaml
  apriltag_detector:
     ros__parameters:
        …
        topic_kinova_vision_camera_info: “/camera/color/camera_info”
        topic_kinova_vision_image_raw: “/camera/color/image_raw”
        topic_usb_cam_camera_info: “/camera_info”
        topic_usb_cam_image_raw: “/image_raw”
  ```
  With “usb_cam,” you’ll also need to generate a calibration file for the camera you’re using.
  Check to see if you already have a calibration file for your camera in `/home/<user_name>/.ros/camera_info`. If there isn't one, or if it corresponds to a different camera, you'll need to calibrate your camera.
  
  To do this, you'll need to print the checkerboard pattern found in the `src/input_interfaces/visual_servoing/doc/checkerboard_camera_calibration.pdf` folder.
  
  Here is the calibration procedure: 
    1. Install `camera_calibration` : 
          ```bash
          sudo apt install ros-jazzy-camera-calibration
          ```
    2. If you haven't already, open a terminal and enter “usb_cam” followed by the camera number `/dev/video*` that you're using:
          ```bash
          ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video2
          ```
          You can list all available video devices using the `ls /dev/video*` command.
    3. In a second terminal, run the calibration tool :
          ```bash
          ros2 run camera_calibration cameracalibrator \
          --size 7x11 \
          --square 0.020 \
          --camera_name default_cam \
          --ros-args \
          -r image:=/image_raw \
          -r camera/set_camera_info:=/usb_cam/set_camera_info
          ```
    4. Use the checkerboard pattern you printed earlier, you should see multicolored lines appear in the camera's view on the screen.
    <img src="doc/camera_calibration.png" alt="camera_calibration" width="600"/>

        Move the checkerboard into the camera's range so that the four gauges “X,” “Y,” “Size,” and “Skew” are all filled with green. Once you've done that, click “CALIBRATE,” “SAVE,” and then “COMMIT.”
    5. Check that `/camera_info` returns non-zero values (it’s normal for there to be zeros in some places, but there shouldn’t be zeros everywhere): 
        ```bash
        ros2 topic echo /camera_info --once
        ```

* via Open CV `video_flow_by: “open_cv”` :

  In this case, you must specify the number of the camera you are using in the `apriltag_detector` configuration file.
  To view the available video flow, run the following command in a terminal:
  ```bash
  ~$ ls /dev/video*
  ```
  You should see an output similar to the line below:
  ```bash
  /dev/video0  /dev/video1
  ```

  If you have multiple cameras connected to your system, repeat the process after unplugging the camera you want to use for Apriltag detection.
  This will help you identify the `/dev/video` ID used by the camera.
  It’s possible that two `/dev/video` entries are used by the same camera. In this case, test one and then the other if you encounter an error reading the camera flow when launching apriltag_detector.

  Once you’ve identified the camera flow used by your camera, enter the flow number in the `apriltag_detector` configuration file:
  `~/workspace_ws/src/tools/apriltag_detector/config/tags_params.yaml`

  Here's an example :
  
  ```yaml
  apriltag_detector:
     ros__parameters:
        video_flow_by: “open_cv”
        camera_id: 0  // For this example, if the flow comes from /dev/video0, enter “0”
  ```
### b/ Calculation of the transformation between the gripper's frame and the robot's camera frame (one-time calibration)

A calibration package named `hand_eye_calibration` (store in `/tools/ros_handeye_calibration`) allows you to enter the information needed to perform the transformation between the camera frame and the robot gripper’s frame.

This package uses the TF tree to estimate the transform from the camera frame in the gripper frame. To do this, it needs to know the names of the frames used in the transform tree:

* the camera frame (`"camera_link"`)
* the robot base frame (`"base_link"`)
* the robot gripper frame (`"end_effector_link"` or `"tool0"`)
* the camera location (`"eye-in-hand"`)

You also need to specify the ID (ex:`"tag_0"`) of the tag you will be using for the operation.

You must also specify the tag ID and size in `~/workspace_ws/src/tools/apriltag_detector/config/tags_params.yaml`.
For example, for a tag with ID “0” and a size of “0.075” meters:
  ```yaml
  apriltag_detector:
    ros__parameters:
      tag_sizes:
        “0”: 0.075
  ```

To define this information, configure the execution file specific to the robot/camera pair you are using:
* File location :
`~/workspace_ws/src/ros2_handeye_calibration/launch/calibration_<robot_name>_<camera_name>.launch.py`
* Example of settings :
  ```python
  tracking_base_frame = DeclareLaunchArgument('tracking_base_frame', default_value="camera_link", description="e.g. camera frame")
  tracking_marker_frame = DeclareLaunchArgument('tracking_marker_frame', default_value="tag_0")
  robot_base_frame = DeclareLaunchArgument('robot_base_frame', default_value="base_link")
  robot_effector_frame = DeclareLaunchArgument('robot_effector_frame', default_value="tool0")
  calibration_type = DeclareLaunchArgument('calibration_type', default_value="eye-in-hand", description="Options are eye-in-hand or eye-on-base")
  ```

Calibration is now ready to begin with package `hand_eye_calibration`:
1. Securely mount the camera on the robot’s gripper.
2. Print an AprilTag with an ID that matches the tag number specified in the `launch` file mentioned earlier, and with a size correctly configured in `apriltag_detector/config/tag_parameters` (recommended minimum size: 50mm × 50mm)
3. Attach the marker to a stationary surface within the camera’s field of view.
4. Launch yout robot controller and `apriltag_detector` nodes:

    *Terminal #1:*
    ```bash
    ros2 launch <your_controller_package> <your_launch>
    ```

    Verify that the robot publishes the transformation between its base and its gripper in TF.

    *Terminal #2:*
    ```bash
    ros2 launch apriltag_detector apriltag_detector.launch.py
    ```

    Verify that the AprilTag detector publishes the transformation between the camera and the marker.

    *To show camera feedback,*

    *Terminal #3:*
    ```bash
    ros2 run image_view image_view image:=/apriltag_detector/color/image_raw
    ```
    *Modify `image:=/` based on the node you used to publish `image_raw`.*

5. Launch the “hand_eye_calibration” package:

    *Terminal #4:*
      ```bash
      ros2 launch hand_eye_calibration calibration_<robot_name>_<camera_name>.launch.py
      ```
    There are a few examples of launch files available, depending on the robot and camera you're using :
    * `calibration_explorer_camera_usb.launch.py`
    * `calibration_kinova_camera_kinova.launch.py`
    
6. Collect measurements to perform the sampling:

    *Terminal #5:*
      ```bash
      ros2 service call /hand_eye_calibration/capture_point std_srvs/srv/Trigger {}
      ```

    Then reposition the robot while keeping the tag within the camera’s field of view to perform a new recording.
    Tips:
    a. The robot must be completely stationary when the measurement is taken.
    b. Aim for a variety of measurements where the robot’s position and orientation change significantly.
    c. Take measurements with the camera positioned fairly far from the tag.
    d. Record at least 3 samples to perform the estimation.It is recommended that you make 15 of them.

7. Get the values of the estimated transformation in the terminal:
`[hand_eye_calibration]: transform: tx, ty, tz, qx, qy, qz, qw: [-0.0321, 0.0260, 0.0786, 0.6105, -0.5911, 0.3772, -0.3683]`

    Place the values in a “.yaml” file dedicated to this robot/camera pair in the “visual_servoing” config folder:
    `~/workspace_ws/src/input_interfaces/visual_servoing/config/handeye_tf_<robot_type>_<camera_type>.yaml`

    Contents of the configuration file:
    ```yaml
    %YAML:1.0
    ee_frame: tool0         // “tool0” for Explorer, or “end_effector_link” for Kinova Gen3
    camera_frame: camera_link
    tx: -0.0321
    ty: 0.000
    tz: 0.0786
    qx: 0.6105
    qy: -0.5911
    qz: 0.3772
    ```
    Be sure to enter the same `robot_type` and `camera_type` values as those previously specified in the `visual_servoing` configuration file so that they are properly taken into account.


### c/ Configuring the apriltags used (must be done for each new task)
There are some type of Apriltag as depend of the surface to which it will be attached (flat surface, cylindrical surface).

| Family | Characteristic |
| :---: | :---: |
| tag36h11 | Classic family, widely used in robotics |
| tagStandard41h12 | New structure with higher information density |
| tagStandard52h13 | High identification capacity |
| tagCircle21h7 | Circular markers |
| tagCircle49h12 | More complex circular markers |

*In fact, the "tag36h11" is the most common family used in robotics, and "tagStandard41h12" family is the one that developers recommend for new projects.*

For now, `apriltag_detector` take in charge only `tag36h11` familly.

You can find few examples in the `/input_interfaces/visual_servoing/doc/tag_examples.pdf` file.
And you can find some others here : https://github.com/AprilRobotics/apriltag-imgs.git

The effectiveness of the tracking depends on the position and size of the Apriltag in the camera's return image:
* the larger and more centered the Apriltag is in the image
* the more successful the detection will be.

Here are two examples: one with a small tag that is poorly positioned within the camera’s field of view, and the other with a tag that is well-positioned, large, and centered within the camera’s field of view.

<img src="doc/incorrect_placement_of_the_tag_within_the_image.png" alt="incorrect_placement_of_the_tag_within_the_image" width="600"/>
<img src="doc/incorrect_placement_of_the_tag_within_the_image_external_view.png" alt="incorrect_placement_of_the_tag_within_the_image_external_view" width="600"/>
<div align="center">

*figure : incorrect placement of the tag*

</div>
<img src="doc/correct_placement_of_the_tag_within_the_image.png" alt="correct_placement_of_the_tag_within_the_image" width="600"/>
<img src="doc/correct_placement_of_the_tag_within_the_image_external_view.png" alt="correct_placement_of_the_tag_within_the_image_external_view" width="600"/>
<div align="center">

  *figure : correct placement of the tag*

</div>

*Remember :*
You can display the camera feedback with "image_view".
* If you use `video_flow_by = "usb_cam"` option, start your video flow node feedback and then the following line : 
  ```bash
  ros2 run image_view image_view image:=/color/image_raw
  ```
* If you use `video_flow_by = "open_cv"` option, start :

  *Terminal #2 :*
  ```bash
    ros2 launch apriltag_detector apriltag_detector.launch.py
  ```
      
  *Terminal #6 :*
  ```bash
    ros2 run image_view image_view image:=/apriltag_detector/color/image_raw
  ```

To determine the size and location of the appropriate Apriltag for your scenario, place the robot’s gripper in its grasping/inspection position with the object to be tagged.


Using the Apriltags you have, choose:
* a location where the camera can see it
* a tag size that fills a large portion of the camera’s field of view
* with an ID that is different from those used in other scenarios you may have used in the past

Once selected, attach the tag to the designated location.
Make a note of the tag’s ID.

Now, you can specify the size of the tag used in the configuration file:

`~/workspace_ws/src/tools/apriltag_detector/config/tags_params.yaml`

For example, for a tag with ID “1” and a size of “0.020” meters:
```yaml
apriltag_detector:
  ros__parameters:
    tag_sizes:
      “1”: 0.020
```

### d/ Recording positions and execution (to be done for each new task)

Once you have selected and set the apriltag you want to use for your scenario, you can follow the procedure to teach the robot position(s) to move, based on the position of the object it will interact with.

For example, here we will set up a scenario for picking up a tool holder.

We’re ready to start recording.
The sequence will be recorded in reverse, meaning we’ll start at the final position and move further and further away from the object until we reach the robot’s starting position before it interacts with the object


1. First, start `visual_servoing`, `apriltag_detector` and your "ros node" for camera flow data, if you're using one : 
    ```bash
    ros2 launch apriltag_detector apriltag_detector.launch.py
    ros2 launch visual_servoing visual_servoing.launch.py
    ```

    * *optional 1 for `kinova_vision`:*
      ```bash
      ros2 launch kinova_vision kinova_vision.launch.py
      ```
    
    * *optional 2 for `usb_cam` :*
      ```bash
      ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0
      ```

    And to see camera flow :
      ```bash
      ros2 run image_view image_view image:=/apriltag_detector/color/image_raw
      ```

    Change the name of the `image:=/` topic to the one you use.

2. Position the robot’s gripper so that it is ready to interact with the object in question. Here, we’re gripping the tool holder.

   If the previous step was performed correctly, the tag should be visible in the camera’s field of view and in close-up.

    <img src="doc/recording_positions_interface_&_camera_view_1.png" alt="recording_positions_interface_&_camera_view_1" width="600"/>
    <img src="doc/recording_positions_1.png" alt="recording_positions_1" width="600"/>

   To ensure that no previous positions have been saved with this tag ID, press the “visual_servoing: clear” button once.

    <img src="doc/clear_button.png" alt="clear_button" width="600"/>

3. On the web interface or in your own device, capture the image read by the camera using the “visual_servoing: save” button.

    <img src="doc/save_button.png" alt="save_button" width="600"/>

4. Move the gripper slightly away from the tool holder/object, make sure the tag is fully visible in the image, and then save this new image using the “visual_servoing: save” button.

    <img src="doc/recording_positions_interface_&_camera_view_2.png" alt="recording_positions_interface_&_camera_view_2" width="600"/>
    <img src="doc/recording_positions_2.png" alt="recording_positions_2" width="600"/>

5. If necessary, move the gripper away from the tool holder/object a second time to create a new intermediate position.

    <img src="doc/recording_positions_interface_&_camera_view_3.png" alt="recording_positions_interface_&_camera_view_3" width="600"/>
    <img src="doc/recording_positions_3.png" alt="recording_positions_3" width="600"/>

6. That’s it—you’ve now learned the entire approach sequence for the robot to grasp the tool holder/object equipped with the Apriltag. To verify, run the sequence with “visual_servoing: On” (true). The robot will perform the learned sequence and remain in servo mode at the last position in the list.

    <img src="doc/animation.gif" alt="animation.gif" width="600"/>

7. Once the final position is reached and/or if you wish to stop servo mode, click “visual_servoing: On” again (false).

## Summary
### Configure :
To configure the settings, you need to fill in the following settings :

`src/visual_servoing/config/visual_servoing.yaml` :
```yaml
visual_servoing:
  ros__parameters:
    camera_type: “<to_complet>”           // “camera_usb” or “camera_kinova” or “camera_oak”
    robot_type: “<to_complet>”            // “kinova” or “explorer”
```

`src/tools/apriltag_detector/config/tags_params.yaml` :
```yaml
apriltag_detector:
  ros__parameters:
    camera_id: <to_complet>               // use “ls /dev/video*” to identify the source of the video flow
    video_flow_by: <to_complet>           // “open_cv” or “usb_cam” or “kinova_vision”
    tag_sizes:
      “<your_tag_id>”: <size_of_tag_id>   // Enter the numbers of the tags used and their size in meters
```

`src/visual_servoing/config/handeye_tf_<robot_type>_<camera_type>.yaml` :
```yaml
%YAML:1.0
---
ee_frame: <to_complet>                    // “tool0” for Explorer, or “end_effector_link” for Kinova Gen3
camera_frame: camera_link

tx: <to_complet>                          // to be completed based on “hand_eye_calibration” estimation
ty: <to_complet>                          // to be completed based on “hand_eye_calibration” estimation
tz: <to_complet>                          // to be completed based on “hand_eye_calibration” estimation

qx: <to_complet>                          // to be completed based on “hand_eye_calibration” estimation
qy: <to_complet>                          // to be completed based on “hand_eye_calibration” estimation
qz: <to_complet>                          // to be completed based on “hand_eye_calibration” estimation
qw: <to_complet>                          // to be completed based on “hand_eye_calibration” estimation
```
### Quickstart :
  ```bash
    ros2 launch apriltag_detector apriltag_detector.launch.py
    ros2 launch visual_servoing visual_servoing.launch.py
  ```

  * *optional 1 for `kinova_vision`:*
    ```bash
      ros2 launch kinova_vision kinova_vision.launch.py
    ```
    
  * *optional 2 for `usb_cam` :*
    ```bash
      ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0
    ```
  
And to see camera flow :
  ```bash
    ros2 run image_view image_view image:=/apriltag_detector/color/image_raw
  ```
  Change the name of the `image:=/` topic to the one you use.

Also, start your own package that publishes on the following topics:
  * "visual_servoing: clear" => `/ui/visual_servoing/clear` `Type: std_msgs/msg/String`
  * "visual_servoing: On" => `/ui/visual_servoing/on` `Type: std_msgs/msg/Bool` (`true`=ON et `false`=OFF)
  * "visual_servoing: save" => `/ui/visual_servoing/save`  `Type: std_msgs/msg/String`


The output topic from the package that returns the robot gripper's velocities in the robot database :

  * Name: `/visual_servoing_cartesian_command`
  * Type: `geometry_msgs/msg/TwistStamped`
