<div align="center">
  <h1 style="font-size: 36px;">Localization</h1>
</div>

## 📚 Contents
- [Description](#description)
- [Architecture](#architecture)
- [Interfaces](#interfaces)
- [Custom Messages](#custom-messages)
- [User Stories](#user-stories)
- [Installation](#installation)
- [Usage](#usage)
- [Contributor](#contributor)
- [License](#license)

## 🧠 Description


The Localization node acts as a central processing unit in the system. It takes motion capture data from the input topic `/pose_modelcars`, which includes the position and orientation (pose) of multiple model vehicles. From this data, the node identifies the ego vehicle, the specific car it is tracking and extracts its pose. This pose information is then packaged into a standard odometry message, which includes details about the vehicle's estimated position and orientation. It uses a Linear Kalman Filter to estimate the vehicle’s velocity, acceleration, and yaw rate, providing smooth and accurate state estimates. It also subscribes to `/ackermann_drive_feedback` to obtain wheel-encoder speed. When OptiTrack is temporarily unavailable, the wheel speed is used to maintain a continuous pose estimate.Finally, this odometry data is published to the output topic `/odom`. This output can be used by other components in the system for navigation, path planning, visualization in tools like RViz2 and plotjuggler, or further localization tasks. In short, the node listens to raw pose data, processes it to identify the ego vehicle's position, and publishes it in a format that robots can use for decision-making and control.

### Functionalities:

**Dead Reckoning**

Dead reckoning is used to maintain a continuous pose estimate when absolute position measurements from OptiTrack are temporarily unavailable. The approach starts from the last valid OptiTrack pose and propagates the vehicle’s position forward using wheel encoder speed and the estimated heading. During this phase, the Kalman Filter runs in prediction-only mode and no pose measurements are applied. When OptiTrack data becomes available again, the Kalman Filter smoothly corrects the accumulated drift, ensuring that no large position jumps occur. This allows the localization component to provide uninterrupted and stable pose estimates even in tunnel-like scenarios.

**Algorithm:** Linear Kalman Filter

Linear Kalman Filter design can be found [here.](https://drive.google.com/file/d/1Pu3T4cpSvUEvG32smo1MplPjga-eiZsg/view?usp=drivesdk)

### Feature:

**User can take the shuttle when external positioning system (OptiTrack) is temporarily  unavailable**

The shuttle is designed to remain operational even when external positioning is temporarily unavailable. During such situations, the system automatically switches to dead-reckoning based on wheel odometry and the last known position to estimate the shuttle’s movement, allowing it to continue driving through areas such as tunnels without user intervention. While a small, expected drift may occur over time, motion remains stable and controlled. When external positioning is available, the system uses a linear Kalman filter to continuously correct and stabilize the shuttle’s position, and once external positioning becomes available again after a dropout, the shuttle’s position is seamlessly realigned without noticeable jumps or interruptions, ensuring a smooth and reliable user experience.

![Scenario](assets/Scenario.png)        

![Tunnel](assets/Tunnel.png)

## 🧩 Architecture
```mermaid
graph LR
    subgraph Input topic
        EVSEAL["/pose_modelcars"]:::grayEllipse
        MW["/ackermann_drive_feedback"]:::grayEllipse
    end

    EM["localization_node"]:::cyanEllipse

    EVSEAL --> EM
    MW --> EM
    EM --> DC

    subgraph Output topic
        DC["/odom"]:::grayEllipse
    end

    %% Ellipse shape class
    classDef soft_rectangle stroke:#FFFFFF,rx:20,ry:20;
    classDef component font-weight:bold,stroke-width:2px;

    %% Cyan for localization
    classDef cyanEllipse fill:#00CED1, color:#000000;

    %% Gray for others
    classDef grayEllipse fill:#D3D3D3, color:#000000;

    %% Apply ellipse shape to each node
    class EVSEAL soft_rectangle;
    class MW soft_rectangle;
    class DC soft_rectangle;
    class EM component;
  
```
## 🔌 Interfaces 

### Topics:
| Name                         | IO           | Type                 | Description                                                              |
|------------------------------|----------------------|----------------------|--------------------------------------------------------------------------|
| `/pose_modelcars`        | Input   | [ `mocap4r2_msgs/msg/RigidBodies.msg` ](https://github.com/MOCAP4ROS2-Project/mocap4r2_msgs.git)     | Receives positions and orientations of model cars from a motion capture system.               |
| `/ackermann_drive_feedback`         | Input     | `ackermann_msgs/msg/AckermannDrive.msg`      |  Receives current speed of the vehicle.             |
| `/odom`         | Output     | `nav_msgs/msg/Odometry.msg`      |  Publishes the estimated position, orientation, and velocity of the vehicle.              |


## Custom Messages
There are no custom messages used for this component.

### Interface test process:
Process for testing the above interfaces can be found [here](https://git.hs-coburg.de/pax_auto/localization/src/branch/main/interface_test.md).

### Evaluation:
The localization system was evaluated using three scenario-based tests: traversal through a tunnel without external positioning (OptiTrack) (happy flow), a planned stop and restart inside the tunnel without external positioning (alternate flow), and vehicle start inside a tunnel region without sufficient localization initialization (edge case). In the first two scenarios, localization output remained continuous without pose dropouts, relying on dead-reckoning based on wheel odometry with stable behavior and controlled, expected drift. When external positioning was available, localization utilized a linear Kalman filter to fuse external pose updates with odometry, providing stable and corrected state estimates. In the edge case scenario, where external positioning was unavailable before a valid localization state could be established and dead-reckoning could not be initialized, the system prevented the vehicle from moving forward. Once external positioning became available, localization was initialized and normal localization behavior resumed without discontinuities. All Key Performance Indicators defined in the test strategy were met. 

Test Strategy document can be found [here.](https://drive.google.com/file/d/1v9XIzPNozHYK4WEYhit5cvRkzdPosFxb/view?usp=drivesdk)

## 🎯 User Stories
[US3.1](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764634850061369&cot=14) : GIT repository for localization 

[US3.2](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764634850413043&cot=14) : Interfaces implementation in ROS2 package

[US9.13](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764647081506093&cot=14) : Design of Kalman Filter

[US9.14](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764647081663146&cot=14) : Parameters of Kalman Filter

[US3.15](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764647081807539&cot=14) : Implementation of Kalman Filter

[US3.16](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764647081881146&cot=14) : Evaluation of Kalman Filter

[US3.27](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764649936634782&cot=14) : Hybrid Localization Using Wheel Odometry and OptiTrack

[US3.1 (Feature)](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764658734688349&cot=14) : Continuous Pose Estimation During Temporary OptiTrack Unavailability

[US3.2 (Feature)](https://miro.com/app/board/uXjVI9mh4O0=/?moveToWidget=3458764659023523800&cot=14) : Robust Localization for Stable Position, Velocity, and Acceleration

## 🛠️ Installation
1. Create workspace, src and go to src
```bash
mkdir loc_ws
cd loc_ws
mkdir src
cd src
```
2. Clone component repository
```bash
git clone https://git.hs-coburg.de/pax_auto/localization.git
```
3. Clone mocap4r2_msgs repository
```bash
git clone https://github.com/MOCAP4ROS2-Project/mocap4r2_msgs.git
```
4. Return to workspace and build the package/packages
```bash
cd ..
colcon build
```
5. Source the setup files
```bash
source install/setup.bash
```

## ▶️ Usage
Run the node:
```bash
ros2 run localization localization_node
```

## 🧪 Testing
Component testing (test script and results are stored in test folder)
1. Unit test with coverage,report and html
```bash
python3 -m coverage run --branch --source=localization_node_under_test -m pytest -v src/localization/test/test_localization.py && python3 -m coverage report -m | tee src/localization/test/coverage_report.txt && python3 -m coverage html --directory=src/localization/test/htmlcov
```
2. Pylint with report
```bash
pylint src/localization/localization/localization_node.py --disable=all --reports=y --score=y --output-format=text | tee src/localization/test/pylint_report.txt
```
3. Lizard with report
```bash
lizard src/localization/localization/localization_node.py | tee src/localization/test/lizard_report.txt
```

## 🧑‍💻 Contributor
[Yashashwi R Gowda](https://git.hs-coburg.de/Yashashwi)

## 🔒 License
Licensed under the **Apache 2.0 License**. See [LICENSE](LICENSE) for details.

