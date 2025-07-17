<div align="center">
  <h1 style="font-size: 36px;">Localization</h1>
</div>

## 📚 Contents
- [Description](#description)
- [Architecture](#architecture)
- [Node Details](#node-details)
- [Custom Messages](#custom-messages)
- [User Stories & Acceptance Criteria](#user-stories--acceptance-criteria)
- [Installation](#installation)
- [Usage](#usage)
- [License](#license)

## 🧠 Description


The Localization node acts as a central processing unit in the system. It takes motion capture data from the input topic `/pose_modelcars`, which includes the position and orientation (pose) of multiple model vehicles. From this data, the node identifies the ego vehicle — the specific car it is tracking and extracts its pose. This pose information is then packaged into a standard odometry message, which includes details about the vehicle's estimated position and orientation in space. Finally, this odometry data is published to the output topic `/odom`. This output can be used by other components in the system for navigation, path planning, visualization in tools like RViz2, or further localization tasks. In short, the node listens to raw pose data, processes it to identify the ego car's position, and publishes it in a format that robots can use for decision-making and control.




## 🧩 Architecture
```mermaid
graph LR
    subgraph Input topic
        EVSEAL["/pose_modelcars"]:::grayEllipse
    end

    EM["Localization"]:::cyanEllipse

    EVSEAL --> EM
    EM --> DC

    subgraph Output topic
        DC["/odom"]:::grayEllipse
    end

    %% Ellipse shape class
    classDef soft_rectangle stroke:#FFFFFF,rx:20,ry:20;
    classDef component font-weight:bold,stroke-width:2px;

    %% Cyan for path planner
    classDef cyanEllipse fill:#00CED1, color:#000000;

    %% Gray for others
    classDef grayEllipse fill:#D3D3D3, color:#000000;

    %% Apply ellipse shape to each node
    class EVSEAL soft_rectangle;
    class DC soft_rectangle;
    class EM component;
  
```
## 🔌 Interfaces 

### Topics:
| Name                         | IO           | Type                 | Description                                                              |
|------------------------------|----------------------|----------------------|--------------------------------------------------------------------------|
| `/pose_modelcars`        | Input   | `mocap_msgs/RigidBodies.msg`      | Receives positions and orientations of model cars from a motion capture system.               |
| `/odom`         | Output     | `nav_msgs/Odometry.msg`      |  Publishes the estimated position, orientation, and velocity of the vehicle.              |


## Custom Messages
There are no custom messages used for this component.

### Interface test process:
Write steps to test the interface

## 🎯 User Stories & Acceptance Criteria
### Heading
**User Story 1.x**  
As a localization module, I want to subscribe to pose data (position and orientation) from the domain bridge's `/pose_modelcars`, so that I can compute the ego vehicle’s linear and angular velocity and publish the full state to `/odom` for accurate motion tracking and informed navigation by the path planner.
 
**Acceptance Criteria**  
- **1.x.1** The node shall subscribe to the `/pose_modelcars` (via the domain bridge) to receive motion capture data of the car.
- **1.x.2**  The node shall correctly extract the ego vehicle’s position and orientation from the incoming `mocap_msgs::msg::RigidBodies` messages.  
- **1.x.3** The node shall calculate the ego vehicle’s linear and angular velocity using sequential pose updates.
- **1.x.4** The node shall publish the complete state—position, orientation, linear velocity, and angular velocity on `/odom` topic using the `nav_msgs::msg::Odometry` message type.
- **1.x.5** The published `/odom` messages shall be compatible with the path planner and `rqt`.



## 🛠️ Installation
```bash
git clone https://git.hs-coburg.de/pax_auto/localization.git
```

## ▶️ Usage
Run the node:
```bash
ros2 run localization localization_node
```

## 🧑‍💻 Contributor
[Yashashwi R Gowda](https://git.hs-coburg.de/Yashashwi)

## 🔒 License
Licensed under the **Apache 2.0 License**. See [LICENSE](LICENSE) for details.

