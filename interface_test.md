# Procedure to do interface test
1. Follow the installation and usage procedure from component repository to launch the ROS2 package
2. Execute the commands for feeding input in new terminal
    ```bash
    source install/setup.bash
    ros2 topic pub /pose_modelcars mocap4r2_msgs/RigidBodies "{
      header: {
        stamp: {sec: 0, nanosec: 0},
        frame_id: 'map'
      },
      frame_number: 1,
      rigidbodies: [{
        rigid_body_name: '4',
        pose: {
          position: {
            x: 4.778303146362305,
            y: 6.215064525604248,
            z: 0.25612765550613403
          },
          orientation: {
            x: 0.011684007942676544,
            y: -0.006556281354278326,
            z: -0.9998183846473694,
            w: -0.013554668985307217
          }
        },
        markers: []
      }]
      }"
    ```
3. Open RQT in new terminal
    ```bash
    source install/setup.bash
    rqt
    ```
4. Configure RQT
 
    Plugins -> Introspection -> Node Graph
 
    Plugins -> Topics -> Topic Monitor
 
5. Output in rqt should look like this:
   
    ![rqt_M5](assets/rqt_M5.png)

6. Open plotjuggler in new terminal
    ```bash
    source install/setup.bash
    plotjuggler
    ```

7. Output in plotjuggler should look like this:

   - Ideal State
     
    i. Position x,y and orientation

    ![Pose_ideal state](assets/Pose_ideal%20state.png)
    
    ii. Acceleration and twist

    ![twist_ideal state](assets/twist_ideal%20state.png)

    iii. Yaw rate

    ![yaw_rate_ideal state](assets/yaw_rate_ideal%20state.png)

    - Moving State
     
    i. Position x,y and orientation

    ![pose_moving state](assets/pose_moving%20state.png)
    
    ii. Acceleration and twist

    ![twist_moving state](assets/twist_moving%20state.png)

    iii. Yaw rate

    ![yaw_rate_moving state](assets/yaw_rate_moving%20state.png)

