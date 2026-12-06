# 制御アーキテクチャ
```mermaid
graph TD

subgraph hardware
micro_controller <==> |CAN| RoboMasterC610
micro_controller <==> |CAN| MotorDriver
RoboMasterC610 <==> M2006P36
end

subgraph software
device_communicator/web_ui_connector ==> tria_auto_core
device_communicator/ccb_communicator <==>|UDP| micro_controller
wheel_controller ==> device_communicator/ccb_communicator
machine_controller ==> device_communicator/ccb_communicator
tria_auto_core ==> wheel_controller
tria_auto_core ==> machine_controller
end
```

# tria_auto_core
```mermaid
graph TD

TaskManager ==> |ROS2Action/Goal|WheelPlanner
TaskManager ==> |ROS2Action/Goal|MachinePlanner

WheelPlanner ==>|ROS2Action/Result|TaskManager 
MachinePlanner ==>|ROS2Action/Result|TaskManager 

```