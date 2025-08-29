# 自动回充

***根据充电桩发射的红外信息来对准充电桩进行充电操作，完成自动回充功能***

回充功能是基于ros2 action server and client来写的

## 算法模块包中包含 1）激光雷达检测充电桩结构位置算法 2）激光雷达检测墙壁算法
**这两种算法在使用红外对准之后弃用**
- 启动激光雷达检测充电桩结构位置算法，主要代码参考lidar_align.cpp
```
ros2 launch auto_dock lidar_align.launch.py
```
启动之后充电桩结构的位姿信息发送到topic /relative_dock_pose

- 启动激光雷达检测墙壁算法, 主要代码参考wall_detection.cpp
```
ros2 launch auto_dock wall_detection.launch.py
```
启动之后墙壁的位姿信息发送到topic /relative_wall_pose


## 近距离精确对接： 充电桩红外发射，底盘接收红外进行充电桩对接
### 硬件准备
充电桩发射编码了3三种信号的红外，将充电桩前方区域分为了左 中 有三个区域。
机器人本体的尾部的左中右侧安装了3个红外接收器，解码接收到的信号，接收器放在经过设计的结构中，使得接收具有一定的角度范围。

### 软件算法
代码逻辑参考：src/auto_dock_server.cpp --> src/dock_driver.cpp --> src/dock_driver_states.cpp
- 需要的条件： topic /odom与/dock_ir与/battery需要同时有数据，该数据来自于base_driver节点，
/odom用来判断行走距离以及旋转角度，/dock_ir用来接收充电桩发射的红外信息，/battery用来判断是否充上电
代码逻辑参考src/auto_dock_server.cpp中的
```bashrc
    void syncCallback(nav_msgs::msg::Odometry::SharedPtr odom, const robot_interfaces::msg::DockInfraRed::ConstSharedPtr dock_ir)
    {
    ........
    }
```

- src/dock_driver_states.cpp代码中主要看带‘_ir’的方法，**后续开发主要调节这些方法中的逻辑及参数**
```bashrc
    void scan_ir();  #原地旋转底盘一周(一般稍大于360°)，扫描充电桩发出的红外信号, 收集当前机器人位置的红外接收信息，判断当前机器人在充电桩的左侧、右侧、或者正中间。
    void find_ir();  #根据机器人在充电桩的方位找到相应的红外信号，将机器人尾部对准充电桩的中间方向
    void get_ir();   #机器人对着充电桩中间位置后退，直到相应的接收端接收到充电桩中间信号停止
    void get_ir_return(); #当机器人后退到一定距离仍然没有找到想要的信号，则机器人前进返回
    void scan_to_align_ir(); #此时机器人已经位于充电桩中间，原地旋转扫描红外信号，使得尾部正对着充电桩
    void aligned_ir(); #该状态暂时未做处理，进入该状态之后直接进入了DOCKING_IR状态
    void docking_ir(); #机器人尾部对准充电桩后退，直到检测到电池信息是充电状态
    void docking_ir_left(); #微调
    void docking_ir_right(); #微调
    void docking_ir_forward(); #微调
    void docked_in_ir(); #对接充电桩完成
```
分为以下几个阶段：（来自dock_driver.cpp），各个阶段与上面的方法一一对应，表示在回充操作时，当前阶段对应着相应的处理方法
比如当前状态是GET_IR，则对应的处理方法是get_ir()
```bashrc
    ROBOT_STATE_STR[14] = "SCAN_IR";
    ROBOT_STATE_STR[15] = "FIND_IR";
    ROBOT_STATE_STR[16] = "GET_IR";
    ROBOT_STATE_STR[17] = "GET_IR_RETURN";
    ROBOT_STATE_STR[18] = "SCAN_TO_ALIGN_IR";
    ROBOT_STATE_STR[19] = "ALIGNED_IR";
    ROBOT_STATE_STR[20] = "DOCKING_IR";
    ROBOT_STATE_STR[21] = "DOCKING_IR_RIGHT",
    ROBOT_STATE_STR[22] = "DOCKING_IR_LEFT",
    ROBOT_STATE_STR[23] = "DOCKING_IR_FORWARD", 
    ROBOT_STATE_STR[24] = "DOCKED_IN_IR";
```

- 1.启动回充server端

```bashrc
ros2 launch auto_dock auto_dock_action.launch.py
```

- 2.启动回充client端, 激活action server端执行回充操作
```bashrc
ros2 run auto_dock dock_action_client
```

## 远距离导航到充电桩附近
```bashrc
ros2 launch auto_dock remote_auto_dock.launch.py
```