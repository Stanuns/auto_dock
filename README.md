# 自动回充

根据充电桩发射的红外信息进行对准充电桩进行充电操作，完成自动回充功能

回充功能是基于ros2 action server and client来写的

启动功能：
1.启动回充服务端

```bashrc
ros2 launch auto_dock auto_dock_action.launch.py
ros2 launch auto_dock auto_dock_server_whole.launch.py
```

2.