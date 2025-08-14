最多支持四个雷达（包含一个主雷达的融合）
```
catkin_make
source devel/setup.bash
```
不启动rqt_reconfigure
```
roslaunch fusion_pointclouds fusion_pointclouds.launch  
```
启动rqt_reconfigure
```
roslaunch fusion_pointclouds fusion_pointclouds.launch  set_params:=true
```
