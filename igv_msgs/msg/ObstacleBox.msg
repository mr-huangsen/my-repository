# 稳定标识：Gazebo 模型::链接::碰撞体。
string id
# 包围盒中心位姿，相对于 ObstacleBoxArray.header.frame_id。
geometry_msgs/Pose pose
# 完整长、宽、高（米），沿包围盒自身的 X、Y、Z 轴，不是半边长。
geometry_msgs/Vector3 size
