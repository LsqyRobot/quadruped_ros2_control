# Unified control input for all controllers: timestamp + FSM command + body-frame twist.
#
# header.stamp  : command timestamp (set by every publisher)
# header.frame_id: "base" (robot body frame)
# command       : FSM command number (controller-specific semantics, see commands/README.md)
# twist         : standard body-frame command (ROS REP-103: x forward, y left, z up)
#                 linear.x  = vx  前后，+ 前进 / - 后退                 [m/s]
#                 linear.y  = vy  左右，+ 左 / - 右                     [m/s]
#                 linear.z  = vz  高度/垂直（guide debug / OCS2；RL 忽略） [m/s]
#                 angular.x = roll 目标/角速度（仅 guide FreeStand debug） [rad]
#                 angular.y = pitch 目标/角速度（仅 guide FreeStand debug）[rad]
#                 angular.z = rz  旋转，+ 逆时针（左转）/ - 顺时针（右转） [rad/s]
std_msgs/Header header
uint8 command
geometry_msgs/Twist twist
