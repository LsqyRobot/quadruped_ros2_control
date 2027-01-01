# Snapshot on the simulator clock, SI units. Wheels FL, FR, RL, RR.
float64 sim_time
string phase
float64[6] base_xyz_rpy
float64 base_speed
float64[4] wheel_position
float64[4] wheel_command
# arm_yaw, shoulder, elbow, wrist_pitch, wrist_yaw, wrist_roll
float64[6] arm_position
float64[6] arm_command
# hip, thigh, calf per leg, for the live view only
float64[] stance_position
float64 door_angle
float64 handle_angle
float64 contact_force
float64 collision_force
