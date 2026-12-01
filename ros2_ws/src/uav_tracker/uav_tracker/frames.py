"""Frame conversions. World/Gazebo/ROS poses are ENU (x east, y north, z up).
PX4 local position is NED (x north, y east, z DOWN). Mixing them up is the classic bug."""


def enu_to_ned(x_e, y_n, z_u):
    return (y_n, x_e, -z_u)


def ned_to_enu(n, e, d):
    return (e, n, -d)
