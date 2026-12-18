"""Where the sensors of the Husky A200 are, for tools and recordings without TF (no ROS; Python 3.8+). The nodes take them
from TF / their parameters. URDF of 2026-12-16 (test_utils urdf/README.md): recordings before that date carry other ones."""
import numpy as np

from .geometry import inv, pose_matrix

BASE_SENSOR = [0.0062, 0.0, 0.77, 0.0026, -0.005506, -0.003302, 0.999976]     # os_sensor in base_link: x y z qx qy qz qw
IMU_SENSOR = [-0.006253, 0.011775, -0.007645, 0.0, 0.0, 0.0, 1.0]             # os_sensor in os_imu, the body of FAST-LIO
ANTENNA_IN_BASE = [0.36487, 0.0, 0.29639]                                     # GNSS antenna in base_link

T_BASE_SENSOR = pose_matrix(np.array(BASE_SENSOR[:3]), np.array(BASE_SENSOR[3:]))
T_IMU_SENSOR = pose_matrix(np.array(IMU_SENSOR[:3]), np.array(IMU_SENSOR[3:]))
T_BASE_IMU = T_BASE_SENSOR @ inv(T_IMU_SENSOR)
