import os

import numpy as np
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation


class HandEye:
    """Hand-eye 캘리브레이션 (eye-in-hand: 카메라가 그리퍼에 부착).

    단위 규약:
      - T_gripper2camera.npy: translation [mm]
      - get_current_posx(): (x,y,z)[mm] + (rx,ry,rz)[deg, ZYZ Euler]
      - transform_to_base() 입력 camera_xyz: [mm]
    """

    def __init__(self):
        calib_path = os.path.join(
            get_package_share_directory("ditto_system"), "resource", "T_gripper2camera.npy"
        )
        self.gripper2cam = np.load(calib_path)

    def get_robot_pose_matrix(self, x, y, z, rx, ry, rz):
        R = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x, y, z]
        return T

    def get_base2cam(self, current_posx=None):
        """현재(또는 주어진) 로봇 posx 기준 T_base_camera (4x4, translation mm).

        녹화처럼 로봇이 정지한 상태에서 여러 프레임을 변환할 때는 이 행렬을
        한 번만 얻어서 재사용한다 (매 프레임 로봇 상태를 조회할 필요 없음).
        """
        if current_posx is None:
            from DSR_ROBOT2 import get_current_posx
            current_posx = get_current_posx()[0]
        base2gripper = self.get_robot_pose_matrix(*current_posx)
        return base2gripper @ self.gripper2cam

    def transform_to_base(self, camera_xyz, base2cam=None):
        """카메라 좌표 [mm] -> 베이스 좌표 [mm]. base2cam을 주면 로봇 조회 없이 변환."""
        if base2cam is None:
            base2cam = self.get_base2cam()
        coord = np.append(np.array(camera_xyz), 1)
        robot_xyz = base2cam @ coord
        return robot_xyz[:3]


handeye = HandEye()
