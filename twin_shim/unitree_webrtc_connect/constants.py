"""
Constants copied from the real unitree_webrtc_connect (legion1581/unitree_webrtc_connect,
unitree_webrtc_connect/constants.py) so scripts that import them keep working under the twin.

Author: Emma L. D. Lieker, 2026-12-02, Version 1.0.0
"""
RTC_TOPIC = {
    "LOW_STATE": "rt/lf/lowstate",
    "MULTIPLE_STATE": "rt/multiplestate",
    "FRONT_PHOTO_REQ": "rt/api/videohub/request",
    "ULIDAR_SWITCH": "rt/utlidar/switch",
    "ULIDAR": "rt/utlidar/voxel_map",
    "ULIDAR_ARRAY": "rt/utlidar/voxel_map_compressed",
    "ULIDAR_STATE": "rt/utlidar/lidar_state",
    "ROBOTODOM": "rt/utlidar/robot_pose",
    "UWB_REQ": "rt/api/uwbswitch/request",
    "UWB_STATE": "rt/uwbstate",
    "LOW_CMD": "rt/lowcmd",
    "WIRELESS_CONTROLLER": "rt/wirelesscontroller",
    "SPORT_MOD": "rt/api/sport/request",
    "SPORT_MOD_STATE": "rt/sportmodestate",
    "LF_SPORT_MOD_STATE": "rt/lf/sportmodestate",
    "BASH_REQ": "rt/api/bashrunner/request",
    "SELF_TEST": "rt/selftest",
    "GRID_MAP": "rt/mapping/grid_map",
    "SERVICE_STATE": "rt/servicestate",
    "GPT_FEEDBACK": "rt/gptflowfeedback",
    "VUI": "rt/api/vui/request",
    "OBSTACLES_AVOID": "rt/api/obstacles_avoid/request",
    "SLAM_QT_COMMAND": "rt/qt_command",
    "SLAM_ADD_NODE": "rt/qt_add_node",
    "SLAM_ADD_EDGE": "rt/qt_add_edge",
    "SLAM_QT_NOTICE": "rt/qt_notice",
    "SLAM_PC_TO_IMAGE_LOCAL": "rt/pctoimage_local",
    "SLAM_ODOMETRY": "rt/lio_sam_ros2/mapping/odometry",
    "ARM_COMMAND": "rt/arm_Command",
    "ARM_FEEDBACK": "rt/arm_Feedback",
    # Humanoid (G1 / R1) upper-limb request channel. Distinct from
    # ARM_COMMAND above: this one carries api_id requests (see ARM_ACTION),
    # the other is the low-level arm command stream.
    "ARM_REQUEST": "rt/api/arm/request",
    # Humanoid state topics. Go2 packs battery into lowstate and ships one
    # IMU; the humanoids split them out:
    #   BMS_STATE       — the bms struct on its own topic, not nested
    #   SECONDARY_IMU   — pelvis IMU (lowstate.imu_state is the torso one)
    #   MAIN_BOARD_STATE— body/chassis temperature (Go2 uses temperature_ntc1)
    "BMS_STATE": "rt/lf/bmsstate",
    "SECONDARY_IMU": "rt/lf/secondary_imu",
    "MAIN_BOARD_STATE": "rt/lf/mainboardstate",
    "AUDIO_HUB_REQ": "rt/api/audiohub/request",
    "AUDIO_HUB_PLAY_STATE": "rt/audiohub/player/state",
    "GAS_SENSOR": "rt/gas_sensor",
    "GAS_SENSOR_REQ": "rt/api/gas_sensor/request",
    "LIDAR_MAPPING_CMD": "rt/uslam/client_command",
    "LIDAR_MAPPING_CLOUD_POINT": "rt/uslam/frontend/cloud_world_ds",
    "LIDAR_MAPPING_ODOM": "rt/uslam/frontend/odom",
    "LIDAR_MAPPING_PCD_FILE": "rt/uslam/cloud_map",
    "LIDAR_MAPPING_SERVER_LOG": "rt/uslam/server_log",
    "LIDAR_LOCALIZATION_ODOM": "rt/uslam/localization/odom",
    "LIDAR_NAVIGATION_GLOBAL_PATH": "rt/uslam/navigation/global_path",
    "LIDAR_LOCALIZATION_CLOUD_POINT": "rt/uslam/localization/cloud_world",
    "PROGRAMMING_ACTUATOR_CMD": "rt/programming_actuator/command",
    "ASSISTANT_RECORDER": "rt/api/assistant_recorder/request",
    "MOTION_SWITCHER": "rt/api/motion_switcher/request"
}
SPORT_CMD = {
    "Damp": 1001,
    "BalanceStand": 1002,
    "StopMove": 1003,
    "StandUp": 1004,
    "StandDown": 1005,
    "RecoveryStand": 1006,
    "Euler": 1007,
    "Move": 1008,
    "Sit": 1009,
    "RiseSit": 1010,
    "SwitchGait": 1011,
    "Trigger": 1012,
    "BodyHeight": 1013,
    "FootRaiseHeight": 1014,
    "SpeedLevel": 1015,
    "Hello": 1016,
    "Stretch": 1017,
    "TrajectoryFollow": 1018,
    "ContinuousGait": 1019,
    "Content": 1020,
    "Wallow": 1021,
    "Dance1": 1022,
    "Dance2": 1023,
    "GetBodyHeight": 1024,
    "GetFootRaiseHeight": 1025,
    "GetSpeedLevel": 1026,
    "SwitchJoystick": 1027,
    "Pose": 1028,
    "Scrape": 1029,
    "FrontFlip": 1030,
    "LeftFlip": 1042,
    "RightFlip": 1043,
    "BackFlip": 1044,
    "FrontJump": 1031,
    "FrontPounce": 1032,
    "WiggleHips": 1033,
    "GetState": 1034,
    "EconomicGait": 1035,
    "LeadFollow": 1045,
    "FingerHeart": 1036,
    "Bound": 1304,
    "MoonWalk": 1305,
    "OnesidedStep": 1303,
    "CrossStep": 1302,
    "Handstand": 1301,
    "StandOut": 1039,
    "FreeWalk": 1045,
    "Standup": 1050,
    "CrossWalk": 1051
}

class VUI_COLOR:
    WHITE: str = 'white'
    RED: str = 'red'
    YELLOW: str = 'yellow'
    BLUE: str = 'blue'
    GREEN: str = 'green'
    CYAN: str = 'cyan'
    PURPLE: str = 'purple'
