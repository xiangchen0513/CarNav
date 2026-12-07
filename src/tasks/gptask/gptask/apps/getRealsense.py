from camera_ros2.subscriber import ROSCamera


class Realsense2Part(ROSCamera):
    """Compatibility name for task code; all capture belongs to camera_ros2."""

    def __init__(self, *, camera_config_file=None):
        super().__init__(config_file=camera_config_file)

    def wait_for_frame(self, timeout_sec=None):
        return self.read(timeout_sec=timeout_sec)
