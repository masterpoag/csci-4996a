#  Intel RealSense D435i camera Data

import pyrealsense2 as rs
import numpy as np

# Initialize the pipeline
pipeline = rs.pipeline()
config = rs.config()

# Enable depth and color streams
config.enable_stream(rs.stream.depth)
config.enable_stream(rs.stream.color)
config.enable_stream(rs.stream.accel)
config.enable_stream(rs.stream.gyro)

# Start the pipeline
pipeline.start(config)

try:
    while True:
        # Wait for a frame
        frames = pipeline.wait_for_frames()
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()
        accel_frame = frames[2].as_motion_frame().get_motion_data()
        gyro_frame = frames[3].as_motion_frame().get_motion_data()

        # Process the frames (example: convert to numpy arrays)
        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())
        accel_data = np.array([accel_frame.x, accel_frame.y, accel_frame.z])
        gyro_data = np.array([gyro_frame.x, gyro_frame.y, gyro_frame.z])

        # Print accelerometer and gyroscope data
        print("Accelerometer:", accel_data)
        print("Gyroscope:", gyro_data)

finally:
    # Stop the pipeline
    pipeline.stop()


# IMU correction example
import numpy as np
import time


class DroneState:
    def __init__(self):
        # Position in meters
        self.position = np.zeros(3)

        # Velocity in m/s
        self.velocity = np.zeros(3)

        # Orientation represented as a rotation matrix
        self.rotation = np.eye(3)


class VisualInertialEstimator:
    def __init__(self):
        self.state = DroneState()

        # How much we trust each sensor
        self.imu_weight = 0.95
        self.camera_weight = 0.05

        self.last_time = None

    def update_imu(self, acceleration, gyro, timestamp):
        """
        IMU prediction step.

        acceleration:
            [ax, ay, az] in m/s^2

        gyro:
            [gx, gy, gz] in rad/s
        """

        if self.last_time is None:
            self.last_time = timestamp
            return

        dt = timestamp - self.last_time
        self.last_time = timestamp

        # --------------------------------
        # 1. Update orientation
        # --------------------------------

        # Very simplified orientation update.
        # A real implementation would use quaternions.
        rotation_change = self.rotation_from_gyro(
            gyro, dt
        )

        self.state.rotation = (
            self.state.rotation @ rotation_change
        )

        # --------------------------------
        # 2. Convert acceleration
        # --------------------------------

        world_acceleration = (
            self.state.rotation @ acceleration
        )

        # Remove gravity
        world_acceleration[2] -= 9.81

        # --------------------------------
        # 3. Integrate acceleration
        # --------------------------------

        self.state.velocity += (
            world_acceleration * dt
        )

        self.state.position += (
            self.state.velocity * dt
        )

    def update_camera(self, camera_position):
        """
        Camera/VIO correction.

        camera_position:
            Estimated position from visual odometry.
        """

        # Difference between IMU prediction
        # and camera measurement
        error = (
            camera_position -
            self.state.position
        )

        # Correct the estimated position
        self.state.position += (
            self.camera_weight * error
        )

    @staticmethod
    def rotation_from_gyro(gyro, dt):
        """
        Simplified gyro integration.

        Production code should use quaternions
        or a proper SO(3) implementation.
        """

        x, y, z = gyro * dt

        Rx = np.array([
            [1, 0, 0],
            [0, np.cos(x), -np.sin(x)],
            [0, np.sin(x), np.cos(x)]
        ])

        Ry = np.array([
            [np.cos(y), 0, np.sin(y)],
            [0, 1, 0],
            [-np.sin(y), 0, np.cos(y)]
        ])

        Rz = np.array([
            [np.cos(z), -np.sin(z), 0],
            [np.sin(z), np.cos(z), 0],
            [0, 0, 1]
        ])

        return Rz @ Ry @ Rx