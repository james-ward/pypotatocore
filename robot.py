#!/usr/bin/env python3

import math

import telemetry
from magicbot import MagicRobot, tunable
from wpilib import CANPort, Field2d, Timer, XboxController
from wpimath import Rotation2d, Translation3d, Transform3d, Rotation3d

from components.chassis import ChassisComponent
from components.vision import VisionComponent
from ids import DioChannel, ServoHubChannel
from swerves.potatobot import tuner_constants
from utilities.scalers import map_exponential
from utilities.game import apriltag_layout

from photonlibpy.simulation import PhotonCameraSim, SimCameraProperties, VisionSystemSim


class MyRobot(MagicRobot):
    chassis: ChassisComponent
    vision_red: VisionComponent

    # Driving constraints
    max_speed = tunable(0.8)  # m/s
    max_spin_rate = tunable(2.5)  # rad/s

    def create_objects(self) -> None:
        self.gamepad = XboxController(0)

        self.field = Field2d()
        self.vision_red_name = "red"
        self.vision_red_base_to_camera = Transform3d(Translation3d(0,0.0,0.4), Rotation3d.from_degrees(0,-20,30))

        self.chassis_tuner_constants = tuner_constants

        self.sim_loop_timer = Timer()
        self.sim_loop_timer.start()

    def robot_periodic(self) -> None:
        for v in self.all_vision:
            v.execute()
        telemetry.log("Field", self.field)

    def disabled_periodic(self) -> None:
        self.chassis.update_alliance()
        self.chassis.update_odometry()

    def teleop_periodic(self) -> None:
        drive_speed = self.max_speed
        spin_rate = self.max_spin_rate

        drive_x = -map_exponential(self.gamepad.get_left_y(), 1.5) * drive_speed
        drive_y = -map_exponential(self.gamepad.get_left_x(), 1.5) * drive_speed
        drive_z = -map_exponential(self.gamepad.get_right_x(), 2.0) * spin_rate

        local_driving = self.gamepad.get_right_bumper_button()

        if local_driving:
            self.chassis.drive_robot(drive_x, drive_y, drive_z)
        else:
            self.chassis.drive_field(drive_x, drive_y, drive_z)

    def simulation_init(self) -> None:
        self.all_vision = [self.vision_red,]
        self.vision_sim = VisionSystemSim("gtsam")
        self.vision_sim.tableName="Field"
        for vision in self.all_vision:
            #camera_sim = PhotonCameraSim(vision.camera, SimCameraProperties.OV9281_1280_720())
            camera_sim = PhotonCameraSim(vision.camera, SimCameraProperties.PERFECT_90DEG())
            camera_sim.setMaxSightRange(5.0)
            camera_sim.enableRawStream(True)
            camera_sim.enableDrawWireframe(True)
            self.vision_sim.addCamera(camera_sim, vision.base_to_camera)
        self.vision_sim.addAprilTags(apriltag_layout)
        self.sim_loop_timer.reset()

    def simulation_periodic(self) -> None:
        tm_diff = self.sim_loop_timer.get()
        self.sim_loop_timer.reset()

        self.chassis.sim_periodic(tm_diff)
        self.vision_sim.update(self.field.get_robot_pose())
