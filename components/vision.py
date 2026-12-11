from photonlibpy import PhotonCamera
from wpimath import Transform3d, Translation2d, units, Translation3d, Rotation3d
from gtsam_apriltag import CornersObservation, CameraCalibration

from components.chassis import ChassisComponent

class VisionComponent:
    """
    This localizes the robot from AprilTags on the field,
    using information from a single PhotonVision camera.
    """
    chassis: ChassisComponent

    def __init__(
        self,
        # The name of the camera in PhotonVision.
        name: str,
        base_to_camera: Transform3d,
    ) -> None:
        super().__init__()
        self.camera = PhotonCamera(name)
        self.base_to_camera = base_to_camera
        self._camera_distortion_sub = self.camera._cameraTable.get_double_array_topic("cameraDistortion").subscribe([])
        self._camera_intrinsics_sub = self.camera._cameraTable.get_double_array_topic("cameraIntrinsics").subscribe([])
        self._camera_calibration: None | CameraCalibration = None


    def execute(self) -> None:
        if self._camera_calibration is None:
            dist = self._camera_distortion_sub.get()
            intr = self._camera_intrinsics_sub.get()
            if dist != [] and intr != []:
                self._camera_calibration = CameraCalibration(intr, dist)
            else:
                return
        all_results = self.camera.getAllUnreadResults()

        # Prefer the most recent multitag result; otherwise the most recent result.
        for result in all_results:
            for target in result.getTargets():
                # Extract the corners for this photonlibpyservation
                obs = CornersObservation(timestamp=units.seconds(result.getTimestampSeconds()),
                                         tag_id=target.fiducialId,
                                         corners=[Translation2d(c.x, c.y) for c in target.detectedCorners],
                                         camera_calibration=self._camera_calibration,
                                         base_to_camera=self.base_to_camera)
                #print(f"transformed manually: {(self.base_to_camera + Transform3d(Translation3d(), Rotation3d([[0,0,1],[-1,0,0],[0,-1,0]]))).to_matrix()}")
                #print(f"transformed auto: {obs.base_to_camera.to_matrix()}")

                self.chassis.add_observation(obs)

