package first.robot.mechanisms.vision;

import static first.robot.constants.FieldConstants.SHOP_FIELD;
import static first.robot.constants.VisionConstants.*;

import java.util.function.Supplier;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

public class VisionIOPhotonVisionSim extends VisionIOPhotonVision {
  private static VisionSystemSim visionSim; //shared by all 3 sim cameras
  private final Supplier<Pose2d> poseSupplier;

  public VisionIOPhotonVisionSim(
      String name, Transform3d robotToCamera, Supplier<Pose2d> poseSupplier) {
    super(name, robotToCamera);
    this.poseSupplier = poseSupplier;

    //makes the sim world once with the shop field tags
    if (visionSim == null) {
      visionSim = new VisionSystemSim("main");
      visionSim.addAprilTags(SHOP_FIELD);
    }

    //fake OV9281 camera
    SimCameraProperties properties =
        new SimCameraProperties()
            .setCalibration(
                SIM_RES_WIDTH, SIM_RES_HEIGHT, Rotation2d.fromDegrees(SIM_DIAGONAL_FOV_DEG))
            .setFPS(SIM_FPS)
            .setAvgLatencyMs(SIM_AVG_LATENCY_MS);
    PhotonCameraSim cameraSim = new PhotonCameraSim(camera, properties, SHOP_FIELD);
    visionSim.addCamera(cameraSim, robotToCamera);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    //moves sim robot to odometry pose, then reads the fake camera
    visionSim.update(poseSupplier.get());
    super.updateInputs(inputs);
  }
}