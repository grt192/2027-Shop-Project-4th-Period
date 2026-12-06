package first.robot.mechanisms.vision;

import static first.robot.constants.FieldConstants.SHOP_FIELD;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.photonvision.PhotonCamera;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

public class VisionIOPhotonVision implements VisionIO {
  protected final PhotonCamera camera;
  protected final Transform3d robotToCamera;

  public VisionIOPhotonVision(String name, Transform3d robotToCamera) {
    camera = new PhotonCamera(name);
    this.robotToCamera = robotToCamera;
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected = camera.isConnected();

    Set<Short> tagIds = new HashSet<>();
    List<PoseObservation> observations = new ArrayList<>();

    //every new camera frame since last loop
    for (var result : camera.getAllUnreadResults()) {
      if (result.multitagResult.isPresent()) {
        //2+ tags: PhotonVision already found the camera position (most accurate)
        var multitag = result.multitagResult.get();
        Transform3d fieldToCamera = multitag.estimatedPose.best;
        Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());

        double totalDistance = 0.0;
        for (var target : result.targets) {
          totalDistance += target.bestCameraToTarget.getTranslation().getNorm();
        }
        tagIds.addAll(multitag.fiducialIDsUsed);

        observations.add(
            new PoseObservation(
                result.getTimestampSeconds(),
                new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation()),
                multitag.estimatedPose.ambiguity,
                multitag.fiducialIDsUsed.size(),
                totalDistance / result.targets.size()));

      } else if (!result.targets.isEmpty()) {
        //1 tag: works out robot position from where the tag is on the field
        var target = result.targets.get(0);
        var tagPose = SHOP_FIELD.getTagPose(target.fiducialId);
        if (tagPose.isPresent()) {
          Transform3d fieldToTag =
              new Transform3d(tagPose.get().getTranslation(), tagPose.get().getRotation());
          Transform3d cameraToTag = target.bestCameraToTarget;
          Transform3d fieldToCamera = fieldToTag.plus(cameraToTag.inverse());
          Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());

          tagIds.add((short) target.fiducialId);
          observations.add(
              new PoseObservation(
                  result.getTimestampSeconds(),
                  new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation()),
                  target.poseAmbiguity,
                  1,
                  cameraToTag.getTranslation().getNorm()));
        }
      }
    }

    //saves to inputs so advantagekit logs them
    inputs.poseObservations = observations.toArray(new PoseObservation[0]);
    inputs.tagIds = new int[tagIds.size()];
    int i = 0;
    for (short id : tagIds) {
      inputs.tagIds[i++] = id;
    }
  }
}