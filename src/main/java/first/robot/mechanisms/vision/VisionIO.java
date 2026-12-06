package first.robot.mechanisms.vision;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;

public interface VisionIO {

  @AutoLog
  public static class VisionIOInputs {
    public boolean connected = false;
    public PoseObservation[] poseObservations = new PoseObservation[0]; //robot poses seen this loop
    public int[] tagIds = new int[0]; //tags seen this loop
  }

  //one robot position reading from a camera
  public static record PoseObservation(
      double timestamp, //when the picture was taken
      Pose3d pose, //where the camera thinks the robot is
      double ambiguity, //0 = sure, 1 = unsure (only for 1 tag)
      int tagCount, //how many tags it used
      double averageTagDistance) {} //how far away the tags were (meters)

  public default void updateInputs(VisionIOInputs inputs) {}
}