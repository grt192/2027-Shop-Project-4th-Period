package first.robot.mechanisms.vision;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

public interface VisionIO {

    @AutoLog
    public static class VisionIOInputs {
        public boolean connected = false;
        public PoseObservation[] poseObservations = new PoseObservation[0];
        public TagObservation[] tagObservations = new TagObservation[0];
    }

    public static record PoseObservation(
        double timestamp,
        Pose3d pose,
        boolean isMultiTag,
        int tagCount,
        double avgTagDist) {}

    public static record TagObservation(
        double timestamp,
        int tagId,
        Transform3d cameraToTag,
        Transform3d altCameraToTag,
        double ambiguity) {}

    default void updateInputs(VisionIOInputs inputs) {
    }

    default void updateHeading(double timestamp, Rotation2d heading) {
    }

    default void resetHeading(double timestamp, Rotation2d heading) {
    }
}
