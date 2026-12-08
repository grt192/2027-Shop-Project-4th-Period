package first.robot.mechanisms.vision;

import first.robot.constants.VisionConstants;
import first.robot.mechanisms.vision.VisionIO.PoseObservation;
import first.robot.mechanisms.vision.VisionIO.TagObservation;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.system.Timer;

public class VisionCamera {
    private final VisionIO io;
    private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
    private final CameraConfig config;
    private final String logKey;

    private double lastFrameTime = Double.NEGATIVE_INFINITY;
    private List<TimestampedVisionUpdate> visionEstimates = List.of();

    public VisionCamera(VisionIO io, CameraConfig config) {
        this.io = io;
        this.config = config;
        logKey = "Vision/Camera" + config.cameraName();
    }

    public static boolean isOnField(Pose3d pose) {
        return pose.getX() > VisionConstants.MIN_X_M && pose.getX() < VisionConstants.MAX_X_M
            && pose.getY() > VisionConstants.MIN_Y_M && pose.getY() < VisionConstants.MAX_Y_M;
    }

    public void updateIO() {
        io.updateInputs(inputs);
        Logger.processInputs(logKey, inputs);
        updateVisionEstimates();
    }

    public List<TimestampedVisionUpdate> getVisionEstimates() {
        return visionEstimates;
    }

    public boolean isConnected() {
        return inputs.connected;
    }

    private void updateVisionEstimates() {
        List<TimestampedVisionUpdate> estimates = new ArrayList<>();

        if (inputs.tagObservations.length > 0) {
            lastFrameTime = Timer.getTimestamp();
        }

        for (PoseObservation observation : inputs.poseObservations) {
            if (!isOnField(observation.pose())
                || Math.abs(observation.pose().getZ()) > VisionConstants.Z_TOLERANCE_M
                || observation.tagCount() == 0) {
                continue;
            }

            List<Pose3d> tagPoses = new ArrayList<>();
            for (TagObservation tag : inputs.tagObservations) {
                if (tag.timestamp() != observation.timestamp()) {
                    continue;
                }
                VisionConstants.FIELD_LAYOUT.getTagPose(tag.tagId()).ifPresent(tagPoses::add);
            }

            double scale = Math.pow(observation.avgTagDist(), VisionConstants.STD_DIST_PWR)
                / (observation.tagCount() * observation.tagCount())
                * config.stdDevFactor();
            double xyStdDev = (observation.isMultiTag()
                ? VisionConstants.XY_COEFF_MULTI_TAG
                : VisionConstants.XY_COEFF_SINGLE_TAG) * scale;
            double thetaStdDev = observation.isMultiTag()
                ? VisionConstants.THETA_COEFF * scale
                : Double.POSITIVE_INFINITY;

            estimates.add(new TimestampedVisionUpdate(
                observation.timestamp(),
                observation.pose(),
                observation.isMultiTag(),
                VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev)));

            Logger.recordOutput(logKey + "/LatencySecs", Timer.getTimestamp() - observation.timestamp());
            Logger.recordOutput(logKey + "/RobotPose", observation.pose().toPose2d());
            Logger.recordOutput(logKey + "/TagPoses", tagPoses.toArray(new Pose3d[0]));
        }

        if (Timer.getTimestamp() - lastFrameTime > VisionConstants.TARGET_LOG_TIME_SECS) {
            Logger.recordOutput(logKey + "/TagPoses", new Pose3d[] {});
        }

        visionEstimates = estimates;
    }

    public void updateHeading(double timestamp, Rotation2d heading) {
        io.updateHeading(timestamp, heading);
    }

    public void resetHeading(double timestamp, Rotation2d heading) {
        io.resetHeading(timestamp, heading);
    }
}
