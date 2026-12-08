package first.robot.mechanisms.vision;

import first.robot.constants.VisionConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.math.geometry.Rotation2d;

public class VisionIOPhoton implements VisionIO {
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;

    public VisionIOPhoton(CameraConfig config) {
        camera = new PhotonCamera(config.cameraName());
        poseEstimator = new PhotonPoseEstimator(VisionConstants.FIELD_LAYOUT, config.robotToCamera());
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = camera.isConnected();

        List<PoseObservation> poseObservations = new ArrayList<>();
        List<TagObservation> tagObservations = new ArrayList<>();

        for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
            if (!result.hasTargets()) {
                continue;
            }

            for (PhotonTrackedTarget target : result.getTargets()) {
                tagObservations.add(new TagObservation(
                    result.getTimestampSeconds(),
                    target.getFiducialId(),
                    target.getBestCameraToTarget(),
                    target.getAlternateCameraToTarget(),
                    target.getPoseAmbiguity()));
            }

            Optional<EstimatedRobotPose> estimate = poseEstimator.estimateCoprocMultiTagPose(result);
            boolean isMultiTag = estimate.isPresent();
            if (!isMultiTag) {
                estimate = poseEstimator.estimatePnpDistanceTrigSolvePose(result);
            }
            if (estimate.isEmpty()) {
                continue;
            }

            EstimatedRobotPose pose = estimate.get();

            int tagCount;
            double avgTagDist;
            if (isMultiTag) {
                tagCount = pose.targetsUsed.size();
                avgTagDist = pose.targetsUsed.stream()
                    .mapToDouble(target -> target.getBestCameraToTarget().getTranslation().getNorm())
                    .average()
                    .orElse(Double.POSITIVE_INFINITY);
            } else {
                tagCount = 1;
                avgTagDist = result.getBestTarget().getBestCameraToTarget().getTranslation().getNorm();
            }

            poseObservations.add(new PoseObservation(
                pose.timestampSeconds,
                pose.estimatedPose,
                isMultiTag,
                tagCount,
                avgTagDist));
        }

        inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);
        inputs.tagObservations = tagObservations.toArray(new TagObservation[0]);
    }

    @Override
    public void updateHeading(double timestamp, Rotation2d heading) {
        poseEstimator.addHeadingData(timestamp, heading);
    }

    @Override
    public void resetHeading(double timestamp, Rotation2d heading) {
        poseEstimator.resetHeadingData(timestamp, heading);
    }
}
