package first.robot.mechanisms.vision;

import org.wpilib.math.geometry.Transform3d;

public record CameraConfig(String cameraName, Transform3d robotToCamera, double stdDevFactor) {}
