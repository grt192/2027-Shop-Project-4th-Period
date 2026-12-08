package first.robot.mechanisms.vision;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public record TimestampedVisionUpdate(
    double timestamp,
    Pose3d pose,
    boolean isMultiTag,
    Matrix<N3, N1> stdDevs) {}
