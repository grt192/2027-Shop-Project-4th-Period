package first.robot.constants;

import java.util.List;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

public final class FieldConstants {
    private FieldConstants() {}

    // field size (meters)
    public static final double FIELD_LENGTH_METERS = 7.3152;
    public static final double FIELD_WIDTH_METERS = 4.572;

    // SHOP FIELD APRILTAGS:
    // copied from the template's sp27-field-layout.json (alpha 8 cant read that file format)
    // tag(ID, x, y, z, then rotation quaternion w, x, y, z)
    public static final Field SHOP_FIELD =
        new Field(
            "Shop Project 2027",
            "2027",
            "Shop Project",
            null,
            FIELD_LENGTH_METERS,
            FIELD_WIDTH_METERS,
            "FRC",
            List.of(
                tag(1, 0.784915, 0.051413, 0.632125, 0.866025404, 0.0, 0.0, 0.5),
                tag(2, 0.092009, 0.451463, 0.632125, 0.866025404, 0.0, 0.0, 0.5),
                tag(3, 0.14605, 4.52755, 0.37465, 0.707106781, 0.0, 0.0, -0.707106781),
                tag(4, 1.30175, 4.52755, 0.37465, 0.707106781, 0.0, 0.0, -0.707106781),
                tag(5, 1.97485, 4.056714, 0.881962, 0.707106781, 0.0, 0.0, -0.707106781),
                tag(6, 3.51155, 4.056714, 0.881962, 0.707106781, 0.0, 0.0, -0.707106781),
                tag(7, 6.530285, 4.520587, 0.632125, 0.5, 0.0, 0.0, -0.866025404),
                tag(8, 7.223191, 4.120537, 0.632125, 0.5, 0.0, 0.0, -0.866025404),
                tag(9, 7.16915, 0.04445, 0.37465, 0.707106781, 0.0, 0.0, 0.707106781),
                tag(10, 6.01345, 0.04445, 0.37465, 0.707106781, 0.0, 0.0, 0.707106781),
                tag(11, 5.34035, 0.515286, 0.881962, 0.707106781, 0.0, 0.0, 0.707106781),
                tag(12, 3.80365, 0.515286, 0.881962, 0.707106781, 0.0, 0.0, 0.707106781)));

    // makes one tag
    private static FieldTag tag(
        int id, double x, double y, double z, double qw, double qx, double qy, double qz) {
        return new FieldTag(
            id,
            new Pose3d(new Translation3d(x, y, z), new Rotation3d(new Quaternion(qw, qx, qy, qz))));
    }
}
