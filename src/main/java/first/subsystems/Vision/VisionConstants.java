package first.subsystems.Vision;

import java.util.Map;
import java.util.Optional;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public class VisionConstants {
    public static final String kCameraName = "Limelight_3_Forward_Facing";

    // Cam mounted facing forward, half a meter forward of center, half a meter up from center.
    public static final Transform3d kRobotToCam =
            new Transform3d(new Translation3d(0, 0, 0.17), new Rotation3d(0, 0, 0));

    // Replace with all 2026 tag IDs and Pose3d values from your 2026 field JSON
    public static final Map<Integer, Pose3d> kTagPoses = Map.of(
            1, new Pose3d(new Translation3d(2, 0.2, 0.415), new Rotation3d(0, 0, Math.PI)),
            2, new Pose3d(new Translation3d(2, 0.475, 0.495), new Rotation3d(0, 0, Math.PI))
            // Add remaining tags here...
    );

    public static Optional<Pose3d> getTagPose(int tagId) {
        return Optional.ofNullable(kTagPoses.get(tagId));
    }

    // Standard deviations for vision pose estimates
    public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4, 4, 8);
    public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);
}
