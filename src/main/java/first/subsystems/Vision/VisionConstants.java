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
    public static final String kCameraName = "Limelight_3_Photon";

    // Cam mounted facing forward, half a meter forward of center, half a meter up from center.
    public static final Transform3d kRobotToCam =
            new Transform3d(new Translation3d(0.3875, 0.1025, 0.19), new Rotation3d(0, 15 * Math.PI / 180, -95 * Math.PI / 180));

    // Replace with all 2026 tag IDs and Pose3d values from your 2026 field JSON
    public static final Map<Integer, Pose3d> kTagPoses = Map.of(
            1, new Pose3d(new Translation3d(16.579, 5.547, 1.451), new Rotation3d(0, 0, Math.PI)),
            2, new Pose3d(new Translation3d(16.579, 4.982, 1.451), new Rotation3d(0, 0, Math.PI))
            // Add remaining 2026 tags here...
    );

    public static Optional<Pose3d> getTagPose(int tagId) {
        return Optional.ofNullable(kTagPoses.get(tagId));
    }

    // Standard deviations for vision pose estimates
    public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4, 4, 8);
    public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);
}
