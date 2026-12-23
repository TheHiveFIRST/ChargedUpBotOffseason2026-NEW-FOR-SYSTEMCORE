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
    public static final String kCameraName = "photonvision";

    // Cam mounted facing forward, half a meter forward of center, half a meter up from center.
    public static final Transform3d kRobotToCam =
            new Transform3d(new Translation3d(0.40775, -0.113, 0.17), new Rotation3d(0, 5 * (Math.PI/180), 5 * (Math.PI/180)));

    // Replace with all 2026 tag IDs and Pose3d values from your 2026 field JSON
    public static final Map<Integer, Pose3d> kTagPoses = Map.of(
            15, new Pose3d(new Translation3d(16.532961, 4.3235626, 0.55245), new Rotation3d(0, 0, Math.PI)),
            16, new Pose3d(new Translation3d(16.532961, (3.8917626), 0.55245), new Rotation3d(0, 0, Math.PI))
            
            // Add remaining tags here...
    ); 

    public static Optional<Pose3d> getTagPose(int tagId) {
        return Optional.ofNullable(kTagPoses.get(tagId));
    }

    // Standard deviations for vision pose estimates
    public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4, 4, 8);
    public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);
}
