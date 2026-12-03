package first.subsystems.Vision;

import static first.subsystems.Vision.VisionConstants.*;

import java.util.List;
import java.util.Optional;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

public class VisionSubsystem extends org.wpilib.command2.SubsystemBase {
    @FunctionalInterface
    public interface EstimateConsumer {
        void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> estimationStdDevs);
    }

    public record VisionEstimate(Pose3d estimatedPose, double timestampSeconds) {}

    private final PhotonCamera camera;
    private Matrix<N3, N1> curStdDevs = kSingleTagStdDevs;
    private final EstimateConsumer estConsumer;

    private Pose2d latestVisionPose = new Pose2d();
    private boolean hasVisionEstimate = false;
    private double latestTimeStampSeconds = 0;

    private final TelemetryTable m_telemetry =
    Telemetry.getTable("Vision");

    public VisionSubsystem(EstimateConsumer estConsumer) {
        this.estConsumer = estConsumer;
        camera = new PhotonCamera(kCameraName);
    }

    public void periodic() {
        for (var result : camera.getAllUnreadResults()) {
            Optional<VisionEstimate> visionEst = estimateCoprocMultiTagPose(result);
            if (visionEst.isEmpty()) {
                visionEst = estimateLowestAmbiguityPose(result);
            }

            updateEstimationStdDevs(visionEst, result.getTargets());

            visionEst.ifPresent(
                    est -> {
                        latestVisionPose = est.estimatedPose().toPose2d();
                        hasVisionEstimate = true;
                        latestTimeStampSeconds = est.timestampSeconds();

                        var estStdDevs = getEstimationStdDevs();
                        estConsumer.accept(
                                est.estimatedPose().toPose2d(),
                                est.timestampSeconds(),
                                estStdDevs);
                    });
        }

      m_telemetry.log("pose", latestVisionPose); 
    }

    private Optional<VisionEstimate> estimateCoprocMultiTagPose(PhotonPipelineResult result) {
        var multiTagResult = result.getMultiTagResult();
        if (multiTagResult.isEmpty()) {
            return Optional.empty();
        }
        Transform3d fieldToCamera = multiTagResult.get().estimatedPose.best;
        Pose3d fieldToRobot =
                new Pose3d()
                        .transformBy(fieldToCamera)
                        .transformBy(kRobotToCam.inverse());
        return Optional.of(new VisionEstimate(fieldToRobot, result.getTimestampSeconds()));
    }

    private Optional<VisionEstimate> estimateLowestAmbiguityPose(PhotonPipelineResult result) {
        PhotonTrackedTarget bestTarget = null;
        double lowestAmbiguity = Double.MAX_VALUE;

        for (var target : result.getTargets()) {
            if (getTagPose(target.getFiducialId()).isEmpty()) continue;
            double ambiguity = target.getPoseAmbiguity();
            if (ambiguity >= 0 && ambiguity < lowestAmbiguity) {
                lowestAmbiguity = ambiguity;
                bestTarget = target;
            }
        }

        if (bestTarget == null) {
            return Optional.empty();
        }

        Pose3d tagPose = getTagPose(bestTarget.getFiducialId()).get();
        Pose3d fieldToRobot =
                tagPose.transformBy(bestTarget.getBestCameraToTarget().inverse())
                        .transformBy(kRobotToCam.inverse());

        return Optional.of(new VisionEstimate(fieldToRobot, result.getTimestampSeconds()));
    }

    private void updateEstimationStdDevs(
            Optional<VisionEstimate> estimatedPose, List<PhotonTrackedTarget> targets) {
        if (estimatedPose.isEmpty()) {
            curStdDevs = kSingleTagStdDevs;
            return;
        }

        var estStdDevs = kSingleTagStdDevs;
        int numTags = 0;
        double avgDist = 0;

        for (var tgt : targets) {
            var tagPose = getTagPose(tgt.getFiducialId());
            if (tagPose.isEmpty()) continue;
            numTags++;
            avgDist +=
                    tagPose.get()
                            .toPose2d()
                            .getTranslation()
                            .getDistance(
                                    estimatedPose
                                            .get()
                                            .estimatedPose()
                                            .toPose2d()
                                            .getTranslation());
        }

        if (numTags == 0) {
            curStdDevs = kSingleTagStdDevs;
        } else {
            avgDist /= numTags;
            if (numTags > 1) estStdDevs = kMultiTagStdDevs;
            if (numTags == 1 && avgDist > 4) {
                estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
            } else {
                estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
            }
            curStdDevs = estStdDevs;
        }
    }

    public Matrix<N3, N1> getEstimationStdDevs() {
        return curStdDevs;
    }

    public Pose2d getLatestVisionPose() {
    return latestVisionPose;
    }

    public boolean hasVisionEstimate() {
        return hasVisionEstimate;
    }

    public double getLatestVisionTimestamp(){
        return latestTimeStampSeconds;
    }
}
