package frc.robot.Subsystems;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.Subsystems.Swerve.DriveConstants;
import frc.robot.Subsystems.Swerve.SwerveDrive;

import java.util.List;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * Adapter that converts PhotonVision pose estimates into guarded calls to
 * {@link SwerveDrive#addVisionMeasurement(Pose2d, double, Matrix, double)}.
 */
public class PhotonVisionConsumer {

    private final SwerveDrive m_drivetrain;

    public PhotonVisionConsumer(SwerveDrive drivetrain) {
        m_drivetrain = drivetrain;
    }

    public void acceptEstimatedPose(
            EstimatedRobotPose estimatedPose,
            PhotonPipelineResult pipelineResult) {
        if (estimatedPose == null || estimatedPose.estimatedPose == null) {
            return;
        }

        Pose2d pose2d = estimatedPose.estimatedPose.toPose2d();
        double timestampSeconds = estimatedPose.timestampSeconds;
        double ambiguity = computeWorstAmbiguity(pipelineResult);
        Matrix<N3, N1> stdDevs = computeMeasurementStdDevs(pipelineResult, ambiguity);

        m_drivetrain.addVisionMeasurement(pose2d, timestampSeconds, stdDevs, ambiguity);
    }

    private static double computeWorstAmbiguity(PhotonPipelineResult pipelineResult) {
        if (pipelineResult == null) {
            return 1.0;
        }
        List<PhotonTrackedTarget> targets = pipelineResult.getTargets();
        if (targets == null || targets.isEmpty()) {
            return 1.0;
        }

        double maxAmbiguity = 0.0;
        for (PhotonTrackedTarget target : targets) {
            double ambiguity = target.getPoseAmbiguity();
            if (!Double.isFinite(ambiguity)) {
                return 1.0;
            }
            if (ambiguity > maxAmbiguity) {
                maxAmbiguity = ambiguity;
            }
        }
        return maxAmbiguity;
    }

    private static Matrix<N3, N1> computeMeasurementStdDevs(
            PhotonPipelineResult pipelineResult,
            double ambiguity) {
        int targetCount = pipelineResult != null && pipelineResult.hasTargets()
                ? pipelineResult.getTargets().size()
                : 0;

        if (targetCount >= 2 && ambiguity <= DriveConstants.VISION_MAX_AMBIGUITY) {
            return VecBuilder.fill(0.35, 0.35, 0.6);
        }
        if (targetCount == 1 && ambiguity <= DriveConstants.VISION_MAX_AMBIGUITY) {
            return VecBuilder.fill(0.75, 0.75, 1.5);
        }
        return VecBuilder.fill(2.0, 2.0, 4.0);
    }
}