package frc.robot.Commands.Swerve;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Subsystems.Swerve.SwerveDrive;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Field-relative drive that keeps the front of the robot pointed at a target position.
 * The driver controls translation; rotation is controlled by the heading lock.
 * Only the target's X and Y are used, its rotation is ignored.
 */
public class PoseLockDriveCommand extends HeadingLockDriveCommand {

    /** Closer than this, the direction to the target is meaningless. */
    private static final double MIN_TARGET_DISTANCE_METERS = 0.05;

    public PoseLockDriveCommand(
            DoubleSupplier vxSupplier,
            DoubleSupplier vySupplier,
            Supplier<Pose2d> targetPoseSupplier,
            boolean closedLoopDrive) {
        super(vxSupplier, vySupplier, headingToward(targetPoseSupplier), closedLoopDrive);
    }

    /** Recalculated every loop, so the heading follows as the robot (or target) moves. */
    private static Supplier<Rotation2d> headingToward(Supplier<Pose2d> targetPoseSupplier) {
        Objects.requireNonNull(targetPoseSupplier, "targetPoseSupplier must not be null");

        return () -> {
            Pose2d target = targetPoseSupplier.get();
            if (target == null) {
                return null; // the parent command stops the drivetrain
            }

            Pose2d robot = SwerveDrive.getInstance().getPose();
            Translation2d toTarget = target.getTranslation().minus(robot.getTranslation());

            if (toTarget.getNorm() < MIN_TARGET_DISTANCE_METERS) {
                return robot.getRotation();
            }
            return toTarget.getAngle();
        };
    }
}