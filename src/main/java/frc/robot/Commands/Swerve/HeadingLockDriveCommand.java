package frc.robot.Commands.Swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Swerve.DriveConstants;
import frc.robot.Subsystems.Swerve.SwerveDrive;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Field-relative swerve drive command that holds a target robot heading with slew-rate
 * limiting and zero-velocity angle hold.
 */
public class HeadingLockDriveCommand extends Command {

    private final SwerveDrive m_drivetrain = SwerveDrive.getInstance();
    private final DoubleSupplier m_vxSupplier;
    private final DoubleSupplier m_vySupplier;
    private final Supplier<Rotation2d> m_targetHeadingSupplier;
    private final PIDController m_headingController;
    private final boolean m_closedLoopDrive;

    private final SlewRateLimiter m_vxLimiter;
    private final SlewRateLimiter m_vyLimiter;
    private final SlewRateLimiter m_omegaLimiter;

    public HeadingLockDriveCommand(
            DoubleSupplier vxSupplier,
            DoubleSupplier vySupplier,
            Supplier<Rotation2d> targetHeadingSupplier,
            boolean closedLoopDrive) {
        m_vxSupplier = Objects.requireNonNull(vxSupplier, "vxSupplier must not be null");
        m_vySupplier = Objects.requireNonNull(vySupplier, "vySupplier must not be null");
        m_targetHeadingSupplier = Objects.requireNonNull(
                targetHeadingSupplier, "targetHeadingSupplier must not be null");
        m_closedLoopDrive = closedLoopDrive;

        double translationRatePerSec = DriveConstants.MAX_TELEOP_SPEED_MPS > 0.0
                ? DriveConstants.MAX_TRANSLATION_SLEW_RATE_MPS_PER_SEC
                        / DriveConstants.MAX_TELEOP_SPEED_MPS
                : 0.0;
        double rotationRatePerSec = DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC > 0.0
                ? DriveConstants.MAX_ROTATION_SLEW_RATE_RAD_PER_SEC2
                        / DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC
                : 0.0;

        m_vxLimiter = new SlewRateLimiter(translationRatePerSec);
        m_vyLimiter = new SlewRateLimiter(translationRatePerSec);
        m_omegaLimiter = new SlewRateLimiter(rotationRatePerSec);

        m_headingController = new PIDController(
                DriveConstants.PATH_ROTATION_KP,
                DriveConstants.PATH_ROTATION_KI,
                DriveConstants.PATH_ROTATION_KD);
        m_headingController.enableContinuousInput(-Math.PI, Math.PI);
        m_headingController.setTolerance(DriveConstants.PATH_HEADING_TOLERANCE_RAD);

        addRequirements(m_drivetrain);
    }

    @Override
    public void initialize() {
        m_headingController.reset();
        seedLimitersFromDrivetrain();
    }

    @Override
    public void execute() {
        Rotation2d targetHeading = readTargetHeading();
        if (targetHeading == null || !Double.isFinite(targetHeading.getRadians())) {
            m_drivetrain.stopModules();
            return;
        }

        double rawVx = sanitizeInput(readDoubleSupplier(m_vxSupplier));
        double rawVy = sanitizeInput(readDoubleSupplier(m_vySupplier));

        double deadbandedVx = MathUtil.applyDeadband(rawVx, DriveConstants.DEADBAND_PERCENT);
        double deadbandedVy = MathUtil.applyDeadband(rawVy, DriveConstants.DEADBAND_PERCENT);

        double vxMetersPerSec =
                m_vxLimiter.calculate(deadbandedVx) * DriveConstants.MAX_TELEOP_SPEED_MPS;
        double vyMetersPerSec =
                m_vyLimiter.calculate(deadbandedVy) * DriveConstants.MAX_TELEOP_SPEED_MPS;

        double currentHeadingRad = m_drivetrain.getPose().getRotation().getRadians();
        double rawOmegaRadPerSec = m_headingController.calculate(
                currentHeadingRad, targetHeading.getRadians());

        double normalizedOmegaTarget = DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC > 0.0
                ? MathUtil.clamp(
                        rawOmegaRadPerSec / DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC,
                        -1.0,
                        1.0)
                : 0.0;
        double omegaRadPerSec = m_headingController.atSetpoint() || !Double.isFinite(rawOmegaRadPerSec)
                ? 0.0
                : m_omegaLimiter.calculate(normalizedOmegaTarget)
                        * DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC;

        double linearSpeedMps = Math.hypot(vxMetersPerSec, vyMetersPerSec);
        if (linearSpeedMps < DriveConstants.ZERO_VELOCITY_HOLD_THRESHOLD_MPS
                && m_headingController.atSetpoint()) {
            m_omegaLimiter.reset(0.0);
            m_drivetrain.setModuleStates(buildHeldModuleStates(), false);
            return;
        }

        ChassisSpeeds fieldSpeeds =
                new ChassisSpeeds(vxMetersPerSec, vyMetersPerSec, omegaRadPerSec);
        m_drivetrain.driveFieldRelative(fieldSpeeds, m_closedLoopDrive);
    }

    @Override
    public void end(boolean interrupted) {
        m_headingController.reset();
        if (!interrupted || DriverStation.isDisabled()) {
            m_drivetrain.stopModules();
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    private void seedLimitersFromDrivetrain() {
        ChassisSpeeds currentSpeeds = m_drivetrain.getCommandedFieldSpeeds();
        double seededVx = DriveConstants.MAX_TELEOP_SPEED_MPS > 0.0
                ? MathUtil.clamp(
                        currentSpeeds.vxMetersPerSecond / DriveConstants.MAX_TELEOP_SPEED_MPS,
                        -1.0,
                        1.0)
                : 0.0;
        double seededVy = DriveConstants.MAX_TELEOP_SPEED_MPS > 0.0
                ? MathUtil.clamp(
                        currentSpeeds.vyMetersPerSecond / DriveConstants.MAX_TELEOP_SPEED_MPS,
                        -1.0,
                        1.0)
                : 0.0;
        double seededOmega = DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC > 0.0
                ? MathUtil.clamp(
                        currentSpeeds.omegaRadiansPerSecond
                                / DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC,
                        -1.0,
                        1.0)
                : 0.0;

        m_vxLimiter.reset(seededVx);
        m_vyLimiter.reset(seededVy);
        m_omegaLimiter.reset(seededOmega);
    }

    private SwerveModuleState[] buildHeldModuleStates() {
        SwerveModuleState[] currentStates = m_drivetrain.getModuleStates();
        SwerveModuleState[] heldStates = new SwerveModuleState[currentStates.length];
        for (int index = 0; index < currentStates.length; index++) {
            heldStates[index] = new SwerveModuleState(0.0, currentStates[index].angle);
        }
        return heldStates;
    }

    private Rotation2d readTargetHeading() {
        if (m_targetHeadingSupplier == null) {
            return null;
        }
        try {
            return m_targetHeadingSupplier.get();
        } catch (RuntimeException exception) {
            return null;
        }
    }

    private static double readDoubleSupplier(DoubleSupplier supplier) {
        if (supplier == null) {
            return 0.0;
        }
        try {
            return supplier.getAsDouble();
        } catch (RuntimeException exception) {
            return 0.0;
        }
    }

    private static double sanitizeInput(double value) {
        return Double.isFinite(value) ? MathUtil.clamp(value, -1.0, 1.0) : 0.0;
    }
}