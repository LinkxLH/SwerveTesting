package frc.robot.Commands.Swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Swerve.DriveConstants;
import frc.robot.Subsystems.Swerve.SwerveDrive;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Field-relative or robot-relative teleop swerve command with deadband, slew-rate
 * limiting, zero-velocity angle hold, and deterministic cleanup in {@link #end(boolean)}.
 */
public class TeleopDriveCommand extends Command {

    private final SwerveDrive m_drivetrain = SwerveDrive.getInstance();
    private final DoubleSupplier m_vxSupplier;
    private final DoubleSupplier m_vySupplier;
    private final DoubleSupplier m_omegaSupplier;
    private final BooleanSupplier m_fieldRelativeSupplier;
    private final boolean m_closedLoopDrive;

    private final SlewRateLimiter m_vxLimiter;
    private final SlewRateLimiter m_vyLimiter;
    private final SlewRateLimiter m_omegaLimiter;

    public TeleopDriveCommand(
            DoubleSupplier vxSupplier,
            DoubleSupplier vySupplier,
            DoubleSupplier omegaSupplier,
            BooleanSupplier fieldRelativeSupplier,
            boolean closedLoopDrive) {
        m_vxSupplier = Objects.requireNonNull(vxSupplier, "vxSupplier must not be null");
        m_vySupplier = Objects.requireNonNull(vySupplier, "vySupplier must not be null");
        m_omegaSupplier = Objects.requireNonNull(omegaSupplier, "omegaSupplier must not be null");
        m_fieldRelativeSupplier =
                Objects.requireNonNull(fieldRelativeSupplier, "fieldRelativeSupplier must not be null");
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

        addRequirements(m_drivetrain);
    }

    @Override
    public void initialize() {
        seedLimitersFromDrivetrain();
    }

    @Override
    public void execute() {
        boolean fieldRelative = isFieldRelativeRequested();

        double rawVx = sanitizeInput(readDoubleSupplier(m_vxSupplier));
        double rawVy = sanitizeInput(readDoubleSupplier(m_vySupplier));
        double rawOmega = sanitizeInput(readDoubleSupplier(m_omegaSupplier));

        double deadbandedVx = MathUtil.applyDeadband(rawVx, DriveConstants.DEADBAND_PERCENT);
        double deadbandedVy = MathUtil.applyDeadband(rawVy, DriveConstants.DEADBAND_PERCENT);
        double deadbandedOmega = MathUtil.applyDeadband(rawOmega, DriveConstants.DEADBAND_PERCENT);

        double limitedVx = m_vxLimiter.calculate(deadbandedVx);
        double limitedVy = m_vyLimiter.calculate(deadbandedVy);
        double limitedOmega = m_omegaLimiter.calculate(deadbandedOmega);

        double vxMetersPerSec = limitedVx * DriveConstants.MAX_TELEOP_SPEED_MPS;
        double vyMetersPerSec = limitedVy * DriveConstants.MAX_TELEOP_SPEED_MPS;
        double omegaRadPerSec = limitedOmega * DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC;

        double linearSpeedMps = Math.hypot(vxMetersPerSec, vyMetersPerSec);
        boolean belowLinearThreshold =
                linearSpeedMps < DriveConstants.ZERO_VELOCITY_HOLD_THRESHOLD_MPS;
        boolean belowAngularThreshold =
                Math.abs(omegaRadPerSec)
                        < DriveConstants.ZERO_VELOCITY_HOLD_ANGULAR_THRESHOLD_RAD_PER_SEC;

        if (belowLinearThreshold && belowAngularThreshold) {
            m_drivetrain.setModuleStates(buildHeldModuleStates(), false);
            return;
        }

        ChassisSpeeds speeds = new ChassisSpeeds(vxMetersPerSec, vyMetersPerSec, omegaRadPerSec);
        if (fieldRelative) {
            m_drivetrain.driveFieldRelative(speeds, m_closedLoopDrive);
        } else {
            m_drivetrain.driveRobotRelative(speeds, m_closedLoopDrive);
        }
    }

    @Override
    public void end(boolean interrupted) {
        if (!interrupted || DriverStation.isDisabled()) {
            m_drivetrain.stopModules();
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    private void seedLimitersFromDrivetrain() {
        ChassisSpeeds fieldSpeeds = m_drivetrain.getCommandedFieldSpeeds();
        ChassisSpeeds seedSpeeds = fieldSpeeds;

        if (!isFieldRelativeRequested()) {
            Rotation2d heading = m_drivetrain.getPose().getRotation();
            seedSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, heading);
        }

        double seededVx = DriveConstants.MAX_TELEOP_SPEED_MPS > 0.0
                ? MathUtil.clamp(
                        seedSpeeds.vxMetersPerSecond / DriveConstants.MAX_TELEOP_SPEED_MPS,
                        -1.0,
                        1.0)
                : 0.0;
        double seededVy = DriveConstants.MAX_TELEOP_SPEED_MPS > 0.0
                ? MathUtil.clamp(
                        seedSpeeds.vyMetersPerSecond / DriveConstants.MAX_TELEOP_SPEED_MPS,
                        -1.0,
                        1.0)
                : 0.0;
        double seededOmega = DriveConstants.MAX_TELEOP_ANGULAR_RAD_PER_SEC > 0.0
                ? MathUtil.clamp(
                        seedSpeeds.omegaRadiansPerSecond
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

    private boolean isFieldRelativeRequested() {
        if (m_fieldRelativeSupplier == null) {
            return true;
        }
        try {
            return m_fieldRelativeSupplier.getAsBoolean();
        } catch (RuntimeException exception) {
            return true;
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