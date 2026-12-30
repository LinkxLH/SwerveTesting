package frc.robot.Subsystems.Swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.studica.frc.AHRS;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import static edu.wpi.first.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;

/**
 * Competition SDS MK4 swerve drivetrain subsystem using a navX AHRS gyro,
 * Phoenix 6/REVLib telemetry, pose estimation, guarded PhotonVision fusion,
 * PathPlanner/Choreo hooks, and SysId hooks.
 */
public class SwerveDrive extends SubsystemBase {

    private static final String[] MODULE_NAMES = {
        "FrontLeft", "FrontRight", "RearLeft", "RearRight"
    };

    private final SwerveModule[] m_modules;
    private final AHRS m_gyro;
    private final BaseStatusSignal[] m_allPhoenixSignals;

    private final SwerveDrivePoseEstimator m_poseEstimator;
    private final Field2d m_fieldTelemetry = new Field2d();
    private final SysIdRoutine m_driveSysIdRoutine;

    private ChassisSpeeds m_desiredChassisSpeeds = new ChassisSpeeds();
    private ChassisSpeeds m_commandedFieldSpeeds = new ChassisSpeeds();
    private boolean m_visionMeasurementAccepted = false;

    private static SwerveDrive m_instance;
    private double m_lastVisionAcceptedTimestampSec = Double.NEGATIVE_INFINITY;
    private Rotation2d m_lastValidGyroHeading = new Rotation2d();


    private SwerveDrive() {
        m_modules = new SwerveModule[MODULE_NAMES.length];
        for (int index = 0; index < MODULE_NAMES.length; index++) {
            m_modules[index] = new SwerveModule(
                    MODULE_NAMES[index],
                    index,
                    DriveConstants.DRIVE_MOTOR_CAN_IDS[index],
                    DriveConstants.STEER_MOTOR_CAN_IDS[index],
                    DriveConstants.CANCODER_CAN_IDS[index],
                    DriveConstants.CAN_BUS_NAME);
        }

        m_gyro = new AHRS(DriveConstants.NAVX_COM_TYPE);

        List<BaseStatusSignal> signalList = new ArrayList<>();
        for (SwerveModule module : m_modules) {
            for (BaseStatusSignal signal : module.getPhoenixSignals()) {
                signalList.add(signal);
            }
        }
        m_allPhoenixSignals = signalList.toArray(new BaseStatusSignal[0]);

        Matrix<N3, N1> stateStdDevs = VecBuilder.fill(
                DriveConstants.ODOMETRY_STATE_STD_DEV_X_METERS,
                DriveConstants.ODOMETRY_STATE_STD_DEV_Y_METERS,
                DriveConstants.ODOMETRY_STATE_STD_DEV_THETA_RAD);

        syncModuleEncoders();

        m_poseEstimator = new SwerveDrivePoseEstimator(
                DriveConstants.SWERVE_KINEMATICS,
                getGyroHeading(),
                getModulePositions(),
                new Pose2d(),
                stateStdDevs,
                VecBuilder.fill(0.5, 0.5, 1.0));

        m_driveSysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(),
                new SysIdRoutine.Mechanism(
                        voltage -> {
                            double volts = voltage.in(Volts);
                            for (SwerveModule module : m_modules) {
                                module.setDriveVoltage(volts);
                            }
                        },
                        null,
                        this));

        SmartDashboard.putData("Drive/Field", m_fieldTelemetry);
    }

    @Override
    public void periodic() {
        if (m_allPhoenixSignals.length > 0) {
            BaseStatusSignal.refreshAll(m_allPhoenixSignals);
        }

        if (DriverStation.isDisabled() || RobotController.isBrownedOut()) {
            stopModules();
        }

        m_poseEstimator.update(getGyroHeading(), getModulePositions());
        publishTelemetry();
        if(DriveConstants.DEBUG_MODE) {
            publishDebug();
        }
    }

    public static synchronized SwerveDrive getInstance() {
        if (m_instance == null) {
            m_instance = new SwerveDrive();
        }
        return m_instance;
    }

    public void driveRobotRelative(ChassisSpeeds robotRelativeSpeeds, boolean closedLoopDrive) {
        if (robotRelativeSpeeds == null || !isFinite(robotRelativeSpeeds)) {
            stopModules();
            return;
        }
        m_desiredChassisSpeeds = robotRelativeSpeeds;
        m_commandedFieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(
                robotRelativeSpeeds, getPose().getRotation());
        SwerveModuleState[] moduleStates =
                DriveConstants.SWERVE_KINEMATICS.toSwerveModuleStates(robotRelativeSpeeds);
        setModuleStates(moduleStates, closedLoopDrive);
    }

    public void driveFieldRelative(ChassisSpeeds fieldRelativeSpeeds, boolean closedLoopDrive) {
        if (fieldRelativeSpeeds == null || !isFinite(fieldRelativeSpeeds)) {
            stopModules();
            return;
        }
        m_commandedFieldSpeeds = fieldRelativeSpeeds;
        ChassisSpeeds robotRelativeSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                fieldRelativeSpeeds, getPose().getRotation());
        m_desiredChassisSpeeds = robotRelativeSpeeds;
        SwerveModuleState[] moduleStates =
                DriveConstants.SWERVE_KINEMATICS.toSwerveModuleStates(robotRelativeSpeeds);
        setModuleStates(moduleStates, closedLoopDrive);
    }

    public void setModuleStates(SwerveModuleState[] desiredStates, boolean closedLoopDrive) {
        if (desiredStates == null || desiredStates.length != m_modules.length) {
            return;
        }
        SwerveDriveKinematics.desaturateWheelSpeeds(
                desiredStates, DriveConstants.MAX_MODULE_SPEED_MPS);
        for (int index = 0; index < m_modules.length; index++) {
            m_modules[index].setDesiredState(desiredStates[index], closedLoopDrive);
        }
    }

    public void stopModules() {
        m_desiredChassisSpeeds = new ChassisSpeeds();
        m_commandedFieldSpeeds = new ChassisSpeeds();
        for (SwerveModule module : m_modules) {
            module.stop();
        }
    }

    public ChassisSpeeds getCommandedFieldSpeeds() {
        return new ChassisSpeeds(
                m_commandedFieldSpeeds.vxMetersPerSecond,
                m_commandedFieldSpeeds.vyMetersPerSecond,
                m_commandedFieldSpeeds.omegaRadiansPerSecond);
    }

    public void syncModuleEncoders() {
        for (SwerveModule module : m_modules) {
            module.syncSteerEncoderToAbsolute();
        }
    }

    public void resetGyroHeading() {
        m_gyro.zeroYaw();
    }

    public void addVisionMeasurement(
            Pose2d visionPose,
            double timestampSeconds,
            Matrix<N3, N1> stdDevs,
            double ambiguity) {
        m_visionMeasurementAccepted = false;
        if (visionPose == null || stdDevs == null) {
            return;
        }
        if (!isFinite(visionPose) || !Double.isFinite(timestampSeconds) || timestampSeconds <= 0.0) {
            return;
        }
        if (ambiguity > DriveConstants.VISION_MAX_AMBIGUITY) {
            return;
        }
        double poseJumpMeters =
                visionPose.getTranslation().getDistance(getPose().getTranslation());
        if (poseJumpMeters > DriveConstants.VISION_MAX_POSE_JUMP_METERS) {
            return;
        }
        m_poseEstimator.addVisionMeasurement(visionPose, timestampSeconds, stdDevs);
        m_visionMeasurementAccepted = true;
        m_lastVisionAcceptedTimestampSec = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    }

    public Pose2d getPose() {
        return m_poseEstimator.getEstimatedPosition();
    }

    public void resetPose(Pose2d newPose) {
        if (newPose == null || !isFinite(newPose)) {
            return;
        }
        m_poseEstimator.resetPosition(getGyroHeading(), getModulePositions(), newPose);
    }

    public ChassisSpeeds getRobotRelativeSpeeds() {
        return DriveConstants.SWERVE_KINEMATICS.toChassisSpeeds(getModuleStates());
    }

    public Rotation2d getGyroHeading() {
        if (!m_gyro.isConnected()) {
            return m_lastValidGyroHeading;
        }
        Rotation2d heading = m_gyro.getRotation2d();
        if (heading == null || !Double.isFinite(heading.getRadians())) {
            return m_lastValidGyroHeading;
        }
        m_lastValidGyroHeading = heading;
        return heading;
    }

    public double getGyroYawRateRadPerSec() {
        if (!m_gyro.isConnected()) {
            return 0.0;
        }
        double yawRateDegPerSec = m_gyro.getRate();
        return Double.isFinite(yawRateDegPerSec)
                ? Units.degreesToRadians(yawRateDegPerSec)
                : 0.0;
    }

    public SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[m_modules.length];
        for (int index = 0; index < m_modules.length; index++) {
            positions[index] = m_modules[index].getPosition();
        }
        return positions;
    }

    public SwerveModuleState[] getModuleStates() {
        SwerveModuleState[] states = new SwerveModuleState[m_modules.length];
        for (int index = 0; index < m_modules.length; index++) {
            states[index] = m_modules[index].getState();
        }
        return states;
    }

    public double getCurrentDrawAmperes() {
        double totalCurrent = 0.0;
        for (SwerveModule module : m_modules) {
            totalCurrent += module.getCurrentDrawAmperes();
        }
        return totalCurrent;
    }

    public boolean isTargetLocked() {
        return (edu.wpi.first.wpilibj.Timer.getFPGATimestamp() - m_lastVisionAcceptedTimestampSec) <= 0.25;
    }

    public boolean hasHealthyCanBus() {
        boolean gyroOk = m_gyro.isConnected();
        for (SwerveModule module : m_modules) {
            if (!module.hasHealthyCanSignals()) {
                return false;
            }
        }
        return gyroOk;
    }

    public SysIdRoutine getDriveSysIdRoutine() {
        return m_driveSysIdRoutine;
    }

    private void publishTelemetry() {
        Pose2d currentPose = getPose();
        m_fieldTelemetry.setRobotPose(currentPose);

        SmartDashboard.putNumber("Drive/PoseX", currentPose.getX());
        SmartDashboard.putNumber("Drive/PoseY", currentPose.getY());
        SmartDashboard.putNumber("Drive/HeadingDeg", currentPose.getRotation().getDegrees());
        SmartDashboard.putNumber("Drive/TotalCurrentAmps", getCurrentDrawAmperes());
        SmartDashboard.putNumber("Drive/DesiredVx", m_desiredChassisSpeeds.vxMetersPerSecond);
        SmartDashboard.putNumber("Drive/DesiredVy", m_desiredChassisSpeeds.vyMetersPerSecond);
        SmartDashboard.putBoolean("Drive/CanHealthy", hasHealthyCanBus());
        SmartDashboard.putBoolean("Drive/GyroConnected", m_gyro.isConnected());
        SmartDashboard.putBoolean("Drive/VisionAccepted", m_visionMeasurementAccepted);
    }

    private void publishDebug(){
        SmartDashboard.putNumber("Drive/GyroYawRateRadPerSec", getGyroYawRateRadPerSec());
        SwerveModuleState[] states = getModuleStates();
        for (int index = 0; index < m_modules.length; index++) {
            SmartDashboard.putNumber("Drive/" + MODULE_NAMES[index] + "/SteerAngleDeg", states[index].angle.getDegrees());
            SmartDashboard.putNumber("Drive/" + MODULE_NAMES[index] + "/DriveSpeedMPS", states[index].speedMetersPerSecond);
            m_modules[index].publishDebug();
        }
    }

    private static boolean isFinite(Pose2d pose) {
        return Double.isFinite(pose.getX())
                && Double.isFinite(pose.getY())
                && Double.isFinite(pose.getRotation().getRadians());
    }

    private static boolean isFinite(ChassisSpeeds speeds) {
        return Double.isFinite(speeds.vxMetersPerSecond)
                && Double.isFinite(speeds.vyMetersPerSecond)
                && Double.isFinite(speeds.omegaRadiansPerSecond);
    }
}