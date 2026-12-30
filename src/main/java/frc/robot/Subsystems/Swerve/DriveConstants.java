package frc.robot.Subsystems.Swerve;

import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

/**
 * Isolated drivetrain constants for BIOCORE / Evergreen's SDS MK4 swerve stack.
 * Values mapped from SwerveConsts are populated; unknown constants remain 0 / 0.0 placeholders.
 */
public final class DriveConstants {

    private DriveConstants() {}

    // ==================== Hardware & CAN Topology ====================

    public static final String CAN_BUS_NAME = ""; // Unknown in SwerveConsts (default/rio bus)
    public static final NavXComType NAVX_COM_TYPE = NavXComType.kMXP_SPI; // Unknown in SwerveConsts

    // Module order: FrontLeft (TL), FrontRight (TR), RearLeft (DL), RearRight (DR)
    public static final int[] DRIVE_MOTOR_CAN_IDS = {16, 20, 5, 12};
    public static final int[] STEER_MOTOR_CAN_IDS = {6, 11, 8, 2};
    public static final int[] CANCODER_CAN_IDS = {5, 21, 3, 4};

    public static final boolean[] DRIVE_MOTOR_INVERTED = {false, false, false, false};
    public static final boolean[] STEER_MOTOR_INVERTED = {true, true, true, true};

    // Converted from SwerveConsts ABS_ENCODERS offsets (degrees -> rotations)
    public static final double[] CANCODER_MAGNET_OFFSETS_ROTATIONS = {
        -84.37494557200081 / 360.0,
        184.8215311667167 / 360.0,
        100.44635336828412 / 360.0,
        190.17873540070286 / 360.0
    };

    // SwerveConsts has GYRO_DIRECTION = -1 (CCW should be positive); sign inversion not yet applied in DriveConstants
    public static final double GYRO_DIRECTION = -1.0;
    public static final boolean DEBUG_MODE = true;

    // ==================== Geometry & Kinematics ====================

    public static final double CHASSIS_WIDTH_METERS = 0.75;
    public static final double CHASSIS_LENGTH_METERS = 0.75;
    public static final double BUMPERS_THICKNESS_METERS = 0.06;

    // WHEEL_PERIMETER = Math.PI * 0.09 -> diameter = 0.09 m
    public static final double WHEEL_DIAMETER_METERS = 0.09;
    public static final double WHEEL_CIRCUMFERENCE_METERS = Math.PI * WHEEL_DIAMETER_METERS;

    // SwerveConsts uses 1 / 6.75 and 1 / 12.8; DriveConstants stores reduction factors (motor turns per output turn)
    public static final double MK4_DRIVE_GEAR_RATIO = 6.75;
    public static final double MK4_STEER_GEAR_RATIO = 12.8;

    public static final Translation2d[] MODULE_TRANSLATIONS = {
        new Translation2d(-CHASSIS_WIDTH_METERS / 2.0, CHASSIS_LENGTH_METERS / 2.0),  // FrontLeft (TL)
        new Translation2d(CHASSIS_WIDTH_METERS / 2.0, CHASSIS_LENGTH_METERS / 2.0),   // FrontRight (TR)
        new Translation2d(-CHASSIS_WIDTH_METERS / 2.0, -CHASSIS_LENGTH_METERS / 2.0), // RearLeft (DL)
        new Translation2d(CHASSIS_WIDTH_METERS / 2.0, -CHASSIS_LENGTH_METERS / 2.0)   // RearRight (DR)
    };

    public static final SwerveDriveKinematics SWERVE_KINEMATICS =
            new SwerveDriveKinematics(MODULE_TRANSLATIONS);

    // ==================== Speeds, Limits & Hold Thresholds ====================

    public static final double MAX_MODULE_SPEED_MPS = 4.0; // Mapped from MAX_TURBO_DRIVE_SPEED
    public static final double MAX_TELEOP_SPEED_MPS = 2.6; // Mapped from MAX_NORMAL_DRIVE_SPEED
    public static final double MAX_SLOW_DRIVE_SPEED_MPS = 0.45;
    public static final double MIN_SPEED_MPS = 0.0;
    public static final double MAX_TELEOP_ANGULAR_RAD_PER_SEC = Units.degreesToRadians(180.0);

    public static final double DEADBAND_PERCENT = 0.02; // Unknown in SwerveConsts
    public static final double MAX_TRANSLATION_SLEW_RATE_MPS_PER_SEC = 6.0; // Unknown in SwerveConsts
    public static final double MAX_ROTATION_SLEW_RATE_RAD_PER_SEC2 = 25.0; // Unknown in SwerveConsts
    public static final double ZERO_VELOCITY_HOLD_THRESHOLD_MPS = 0.05; // Unknown in SwerveConsts
    public static final double ZERO_VELOCITY_HOLD_ANGULAR_THRESHOLD_RAD_PER_SEC = 0.05; // Unknown in SwerveConsts

    // ==================== Current Limits & Power ====================

    public static final double VOLTAGE_COMPENSATION_NOMINAL_VOLTS = 12; // Unknown in SwerveConsts
    public static final double DRIVE_STATOR_CURRENT_LIMIT_AMPS = 80.0; // Unknown in SwerveConsts
    public static final boolean ENABLE_DRIVE_STATOR_CURRENT_LIMIT = true; // Unknown in SwerveConsts
    public static final double DRIVE_SUPPLY_CURRENT_LIMIT_AMPS = 40.0; // Unknown in SwerveConsts
    public static final boolean ENABLE_DRIVE_SUPPLY_CURRENT_LIMIT = true; // Unknown in SwerveConsts
    public static final int STEER_SMART_CURRENT_LIMIT_AMPS = 20; // Unknown in SwerveConsts

    // ==================== Control Gains ====================

    public static final double DRIVE_KP = 0.1;
    public static final double DRIVE_KI = 0.0;
    public static final double DRIVE_KD = 0.0;
    public static final double DRIVE_KS_VOLTS = 0.15;
    public static final double DRIVE_KV_VOLT_SEC_PER_METER = 1.0 / 8.5;
    public static final double DRIVE_KA_VOLT_SEC2_PER_METER = 0.0; // Unknown in SwerveConsts

    public static final double STEER_KP = 0.01;
    public static final double STEER_KI = 0.0;
    public static final double STEER_KD = 0.0;

    public static final double PATH_ROTATION_KP = 0.0; // Unknown in SwerveConsts
    public static final double PATH_ROTATION_KI = 0.0; // Unknown in SwerveConsts
    public static final double PATH_ROTATION_KD = 0.0; // Unknown in SwerveConsts
    public static final double PATH_HEADING_TOLERANCE_RAD = 0.0; // Unknown in SwerveConsts

    // ==================== Odometry & Vision Guards ====================

    public static final double ODOMETRY_STATE_STD_DEV_X_METERS = 0.05; // Unknown in SwerveConsts
    public static final double ODOMETRY_STATE_STD_DEV_Y_METERS = 0.05; // Unknown in SwerveConsts
    public static final double ODOMETRY_STATE_STD_DEV_THETA_RAD = 0.05; // Unknown in SwerveConsts

    public static final double VISION_MAX_AMBIGUITY = 0.0; // Unknown in SwerveConsts
    public static final double VISION_MAX_POSE_JUMP_METERS = 0.0; // Unknown in SwerveConsts
    public static final double PATH_TRANSLATION_KI = 0;
    public static final double PATH_TRANSLATION_KP = 0;
    public static final double PATH_TRANSLATION_KD = 0;
}