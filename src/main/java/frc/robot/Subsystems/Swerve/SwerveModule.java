package frc.robot.Subsystems.Swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * Hardware encapsulation for one SDS MK4 swerve module (Kraken X60/TalonFX drive,
 * NEO/SparkMax steer, and CTRE CANcoder absolute encoder).
 */
public class SwerveModule {

    private final String m_moduleName;
    private final TalonFX m_driveMotor;
    private final SparkMax m_steerMotor;
    private final CANcoder m_cancoder;
    private final RelativeEncoder m_steerEncoder;
    private final SparkClosedLoopController m_steerController;

    private final StatusSignal<Angle> m_drivePositionSignal;
    private final StatusSignal<AngularVelocity> m_driveVelocitySignal;
    private final StatusSignal<Current> m_driveStatorCurrentSignal;
    private final StatusSignal<Voltage> m_driveVoltageSignal;
    private final StatusSignal<Angle> m_cancoderAbsolutePositionSignal;

    private final VelocityVoltage m_driveVelocityRequest = new VelocityVoltage(0.0).withSlot(0);
    private final DutyCycleOut m_driveDutyCycleRequest = new DutyCycleOut(0.0);

    private SwerveModuleState m_desiredState = new SwerveModuleState();
    private StatusCode m_lastDriveStatus = StatusCode.OK;
    private REVLibError m_lastSteerError = REVLibError.kOk;
    private StatusCode m_lastCancoderStatus = StatusCode.OK;

    public SwerveModule(
            String moduleName,
            int moduleIndex,
            int driveCanId,
            int steerCanId,
            int cancoderCanId,
            String canBusName) {
        m_moduleName = moduleName;
        m_driveMotor = new TalonFX(driveCanId, canBusName);
        m_steerMotor = new SparkMax(steerCanId, MotorType.kBrushless);
        m_cancoder = new CANcoder(cancoderCanId, canBusName);

        m_steerEncoder = m_steerMotor.getEncoder();
        m_steerController = m_steerMotor.getClosedLoopController();

        m_drivePositionSignal = m_driveMotor.getPosition(false);
        m_driveVelocitySignal = m_driveMotor.getVelocity(false);
        m_driveStatorCurrentSignal = m_driveMotor.getStatorCurrent(false);
        m_driveVoltageSignal = m_driveMotor.getMotorVoltage(false);
        m_cancoderAbsolutePositionSignal = m_cancoder.getAbsolutePosition(false);

        configureCancoder(moduleIndex);
        configureDriveMotor(moduleIndex);
        configureSteerMotor(moduleIndex);
    }

    private void configureCancoder(int moduleIndex) {
        CANcoderConfiguration cancoderConfig = new CANcoderConfiguration();
        m_lastCancoderStatus = m_cancoder.getConfigurator().apply(cancoderConfig);
        cancoderConfig.MagnetSensor.MagnetOffset =
                DriveConstants.CANCODER_MAGNET_OFFSETS_ROTATIONS[moduleIndex];
        m_cancoder.getConfigurator().apply(cancoderConfig);
    }

    private void configureDriveMotor(int moduleIndex) {
        TalonFXConfiguration driveConfig = new TalonFXConfiguration();
        driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveConfig.MotorOutput.Inverted = DriveConstants.DRIVE_MOTOR_INVERTED[moduleIndex]
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;

        driveConfig.CurrentLimits.StatorCurrentLimit = DriveConstants.DRIVE_STATOR_CURRENT_LIMIT_AMPS;
        driveConfig.CurrentLimits.StatorCurrentLimitEnable =
                DriveConstants.ENABLE_DRIVE_STATOR_CURRENT_LIMIT;
        driveConfig.CurrentLimits.SupplyCurrentLimit = DriveConstants.DRIVE_SUPPLY_CURRENT_LIMIT_AMPS;
        driveConfig.CurrentLimits.SupplyCurrentLimitEnable =
                DriveConstants.ENABLE_DRIVE_SUPPLY_CURRENT_LIMIT;

        driveConfig.Slot0.kP = DriveConstants.DRIVE_KP;
        driveConfig.Slot0.kI = DriveConstants.DRIVE_KI;
        driveConfig.Slot0.kD = DriveConstants.DRIVE_KD;
        driveConfig.Slot0.kS = DriveConstants.DRIVE_KS_VOLTS;
        driveConfig.Slot0.kV = DriveConstants.DRIVE_KV_VOLT_SEC_PER_METER;
        driveConfig.Slot0.kA = DriveConstants.DRIVE_KA_VOLT_SEC2_PER_METER;

        m_lastDriveStatus = m_driveMotor.getConfigurator().apply(driveConfig);
    }

    private void configureSteerMotor(int moduleIndex) {
        SparkMaxConfig steerConfig = new SparkMaxConfig();
        steerConfig
                .inverted(DriveConstants.STEER_MOTOR_INVERTED[moduleIndex])
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(DriveConstants.STEER_SMART_CURRENT_LIMIT_AMPS)
                .voltageCompensation(DriveConstants.VOLTAGE_COMPENSATION_NOMINAL_VOLTS);

        double steerRadiansPerMotorRotation = DriveConstants.MK4_STEER_GEAR_RATIO > 0.0
                ? (2.0 * Math.PI) / DriveConstants.MK4_STEER_GEAR_RATIO
                : 0.0;
        steerConfig.encoder
                .positionConversionFactor(steerRadiansPerMotorRotation)
                .velocityConversionFactor(steerRadiansPerMotorRotation / 60.0);

        steerConfig.closedLoop
                .pid(DriveConstants.STEER_KP, DriveConstants.STEER_KI, DriveConstants.STEER_KD)
                .positionWrappingEnabled(true)
                .positionWrappingInputRange(-Math.PI, Math.PI); 

        m_lastSteerError = m_steerMotor.configure(
                steerConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    public BaseStatusSignal[] getPhoenixSignals() {
        return new BaseStatusSignal[] {
            m_drivePositionSignal,
            m_driveVelocitySignal,
            m_driveStatorCurrentSignal,
            m_driveVoltageSignal,
            m_cancoderAbsolutePositionSignal
        };
    }

    public void setDesiredState(SwerveModuleState desiredState, boolean closedLoopDrive) {
        if (desiredState == null) {
            stop();
            return;
        }
        Rotation2d currentAngle = getSteerAngle();
        SwerveModuleState optimizedState = new SwerveModuleState(
                desiredState.speedMetersPerSecond, desiredState.angle);
        optimizedState.optimize(currentAngle);
        m_desiredState = optimizedState;

        m_lastSteerError = m_steerController.setSetpoint(
                optimizedState.angle.getRadians(), ControlType.kPosition);

        if (closedLoopDrive && DriveConstants.MK4_DRIVE_GEAR_RATIO > 0.0
                && DriveConstants.WHEEL_CIRCUMFERENCE_METERS > 0.0) {
            double wheelRotationsPerSecond =
                    optimizedState.speedMetersPerSecond / DriveConstants.WHEEL_CIRCUMFERENCE_METERS;
            double motorRotationsPerSecond =
                    wheelRotationsPerSecond * DriveConstants.MK4_DRIVE_GEAR_RATIO;
            m_lastDriveStatus = m_driveMotor.setControl(
                    m_driveVelocityRequest.withVelocity(motorRotationsPerSecond));
        } else {
            double dutyCycle = DriveConstants.MAX_MODULE_SPEED_MPS > 0.0
                    ? optimizedState.speedMetersPerSecond / DriveConstants.MAX_MODULE_SPEED_MPS
                    : 0.0;
            m_lastDriveStatus = m_driveMotor.setControl(
                    m_driveDutyCycleRequest.withOutput(dutyCycle));
        }
    }

    public void stop() {
        m_desiredState = new SwerveModuleState(0.0, getSteerAngle());
        m_lastDriveStatus = m_driveMotor.setControl(m_driveDutyCycleRequest.withOutput(0.0));
        m_steerMotor.stopMotor();
    }

    public void setDriveVoltage(double volts) {
        m_driveMotor.setVoltage(volts);
    }

    public void syncSteerEncoderToAbsolute() {
        m_cancoderAbsolutePositionSignal.waitForUpdate(0.25);
        m_steerEncoder.setPosition(getAbsoluteAngle().getRadians());
    }
    public Rotation2d getAbsoluteAngle() {
        double rotations = m_cancoderAbsolutePositionSignal.getValueAsDouble();
        if (!Double.isFinite(rotations)) {
            return new Rotation2d();
        }
        return Rotation2d.fromRotations(rotations);
    }

    public Rotation2d getSteerAngle() {
        double angleRadians = m_steerEncoder.getPosition();
        if (!Double.isFinite(angleRadians)) {
            return getAbsoluteAngle();
        }
        return new Rotation2d(angleRadians);
    }

    public double getDriveDistanceMeters() {
        if (DriveConstants.MK4_DRIVE_GEAR_RATIO <= 0.0
                || DriveConstants.WHEEL_CIRCUMFERENCE_METERS <= 0.0) {
            return 0.0;
        }
        double motorRotations = m_drivePositionSignal.getValueAsDouble();
        double wheelRotations = motorRotations / DriveConstants.MK4_DRIVE_GEAR_RATIO;
        return wheelRotations * DriveConstants.WHEEL_CIRCUMFERENCE_METERS;
    }

    public double getDriveVelocityMetersPerSecond() {
        if (DriveConstants.MK4_DRIVE_GEAR_RATIO <= 0.0
                || DriveConstants.WHEEL_CIRCUMFERENCE_METERS <= 0.0) {
            return 0.0;
        }
        double motorRotationsPerSec = m_driveVelocitySignal.getValueAsDouble();
        double wheelRotationsPerSec = motorRotationsPerSec / DriveConstants.MK4_DRIVE_GEAR_RATIO;
        return wheelRotationsPerSec * DriveConstants.WHEEL_CIRCUMFERENCE_METERS;
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getDriveDistanceMeters(), getSteerAngle());
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocityMetersPerSecond(), getSteerAngle());
    }

    public SwerveModuleState getDesiredState() {
        return m_desiredState;
    }

    public double getCurrentDrawAmperes() {
        double driveCurrent = m_driveStatorCurrentSignal.getValueAsDouble();
        double steerCurrent = m_steerMotor.getOutputCurrent();
        return (Double.isFinite(driveCurrent) ? driveCurrent : 0.0)
                + (Double.isFinite(steerCurrent) ? steerCurrent : 0.0);
    }

    public double getDriveVoltage() {
        return m_driveVoltageSignal.getValueAsDouble();
    }

    public boolean hasHealthyCanSignals() {
        boolean phoenixOk = m_lastDriveStatus.isOK()
                && m_drivePositionSignal.getStatus().isOK()
                && m_driveVelocitySignal.getStatus().isOK()
                && m_cancoderAbsolutePositionSignal.getStatus().isOK();
        boolean revOk = m_lastSteerError == REVLibError.kOk
                && m_steerMotor.getLastError() == REVLibError.kOk;
        return phoenixOk && revOk;
    }

    public String getModuleName() {
        return m_moduleName;
    }

    public void publishDebug(){
        SmartDashboard.putNumber("Drive/" + getModuleName() + "/desiredSteerAngle", m_desiredState.angle.getDegrees());
        SmartDashboard.putNumber("Drive/" + getModuleName() + "/desiredDriveSpeed", m_desiredState.speedMetersPerSecond);
    }
}