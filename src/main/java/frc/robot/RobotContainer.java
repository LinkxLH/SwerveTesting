package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Commands.Swerve.HeadingLockDriveCommand;
import frc.robot.Commands.Swerve.PoseLockDriveCommand;
import frc.robot.Commands.Swerve.TeleopDriveCommand;
import frc.robot.Subsystems.Swerve.SwerveDrive;
import java.util.concurrent.atomic.AtomicReference;

public class RobotContainer {

    private static final int CHASSIS_CONTROLLER_PORT = 0;

    private final CommandXboxController m_chassisController =
            new CommandXboxController(CHASSIS_CONTROLLER_PORT);
    private final SwerveDrive m_swerveDrive = SwerveDrive.getInstance();

    private final AtomicReference<Rotation2d> m_lockedHeading =
            new AtomicReference<>(new Rotation2d());

    public RobotContainer() {
        configureDefaultCommands();
        configureBindings();
    }

    private void configureDefaultCommands() {
        TeleopDriveCommand defaultTeleopCommand = new TeleopDriveCommand(
                () -> -m_chassisController.getLeftY(),
                () -> -m_chassisController.getLeftX(),
                () -> -m_chassisController.getRightX(),
                () -> true,
                true);

        m_swerveDrive.setDefaultCommand(defaultTeleopCommand);
    }

    private void configureBindings() {
        Pose2d target = new Pose2d(3.0, 0.0, new Rotation2d()); // example point

        m_chassisController.y().whileTrue(new PoseLockDriveCommand(
                () -> -m_chassisController.getLeftY(),
                () -> -m_chassisController.getLeftX(),
                () -> target,
                true));

        HeadingLockDriveCommand headingLockCommand = new HeadingLockDriveCommand(
                () -> -m_chassisController.getLeftY(),
                () -> -m_chassisController.getLeftX(),
                m_lockedHeading::get,
                true);

        m_chassisController.x().onTrue(m_swerveDrive.runOnce(
                () -> m_lockedHeading.set(m_swerveDrive.getPose().getRotation())))
                .whileTrue(headingLockCommand);
    }

    public Command getAutonomousCommand() {
        return null;
    }
}