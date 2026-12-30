package frc.robot.Commands.Auto;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Subsystems.Swerve.*;

/**
 * Factory and configuration helpers for PathPlanner {@link AutoBuilder} integration.
 */
public final class AutonIntegration {

    private AutonIntegration() {
        throw new AssertionError("Utility class - do not instantiate");
    }

    public static boolean configurePathPlanner(SwerveDrive drivetrain) {
        if (drivetrain == null) {
            return false;
        }
        if (AutoBuilder.isConfigured()) {
            return true;
        }

        try {
            RobotConfig robotConfig = RobotConfig.fromGUISettings();

            PPHolonomicDriveController controller = new PPHolonomicDriveController(
                    new PIDConstants(
                            DriveConstants.PATH_TRANSLATION_KP,
                            DriveConstants.PATH_TRANSLATION_KI,
                            DriveConstants.PATH_TRANSLATION_KD),
                    new PIDConstants(
                            DriveConstants.PATH_ROTATION_KP,
                            DriveConstants.PATH_ROTATION_KI,
                            DriveConstants.PATH_ROTATION_KD));

            AutoBuilder.configure(
                    drivetrain::getPose,
                    drivetrain::resetPose,
                    drivetrain::getRobotRelativeSpeeds,
                    (speeds, feedforwards) -> drivetrain.driveRobotRelative(speeds, true),
                    controller,
                    robotConfig,
                    AutonIntegration::isRedAlliance,
                    drivetrain);
            return true;
        } catch (Exception exception) {
            DriverStation.reportError(
                    "Failed to configure PathPlanner AutoBuilder: " + exception.getMessage(),
                    exception.getStackTrace());
            return false;
        }
    }

    public static Command createSafeStopCommand(SwerveDrive drivetrain) {
        return Commands.runOnce(drivetrain::stopModules, drivetrain);
    }

    private static boolean isRedAlliance() {
        return DriverStation.getAlliance()
                .filter(alliance -> alliance == DriverStation.Alliance.Red)
                .isPresent();
    }
}