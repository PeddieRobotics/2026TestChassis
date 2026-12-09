package frc.robot.utils;

import edu.wpi.first.wpilibj.PS4Controller;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.math.geometry.Translation2d;

import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.commands.LockDrivetrain;
import frc.robot.commands.WheelRadiusCharacterization;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Limelight;
import frc.robot.subsystems.LimelightBack;
import frc.robot.subsystems.LimelightLeft;
import frc.robot.subsystems.LimelightRight;
import frc.robot.utils.Constants.DriveConstants;

public class DriverOI {
    private static DriverOI driverOI;
    private PS4Controller controller;

    public DriverOI() {
        controller = new PS4Controller(0);

        Trigger psButton = new JoystickButton(controller, PS4Controller.Button.kPS.value);
        psButton.onTrue(new InstantCommand(() -> Drivetrain.getInstance().setGyro(0)));

        Trigger circle = new JoystickButton(controller, PS4Controller.Button.kCircle.value);
        circle.onTrue(new WheelRadiusCharacterization());

        // DO NOT BIND: USED FOR ROTATION OF DRIVETRAIN
        @SuppressWarnings("unused")
        Trigger L2Trigger = new JoystickButton(controller, PS4Controller.Button.kL2.value);
        // DO NOT BIND: USED FOR ROTATION OF DRIVETRAIN
        @SuppressWarnings("unused")
        Trigger R2Trigger = new JoystickButton(controller, PS4Controller.Button.kR2.value);

    }

    public static DriverOI getInstance() {
        if (driverOI == null)
            driverOI = new DriverOI();
        return driverOI;
    }

    public double getForward() {
        double val = -controller.getRawAxis(PS4Controller.Axis.kLeftY.value);
        return Math.abs(val) < 0.1 ? 0 : val;
    }

    public double getRightForward() {
        double val = -controller.getRawAxis(PS4Controller.Axis.kRightY.value);
        return Math.abs(val) < 0.1 ? 0 : val;
    }

    public double getStrafe() {
        double val = -controller.getRawAxis(PS4Controller.Axis.kLeftX.value);
        return Math.abs(val) < 0.1 ? 0 : val;
    }

    public Translation2d getSwerveTranslation() {
        double xSpeed = getForward();
        double ySpeed = getStrafe();
        
        if (xSpeed == 0 && ySpeed == 0)
            return new Translation2d(0, 0);

        double xSpeedCommanded;
        double ySpeedCommanded;

        xSpeedCommanded = xSpeed;
        ySpeedCommanded = ySpeed;

        Translation2d next_translation = new Translation2d(xSpeedCommanded, ySpeedCommanded);

        double norm = next_translation.getNorm();
        if (norm < 0)
            return new Translation2d();
        else {
            Rotation2d deadband_direction = new Rotation2d(next_translation.getX(), next_translation.getY());
            Translation2d deadband_vector = fromPolar(deadband_direction, 0);

            double new_translation_x = next_translation.getX()
                    - (deadband_vector.getX()) / (1 - deadband_vector.getX());
            double new_translation_y = next_translation.getY()
                    - (deadband_vector.getY()) / (1 - deadband_vector.getY());

            next_translation = new Translation2d(
                new_translation_x * DriveConstants.kMaxFloorSpeed,
                new_translation_y * DriveConstants.kMaxFloorSpeed
            );
            
            return next_translation;
        }
    }

    public double getRotation() {
        double rightRotation = controller.getRawAxis(PS4Controller.Axis.kL2.value);
        double leftRotation = controller.getRawAxis(PS4Controller.Axis.kR2.value);

        double combinedRotation = (rightRotation - leftRotation) / 2.0;
        combinedRotation = Math.signum(combinedRotation) * Math.pow(combinedRotation, 2);

        // TODO: convert to rad/s (??? not sure why this is here, but will keep it ???)
        return Math.abs(combinedRotation) < 0.05 ? 0 : combinedRotation * DriveConstants.kMaxRotationSpeed;
    }

    public Translation2d fromPolar(Rotation2d direction, double magnitude) {
        return new Translation2d(direction.getCos() * magnitude, direction.getSin() * magnitude);
    }
}
