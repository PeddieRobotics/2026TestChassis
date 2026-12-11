package frc.robot.commands;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drivetrain;
import frc.robot.utils.Constants.DriveConstants;
import frc.robot.utils.DriverOI;

public class SwerveDriveCommand extends Command {
    private Drivetrain drivetrain;
    private DriverOI driverOI;
    
    public SwerveDriveCommand() {
        drivetrain = Drivetrain.getInstance();
        addRequirements(drivetrain);
        
    }

    @Override
    public void initialize() {
        driverOI = DriverOI.getInstance();
    }
    
    @Override
    public void execute() {
        Translation2d translation = driverOI.getSwerveTranslation();
        SmartDashboard.putNumber("commandedVelocity", driverOI.getSwerveTranslation().getNorm());
        double rotation = driverOI.getRotation();
        drivetrain.drive(translation, rotation, true, null);
        SmartDashboard.putNumber("currentVelocity", drivetrain.getDrivetrainCurrentVelocity());
    }

    @Override
    public void end(boolean interrupted) {}

    @Override
    public boolean isFinished() {
        return false;
    }
}
