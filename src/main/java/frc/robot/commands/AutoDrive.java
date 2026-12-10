package frc.robot.commands;

//import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
//import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.DriveConstants;
//import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.DriveSubsystem;

public class AutoDrive extends Command{
    DriveSubsystem m_drive;
    double m_x;
    double m_y;
    double m_time;

    public AutoDrive(DriveSubsystem drive, double fwd, double rot){
        m_drive = drive;
        m_x = rot;
        m_y = fwd;

        addRequirements(m_drive);
    }

    @Override
    public void execute(){
        double x = m_y;
      double z = m_x;

      var speeds = DifferentialDrive.arcadeDriveIK(x, z, false);
      
      m_drive.runOpenLoop(
        speeds.left * DriveConstants.kMaxSpeedMetersPerSec * DriveConstants.kVoltPerSpeed, 
        speeds.right * DriveConstants.kMaxSpeedMetersPerSec * DriveConstants.kVoltPerSpeed);       
    }

}