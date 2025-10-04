package frc.robot.commands.autonomous.Autos;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LauncherSubsystem;

public class ShootAutonomous extends Command {

    // Subsystems
    private final LauncherSubsystem m_launcherSubsystem;
    private final IntakeSubsystem m_intakeSubsystem;

    private final double m_delaySeconds;
    private final double m_initialCommandStartTime;

    private double m_initialLaunchTime;
    private boolean m_isFinished;
    
    /**
     * Runs Shot motors to speed them up properly, whilst angling the Shooter and Intake to the correct angle.
     */
    public ShootAutonomous(LauncherSubsystem launcherSubsystem, IntakeSubsystem intakeSubsystem) {
        // Use addRequirements() here to declare subsystem dependencies
        m_launcherSubsystem = launcherSubsystem;
        m_intakeSubsystem = intakeSubsystem;

        m_delaySeconds = 0;
        m_initialCommandStartTime = Timer.getFPGATimestamp();
        
        addRequirements(m_launcherSubsystem, m_intakeSubsystem);
    }

    /**
     * Method Overload to allow for a Timer before the Shot Motors start ramping up.
     * @param launcherSubsystem
     * @param intakeSubsystem
     */
    public ShootAutonomous(LauncherSubsystem launcherSubsystem, IntakeSubsystem intakeSubsystem, double delaySeconds) {
        // Use addRequirements() here to declare subsystem dependencies
        m_launcherSubsystem = launcherSubsystem;
        m_intakeSubsystem = intakeSubsystem;

        m_delaySeconds = delaySeconds;
        m_initialCommandStartTime = Timer.getFPGATimestamp();
        
        addRequirements(m_launcherSubsystem, m_intakeSubsystem);
    }
    
    // Called when the command is initially scheduled.
    @Override
    public void initialize() {
        m_initialLaunchTime = 0;
        m_isFinished = false;
    }
    
    // Called every time the scheduler runs while the command is scheduled.
    @Override
    public void execute() {
        double seconds = Timer.getFPGATimestamp() - m_initialCommandStartTime;

        // Angle Intake to Shooter.
        if (!m_intakeSubsystem.atLauncher()) m_intakeSubsystem.angleUp();
        else m_intakeSubsystem.stopAngularMotor();

        // Once Intake is at the Shooter, shoot Node.
        if (m_intakeSubsystem.atLauncher() && m_initialLaunchTime == 0) {
            m_initialLaunchTime = seconds;
            m_intakeSubsystem.feed();

        // Once over a Second has passed since firing, end the command.
        } else if (m_intakeSubsystem.atLauncher() && Math.abs(m_initialLaunchTime - seconds) > 1.5) {
            m_isFinished = true;
        }

        // Run Shot Motors.
        if (seconds >= m_delaySeconds) {
            m_launcherSubsystem.setShooterSpeedsDifferential();
        }
    }
    
    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
        m_intakeSubsystem.stopAngularMotor();
        m_intakeSubsystem.stopIntakeMotor();
        m_launcherSubsystem.stopAngularMotors();
        m_launcherSubsystem.stopShotMotors();
    }
    
    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}
