package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;

public class IntakeToLauncherCommand extends Command {
    
    private final IntakeSubsystem m_intakeSubsystem;

    private double m_startTime;
    private double m_currentTime;
    private final double m_waitTime = 1;

    private boolean m_isFinished;

    public IntakeToLauncherCommand(IntakeSubsystem intakeSubsystem) {
        m_intakeSubsystem = intakeSubsystem;

        addRequirements(m_intakeSubsystem);
    }

    @Override
    public void initialize() {
        m_startTime = Timer.getFPGATimestamp();
    }

    @Override
    public void execute() {
        m_currentTime = Timer.getFPGATimestamp();

        if (m_currentTime - m_startTime < m_waitTime) {
            m_intakeSubsystem.angleUp();
        } else {
            m_isFinished = true;
        }
    }

    @Override
    public void end(boolean interrupted) {
        m_intakeSubsystem.stopAngularMotor();
    }

    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}