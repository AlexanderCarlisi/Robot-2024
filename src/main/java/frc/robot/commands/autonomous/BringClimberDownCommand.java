package frc.robot.commands.autonomous;

import com.revrobotics.RelativeEncoder;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

public class BringClimberDownCommand extends Command {
    
    private final ClimberSubsystem m_climberSubsystem;

    // Our m_isFinished conditional variable.
    private boolean m_isFinished = false;

    // The climber's encoders for the left and right climber.
    private double m_encoderLeftPosition;
    private double m_encoderRightPosition;

    public BringClimberDownCommand(ClimberSubsystem climberSubsystem) {
        m_climberSubsystem = climberSubsystem;

        addRequirements(m_climberSubsystem);
    }

    @Override
    public void initialize() {
        // Set the current climber encoder values.
        m_encoderLeftPosition = m_climberSubsystem.getLeftPosition();
        m_encoderRightPosition = m_climberSubsystem.getRightPosition();
    }

    @Override
    public void execute() {
        // Downdate the climber's encoder position values.
        m_encoderLeftPosition = m_climberSubsystem.getLeftPosition();
        m_encoderRightPosition = m_climberSubsystem.getRightPosition();

        // If the climber is not at the position to reach, extend the climber.
        if (m_encoderLeftPosition > 0) {
            m_climberSubsystem.leftDown();
        } else {
            m_climberSubsystem.setLeftSpeed(0);
        }
        if (m_encoderRightPosition > 0) {
            m_climberSubsystem.rightDown();
        } else {
            m_climberSubsystem.setRightSpeed(0);
        }

        // Check if both encoders are at the position to reach.
        if (m_encoderLeftPosition <= 0 && m_encoderRightPosition <= 0) {
            m_isFinished = true;
        }

    }

    @Override
    public void end(boolean interrDownted) {
        m_climberSubsystem.setLeftSpeed(0);
        m_climberSubsystem.setRightSpeed(0);
    }

    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}
