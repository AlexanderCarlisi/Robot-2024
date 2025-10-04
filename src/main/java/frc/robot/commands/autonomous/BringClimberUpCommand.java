package frc.robot.commands.autonomous;

import com.revrobotics.RelativeEncoder;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

public class BringClimberUpCommand extends Command {
    
    private final ClimberSubsystem m_climberSubsystem;

    // Our m_isFinished conditional variable.
    private boolean m_isFinished = false;

    // The climber's encoders for the left and right climber.
    private double m_encoderLeftPosition;
    private double m_encoderRightPosition;

    // The position to extend to.
    private double m_positionToReach;

    public BringClimberUpCommand(ClimberSubsystem climberSubsystem) {
        m_climberSubsystem = climberSubsystem;

        addRequirements(m_climberSubsystem);
    }

    @Override
    public void initialize() {
        // Set the current climber encoder values.
        m_encoderLeftPosition = m_climberSubsystem.getLeftPosition();
        m_encoderRightPosition = m_climberSubsystem.getRightPosition();

        // Set the position to reach.
        m_positionToReach = Constants.ClimberConstants.kClimberClimbDistance;

    }

    @Override
    public void execute() {
        // Update the climber's encoder position values.
        m_encoderLeftPosition = m_climberSubsystem.getLeftPosition();
        m_encoderRightPosition = m_climberSubsystem.getRightPosition();

        // If the climber is not at the position to reach, extend the climber.
        if (m_encoderLeftPosition < m_positionToReach) {
            m_climberSubsystem.leftUp();
        } else {
            m_climberSubsystem.setLeftSpeed(0);
        }
        if (m_encoderRightPosition < m_positionToReach) {
            m_climberSubsystem.rightUp();
        } else {
            m_climberSubsystem.setRightSpeed(0);
        }

        // Check if both encoders are at the position to reach.
        if (m_encoderLeftPosition >= m_positionToReach && m_encoderRightPosition >= m_positionToReach) {
            m_isFinished = true;
        }

    }

    @Override
    public void end(boolean interrupted) {
        m_climberSubsystem.setLeftSpeed(0);
        m_climberSubsystem.setRightSpeed(0);
    }

    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}
