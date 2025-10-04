package frc.robot.commands.autonomous.Autos;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;

public class IntakeAuto extends Command {

    private final IntakeSubsystem m_intakeSubsystem;

    private final double m_timeSeconds;
    private final double m_initialTime;

    /**
     * Brings the Intake to the Ground, and then Intakes intil the time is up.
     * @param intakeSubsystem
     * @param timeSeconds
     */
    public IntakeAuto(IntakeSubsystem intakeSubsystem, double timeSeconds) {
        // Use addRequirements() here to declare subsystem dependencies.
        m_intakeSubsystem = intakeSubsystem;
        m_timeSeconds = timeSeconds;
        m_initialTime = Timer.getFPGATimestamp();

        addRequirements(m_intakeSubsystem);
    }

    // Called when the command is initially scheduled.
    @Override
    public void initialize() {}

    // Called every time the scheduler runs while the command is scheduled.
    @Override
    public void execute() {
        //if (!m_intakeSubsystem.atGround()) m_intakeSubsystem.angleDown();
        //else {
            m_intakeSubsystem.stopAngularMotor();
            m_intakeSubsystem.intake();
        //}
    }

    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
        m_intakeSubsystem.stopIntakeMotor();
        m_intakeSubsystem.stopAngularMotor();
    }

    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
        return Timer.getFPGATimestamp() - m_initialTime >= m_timeSeconds;
    }
}
