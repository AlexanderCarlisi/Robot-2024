package frc.robot.commands.autonomous.Autos;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

public class DriveAndIntakeAuto extends Command {

    private final DrivetrainSubsystem m_drivetrainSubsystem;
    private final IntakeSubsystem m_intakeSubsystem;

    private final PIDController m_PIDController = new PIDController(0.5, 0, 0);
    private final double m_tolerance = 0.1;
    private final double m_maxSpeed = 0.1;

    private final double m_distance;
    private double m_initialDistance;
    private double m_currentDistance;

    /**
     * Creates a new DriveToCommand.
     *
     * @param drivetrainSubsystem The subsystem used by this command.
     * @param distance The distance to drive.
     */
    public DriveAndIntakeAuto(DrivetrainSubsystem drivetrainSubsystem, IntakeSubsystem intakeSubsystem, double distance) {
        // Use addRequirements() here to declare subsystem dependencies
        m_drivetrainSubsystem = drivetrainSubsystem;
        m_intakeSubsystem = intakeSubsystem;
        m_distance = distance;

        addRequirements(m_drivetrainSubsystem);
    }
    
    // Called when the command is initially scheduled.
    @Override
    public void initialize() {
        m_initialDistance = m_drivetrainSubsystem.m_encoderBackRightDistance;
        m_PIDController.setSetpoint(m_initialDistance + m_distance);
        m_PIDController.setTolerance(m_tolerance);
    }
    
    // Called every time the scheduler runs while the command is scheduled.
    @Override
    public void execute() {
        m_currentDistance = m_drivetrainSubsystem.m_encoderBackRightDistance;
        double output = m_PIDController.calculate(m_currentDistance);
        output = MathUtil.clamp(output, -m_maxSpeed, m_maxSpeed);
        m_drivetrainSubsystem.mecanumDrive(output, 0, 0);

        m_intakeSubsystem.intake();
    }
    
    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
        m_drivetrainSubsystem.mecanumDrive(0, 0, 0);
        m_intakeSubsystem.stopIntakeMotor();
    }
    
    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
        return m_PIDController.atSetpoint();
    }
    
}
