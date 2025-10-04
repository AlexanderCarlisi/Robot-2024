package frc.robot.commands.autonomous;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.LimelightHelpers;
import frc.robot.Constants.LimelightConstants;
import frc.robot.subsystems.DrivetrainSubsystem;

public class AlignToNoteCommand extends Command {

    /** Swerve Subsystem to Align to the Note. */
    private final DrivetrainSubsystem m_drivetrainSubsystem;

    /** PID Controller to Align to the Note. */
    private final PIDController m_pidController = new PIDController(0.1, 0.0, 0.0);

    /** Tolerance for the X value returned by the Limelight. */
    private static final double m_txTolerance = 0.1;

    /** Value currently being read from the Limelight. */
    private double m_tx;

    /** If the command has finished. */
    private boolean m_isFinished;


    public AlignToNoteCommand(DrivetrainSubsystem drivetrainSubsystem) {
        m_drivetrainSubsystem = drivetrainSubsystem;

        // Use addRequirements() here to declare subsystem dependencies.
        addRequirements(m_drivetrainSubsystem);
    }

    // Called when the command is initially scheduled.
    @Override
    public void initialize() {
        LimelightHelpers.setPipelineIndex(LimelightConstants.INTAKE_NAME, LimelightConstants.kNeuralPipeline);
        m_tx = LimelightHelpers.getTX(LimelightConstants.INTAKE_NAME);
        m_isFinished = false;
        m_pidController.setTolerance(m_txTolerance);
    }

    // Called every time the scheduler runs while the command is scheduled.
    @Override
    public void execute() {
        m_tx = LimelightHelpers.getTX(LimelightConstants.INTAKE_NAME);
        double output = -m_pidController.calculate(m_tx, 0.0);

        m_drivetrainSubsystem.mecanumDrive(0, 0, output);

        if (m_pidController.atSetpoint()) m_isFinished = true;
    }

    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
        m_drivetrainSubsystem.mecanumDrive(0, 0, 0);
    }

    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
    
}
