package frc.robot.commands.autonomous;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.LauncherSubsystem;

public class LauncherToDesiredCommand extends Command{

    private final LauncherSubsystem m_launcherSubsystem;
    private final PIDController m_launcherController = new PIDController(0.1, 0, 0);

    public LauncherToDesiredCommand(LauncherSubsystem launcherSubsystem) {
        m_launcherSubsystem = launcherSubsystem;
    }

    /** Initializes the command. */
    @Override
    public void initialize() {
        m_launcherController.setTolerance(0.1);
    }
    
    /** Runs periodically while the command is scheduled. */
    @Override
    public void execute() {
        // Get PID Output
        double output = m_launcherController.calculate(m_launcherSubsystem.getLauncherAngle(), m_launcherSubsystem.getDesiredLauncherAngle());
        // Clamp speed down to MaxSpeed
        output = MathUtil.clamp(output, -0.15, 0.15);
        // Spin the Motor.
        m_launcherSubsystem.setAngularSpeed(-output);
    }
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return m_launcherController.atSetpoint();
    }
}
