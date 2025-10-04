// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.commands.autonomous;

import javax.swing.plaf.basic.BasicInternalFrameTitlePane.SystemMenuBar;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LauncherSubsystem;

/** Sets subysystems in intended states for when rotating a set angle. */
public class AdjustLauncherAngleCommand extends Command {
    
    private final LauncherSubsystem m_launcherSubsystem;
    private final PIDController m_launcherController = new PIDController(0.1, 0, 0);
    
    private final double m_maxSpeed = 0.15;
    
    /**
    * Initialize Shoot Command
    */
    public AdjustLauncherAngleCommand(LauncherSubsystem launcherSubsystem) {
        m_launcherSubsystem = launcherSubsystem;
    }
    
    /** Initializes the command. */
    @Override
    public void initialize() {}
    
    /** Runs periodically while the command is scheduled. */
    @Override
    public void execute() {
        if (m_launcherSubsystem.getAutoAdjust()) {
            // Get PID Output
            double output = m_launcherController.calculate(m_launcherSubsystem.getLauncherAngle(), m_launcherSubsystem.getDesiredLauncherAngle());
            // Clamp speed down to MaxSpeed
            output = MathUtil.clamp(output, -m_maxSpeed, m_maxSpeed);
            // Spin the Motor.
            m_launcherSubsystem.setAngularSpeed(-output);
        }
    }
    
    @Override
    public void end(boolean interrupted) {
        m_launcherSubsystem.stopAngularMotors();
    }
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return false;
    }
}
