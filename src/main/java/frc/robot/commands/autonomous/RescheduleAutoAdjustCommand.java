// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.commands.autonomous;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LauncherSubsystem;

/** Sets subysystems in intended states for when rotating a set angle. */
public class RescheduleAutoAdjustCommand extends Command {
    
    private final LauncherSubsystem m_launcherSubsystem;
    
    /**
    * Initialize Shoot Command
    */
    public RescheduleAutoAdjustCommand(LauncherSubsystem launcherSubsystem) {
        m_launcherSubsystem = launcherSubsystem;
        
        addRequirements(m_launcherSubsystem);
    }
    
    /** Initializes the command. */
    @Override
    public void initialize() {
        m_launcherSubsystem.rescheduleAutoAdjust();
    }
    
    /** Runs periodically while the command is scheduled. */
    @Override
    public void execute() {}
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return true;
    }
}
