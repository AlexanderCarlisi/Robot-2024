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
public class IntakeAngleTimeCommand extends Command {
    
    private final IntakeSubsystem m_intakeSubsystem;
    private final double m_time;
    private double m_initialTime;

    
    /**
    * Initialize Shoot Command
    */
    public IntakeAngleTimeCommand(IntakeSubsystem intakeSubsystem, double timeSeconds) {
        m_intakeSubsystem = intakeSubsystem;
        m_time = timeSeconds;
    }
    
    /** Initializes the command. */
    @Override
    public void initialize() {
        m_initialTime = Timer.getFPGATimestamp();
    }
    
    /** Runs periodically while the command is scheduled. */
    @Override
    public void execute() {
        m_intakeSubsystem.angleDown();
    }
    
    @Override
    public void end(boolean interrupted) {
        m_intakeSubsystem.stopAngularMotor();
    }
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return (Timer.getFPGATimestamp() - m_initialTime) > m_time;
    }
}
