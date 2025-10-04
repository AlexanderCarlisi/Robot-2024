// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LauncherSubsystem;

/** Sets subysystems in intended states for when rotating a set angle. */
public class ShootCommand extends Command {

    private final LauncherSubsystem m_launcherSubsystem;
    private final IntakeSubsystem m_intakeSubsystem;

    private double m_initialTimeStamp;
    private boolean m_isFinished;
    
    /**
     * Initialize Shoot Command
    */
    public ShootCommand(LauncherSubsystem launcherSubsystem, IntakeSubsystem intakeSubsystem) {
       m_launcherSubsystem = launcherSubsystem;
       m_intakeSubsystem = intakeSubsystem;

       addRequirements(m_launcherSubsystem, m_intakeSubsystem);
    }
    
    /** Initializes the command. */
    @Override
    public void initialize() {
        m_initialTimeStamp = Timer.getFPGATimestamp();
        m_isFinished = false;
    }
    
    /** Runs periodically while the command is scheduled. */
    @Override
    public void execute() {
        double time = Timer.getFPGATimestamp() - m_initialTimeStamp;
        
        if (time >= 3) { // Stop Motors and End Command
            m_launcherSubsystem.stopShotMotors();
            m_intakeSubsystem.stopIntakeMotor();
            m_isFinished = true;
        }
        else if (time >= 2) { // Once Sped Up Feed to Shoot
            m_launcherSubsystem.setShooterSpeedsDifferential();
            m_intakeSubsystem.feed();

        } else { // Allow time to Speed Up
            m_launcherSubsystem.setShooterSpeedsDifferential();
        }
    }
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}
