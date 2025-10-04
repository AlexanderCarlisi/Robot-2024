// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.IntakeSubsystem;

/** Sets subysystems in intended states for when rotating a set angle. */
public class FeedCommand extends Command {

    private final IntakeSubsystem m_intakeSubsystem;

    private double m_initialTimeStamp;
    private boolean m_isFinished;
    
    /**
     * Initialize Shoot Command
    */
    public FeedCommand(IntakeSubsystem intakeSubsystem) {
       m_intakeSubsystem = intakeSubsystem;

       addRequirements(m_intakeSubsystem);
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

        // Feed for 1 second then set isFinished to true.
        if (time <= 1) {
            m_intakeSubsystem.feed();
        } else {
            m_intakeSubsystem.stopIntakeMotor();
            m_isFinished = true;
        }
    }
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}
