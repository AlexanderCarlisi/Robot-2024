// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.input.F310Controller;
import frc.robot.input.F310Controller.Hand;

/** Sets subysystems in intended states for when rotating a set angle. */
public class SpecialScheduleCommand extends Command {

    private final Command kCommand;
    private final F310Controller kController;
    private final Trigger kButton;

    private boolean m_isFinished;
    
    /**
    */
    public SpecialScheduleCommand(InstantCommand commandToSchedule, F310Controller controller, Trigger button) {
        kCommand = commandToSchedule;
        kController = controller;
        kButton = button;   
    }
    
    /** Initializes the command. */
    @Override
    public void initialize() {
        m_isFinished = false;
        kCommand.schedule();
    }
    
    /** Runs periodically while the command is scheduled. */
    @Override
    public void execute() {
        boolean override = 
            Math.abs(kController.getIntensityX(Hand.kLeft)) > .8 || Math.abs(kController.getIntensityY(Hand.kLeft)) > .8 ||
            Math.abs(kController.getIntensityX(Hand.kRight)) > .8 || Math.abs(kController.getIntensityY(Hand.kRight)) > .8;
        
        boolean buttonNotHeld = !kButton.getAsBoolean();

        m_isFinished = override || buttonNotHeld;
    }
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}
