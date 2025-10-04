// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.RoboRIO.CAN;
import frc.robot.Constants.RoboRIO.DIO;

import com.revrobotics.CANSparkMax;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.CANSparkLowLevel.MotorType;


/**
* Launcher Subsystem, Spin Talon Motors to shoot notes and spin neo (sparks) to adjust shot angle.
*/
public class IntakeSubsystem extends SubsystemBase {
    /** SparkMax Neo Intake Motor. */
    private final CANSparkMax m_motorIntake = new CANSparkMax(CAN.kPortMotorIntakeWheel, MotorType.kBrushless);
    
    /** SparkMax Neo Angular Motor. */
    private final CANSparkMax m_motorIntakeAngle = new CANSparkMax(CAN.kPortMotorIntakeAngle, MotorType.kBrushless);
    
    /** Integrated Encoder for the Angular Neo. */
    private final RelativeEncoder m_encoderIntake = m_motorIntakeAngle.getEncoder();

    // Shuffleboard
    private final ShuffleboardTab m_intakeTab = Shuffleboard.getTab("Intake");
    private final GenericEntry m_entryAutoAdjust = m_intakeTab.add("INTAKE: Auto Adjust", false).getEntry();
    private final GenericEntry m_entryResetEncoder = m_intakeTab.add("INTAKE: Reset Encoder", false).getEntry();
    private final GenericEntry m_entryFeedSpeed = m_intakeTab.add("INTAKE: Feed Speed", 1).getEntry();
    private final GenericEntry m_entryIntakeSpeed = m_intakeTab.add("INTAKE: Intake Speed", -.15).getEntry();
    private final GenericEntry m_entryIntakeTemp = m_intakeTab.add("INTAKE: Intake Temp", 0).getEntry();
    private final GenericEntry m_entryIntakeAngularTemp = m_intakeTab.add("INTAKE: Intake Angular Temp", 0).getEntry();
    private final GenericEntry m_entryIntakeAngle = m_intakeTab.add("INTAKE: Current Angle", 0).getEntry();

    /** Absolute Encoder for the Intake Angle. */
    private final DutyCycleEncoder m_absoluteEncoder = new DutyCycleEncoder(DIO.kPortAbsoluteEncoderIntake);

    private boolean m_setInitialPosition = false;
    
    /**
    * Initializes the Intake Subsystem
    */
    public IntakeSubsystem() {
        m_motorIntakeAngle.setInverted(true);
        m_encoderIntake.setPosition(0);
    }
    
    /** Runs continuously as the subsystem is scheduled. */
    @Override
    public void periodic() {
        // Update Temperature readings to the Dashboard.
        m_entryIntakeTemp.setDouble(getIntakeTemperature());
        m_entryIntakeAngularTemp.setDouble(getAngularTemperature());
        
        // Update current Angle to the Dasboard.
        m_entryIntakeAngle.setDouble(getAbsoluteAngle());
        
        // Check button to reset encoder.
        if (m_entryResetEncoder.getBoolean(false)) {
            m_absoluteEncoder.reset();
            m_entryResetEncoder.setBoolean(false); // Toogle Button
        }

        // Set Neo Encoder to Absolute Position on start
        // if (DriverStation.isEnabled() && !m_setInitialPosition) {
        //     m_encoderIntake.setPosition(convertAbsAngleToNeoPos());
        // }
    }
    
    /**
    * Set the speed of the Intake Motor
    * @param speed : double value from -1 to 1P
    */
    public void setIntakeSpeed(double speed) {
        m_motorIntake.set(speed);
    }
    
    /**
    * Returns double from the FeedSpeed entry.
    */
    public double getFeedSpeed() {
        return m_entryFeedSpeed.getDouble(-0.7);
    }
    
    /**
    * Returns double from the IntakeSpeed Entry.
    */
    public double getIntakeSpeed() {
        return m_entryIntakeSpeed.getDouble(0.3);
    }
    
    /** 
    * Set the speed of the intake's angle adjustment motors
    * @param speed : double value from -1 to 1
    */
    public void setAngularSpeed(double speed) {
        m_motorIntakeAngle.set(speed);
    }
    
    /** Get the temperature of the angle adjustment motor */
    public double getAngularTemperature() {
        // Return the greater of the two motor temperatures and convert to Fareinheit
        return (m_motorIntakeAngle.getMotorTemperature() * 9 / 5 + 32);
    }
    
    /** Get the temperature of the shooter adjustment motors */
    public double getIntakeTemperature() {
        // Return the greater of the two motor temperatures and convert to Fareinheit
        return (m_motorIntake.getMotorTemperature() * 9 / 5 + 32);
    }
    
    /** Slightly push the intake upwards */
    public void angleUp() {
        setAngularSpeed(-0.8);
    }
    
    /** Slightly push the intake downwards */
    public void angleDown() {
        setAngularSpeed(0.8);
    }
    
    /** Toogle Auto Adjust */
    public void toogleAutoAdjust() {
        m_entryAutoAdjust.setBoolean(!m_entryAutoAdjust.getBoolean(false));
    }
    
    /** Get current Intake Angular Angle. */
    public double getIntakeAngle() {
        return m_encoderIntake.getPosition() * 360;
    }
    
    /**
    * Stops the Intake Motor.
    */
    public void stopIntakeMotor() {
        m_motorIntake.set(0);
    }
    
    /**
    * Stops the Angular Motor.
    */
    public void stopAngularMotor() {
        m_motorIntakeAngle.set(0);
    }
    
    /**
    * Spins the Intake Motor to Feed.
    */
    public void feed() {
        m_motorIntake.set(getFeedSpeed());
    }
    
    /**
    * Spins the Intake Motor to Intake.
    */
    public void intake() {
        m_motorIntake.set(getIntakeSpeed());
    }
    
    // /** 
    // * Check to see for a current spike in the intake angler to know if it hit the lowest point to pick up a note.
    // */
    // public boolean currentSpike() {
    //     double spikeThreshold = RobotController.getBatteryVoltage() * 2.2;
    //     m_entryThreshold.setDouble(spikeThreshold);
    //     m_entryCurrent.setDouble(m_motorIntakeAngle.getOutputCurrent());

    //     // Check if the power exceeds the threshold
    //     boolean spike = m_motorIntakeAngle.getOutputCurrent() > spikeThreshold;
        
    //     return spike;
    // }

    public void resetAngularEncoder() {
        m_encoderIntake.setPosition(0);
    }

    // /**
    //  * Get the angle for the Intake to be at the reach the Launcher.
    //  * @param launcherAngle
    //  * @return
    //  */
    // public double getAngleAtLauncher(double launcherAngle) {
    //     return 0;
    // }

    /**
     * Returns weither the Intake is at the Launcher.
     * @param launcherAngle
     * @return
     */
    public boolean atLauncher() {
        // return getIntakeAngle() <= IntakeConstants.kLauncherAngle;
        return getAbsoluteAngle() <= IntakeConstants.kFallLauncherAngle;
    }

    // public boolean atGround() {
    //     // return getIntakeAngle() >= IntakeConstants.kGroundAngle;
    //     return getIntakeAngle() <= IntakeConstants.kFallGroundAngle;
    // }

    /**
     * 0 is ground
     * @return
     */
    public double getAbsoluteAngle() {
        return ((m_absoluteEncoder.get() * 360));
    }

    /**
     * Bad dont do unless smart -Greg
     */
    public void resetAbsoluteEncoder() {
        m_absoluteEncoder.reset();
    }
}