package frc.robot.subsystems;

import com.revrobotics.CANSparkMax;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.CANSparkLowLevel.MotorType;

import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.RoboRIO.CAN;

public class ClimberSubsystem extends SubsystemBase {
    
    // Motors
    private final CANSparkMax m_motorLeft = new CANSparkMax(CAN.kPortClimberLeft, MotorType.kBrushless);
    private final CANSparkMax m_motorRight = new CANSparkMax(CAN.kPortClimberRight, MotorType.kBrushless);

    // Encoders
    private final RelativeEncoder m_encoderLeft = m_motorLeft.getEncoder();
    private final RelativeEncoder m_encoderRight = m_motorRight.getEncoder();

    /** The Speed of the Climber Motors. */
    private double m_climberSpeed = 0.8;

    // Dashboard
    private final ShuffleboardTab m_tab = Shuffleboard.getTab("Climber");
    private final GenericEntry m_entryLeftDistance = m_tab.add("Left Distance", 0).getEntry();
    private final GenericEntry m_entryRightDistance = m_tab.add("Right Distance", 0).getEntry();
    private final GenericEntry m_entryResetLeft = m_tab.add("Reset Left", false).getEntry();
    private final GenericEntry m_entryResetRight = m_tab.add("Reset Right", false).getEntry();
    private final GenericEntry m_entryClimberSpeed = m_tab.add("Climber Speed", m_climberSpeed).getEntry();


    /** Initialize the Climber Subsystem. */
    public ClimberSubsystem() {
        m_motorLeft.setInverted(true);
        m_motorRight.setInverted(false);

        m_encoderLeft.setPosition(0);
        m_encoderRight.setPosition(0);
    }

    /** Periodically Runs. */
    @Override
    public void periodic() {
        // Stop Motors
        m_motorLeft.set(0);
        m_motorRight.set(0);

        // Update Dashboard
        m_entryLeftDistance.setDouble(m_encoderLeft.getPosition());
        m_entryRightDistance.setDouble(m_encoderRight.getPosition());

        // Update Climber Speed
        m_climberSpeed = m_entryClimberSpeed.getDouble(m_climberSpeed);

        // Reset Encoder Left
        if (m_entryResetLeft.getBoolean(false)) {
            m_encoderLeft.setPosition(0);
            m_entryResetLeft.setBoolean(false);
        }

        // Reset Encoder Right
        if (m_entryResetRight.getBoolean(false)) {
            m_encoderRight.setPosition(0);
            m_entryResetRight.setBoolean(false);
        }
    }

    /**
     * Set the speed of both climber motors.
     * @param speed : 0-1
     */
    public void setBothSpeeds(double speed) {
        m_motorLeft.set(speed);
        m_motorRight.set(speed);
    }

    /**
     * Set the speed of the left climber motor.
     * @param speed : 0-1
     */
    public void setLeftSpeed(double speed) {
        m_motorLeft.set(speed);
    }
    
    /**
     * Set the speed of the right climber motor.
     * @param speed : 0-1
     */
    public void setRightSpeed(double speed) {
        m_motorRight.set(speed);
    }

    /**
     * Bring the Left Motor Up.
     */
    public void leftUp() {
        //setLeftSpeed(m_climberSpeed);

        if (m_encoderLeft.getPosition() < ClimberConstants.kClimberExtendDistance) {
            setLeftSpeed(m_climberSpeed);
        }
    }

    /**
     * Bring the Right Motor Up.
     */
    public void rightUp() {
        //setRightSpeed(m_climberSpeed);

        if (m_encoderRight.getPosition() < ClimberConstants.kClimberExtendDistance) {
            setRightSpeed(m_climberSpeed);
        }
    }

    /**
     * Bring the Left Motor Down.
     */
    public void leftDown() {
        //setLeftSpeed(-m_climberSpeed);

        if (m_encoderLeft.getPosition() > 0) {
            setLeftSpeed(-m_climberSpeed);
        }
    }

    /**
     * Bring the Right Motor Down.
     */
    public void rightDown() {
        //setRightSpeed(-m_climberSpeed);

        if (m_encoderRight.getPosition() > 0) {
            setRightSpeed(-m_climberSpeed);
        }
    }

    /**
     * Bring the Left Motor Up.
     */
    public void leftUpNoEncoder() {
        setLeftSpeed(m_climberSpeed);
        
    }

    /**
     * Bring the Right Motor Up.
     */
    public void rightUpNoEncoder() {
        setRightSpeed(m_climberSpeed);
    }

    /**
     * Bring the Left Motor Down.
     */
    public void leftDownNoEncoder() {
        setLeftSpeed(-m_climberSpeed);
    }

    /**
     * Bring the Right Motor Down.
     */
    public void rightDownNoEncoder() {
        setRightSpeed(-m_climberSpeed);
    }

    /**
     * @return the left encoder position.
     */
    public double getLeftPosition() {
        return m_encoderLeft.getPosition();
    }

    /**
     * @return the right encoder position.
     */
    public double getRightPosition() {
        return m_encoderRight.getPosition();
    }
}
