// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DrivetrainConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.RoboRIO.CAN;
import frc.robot.Constants.RoboRIO.DIO;
import frc.robot.commands.autonomous.AdjustLauncherAngleCommand;

import java.sql.Driver;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.CANSparkMax;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.CANSparkLowLevel.MotorType;


/**
* Launcher Subsystem, Spin Talon Motors to shoot notes and spin neo (sparks) to adjust shot angle.
*/
public class LauncherSubsystem extends SubsystemBase {
    
    // SparkMax Neo Shot Motors
    private final CANSparkMax m_shotMotorFrontLeft = new CANSparkMax(CAN.kPortMotorShootFrontLeft, MotorType.kBrushless);
    private final CANSparkMax m_shotMotorFrontRight = new CANSparkMax(CAN.kPortMotorShootFrontRight, MotorType.kBrushless);
    private final CANSparkMax m_shotMotorBackLeft = new CANSparkMax(CAN.kPortMotorShootBackLeft, MotorType.kBrushless);
    private final CANSparkMax m_shotMotorBackRight = new CANSparkMax(CAN.kPortMotorShootbackRight, MotorType.kBrushless);
    
    // SparkMax Neo Angular Motors
    private final CANSparkMax m_angularMotorLeft = new CANSparkMax(CAN.kPortMotorAngleAdjustLeft, MotorType.kBrushless);
    private final CANSparkMax m_angularMotorRight = new CANSparkMax(CAN.kPortMotorAngleAdjustRight, MotorType.kBrushless);
    
    // Neo Encoders
    private final RelativeEncoder m_encoderAngleLeft = m_angularMotorLeft.getEncoder();
    private final RelativeEncoder m_encoderAngleRight = m_angularMotorRight.getEncoder();
    
    // Shuffleboard
    private final ShuffleboardTab m_tabLauncher = Shuffleboard.getTab("Launcher");
    private final GenericEntry m_entryAutoAdjust = m_tabLauncher.add("LAUNCHER: Auto Adjust", true).getEntry();
    private final GenericEntry m_entryCurrentAngle = m_tabLauncher.add("LAUNCHER: Current Angle", 0).getEntry();
    private final GenericEntry m_entryResetAngle = m_tabLauncher.add("LAUNCHER: Reset Angle", false).getEntry();
    private final GenericEntry m_entryLeftSpeed = m_tabLauncher.add("LAUNCHER: Left Shot Speed", 1).getEntry();
    private final GenericEntry m_entryRightSpeed = m_tabLauncher.add("LAUNCHER: Right Shot Speed", 1).getEntry();
    private final GenericEntry m_entryDesiredAngle = m_tabLauncher.add("LAUNCHER: Desired Angle", 0).getEntry();
    private final GenericEntry m_entryAbsoluteAngle = m_tabLauncher.add("LAUNCHER: Absolute Angle", 0).getEntry();
    private final GenericEntry m_entryAbsToNeo = m_tabLauncher.add("LAUNCHER: Abs to Neo", 0).getEntry();
    private final GenericEntry m_entryGet = m_tabLauncher.add("LAUNCHER: abs enc .get", 0).getEntry();

    private double m_desiredAngle = ShooterConstants.kDefaultAngle;
    private boolean m_autoAdjust = true;

    /** If the DriverStation has Enabled and set the Neo's initial position to the Absolute Encoders. */
    private boolean m_setInitialPosition = false;
    private boolean m_scheduledAutoAdjust = false;

    // private final PIDController m_launcherController = new PIDController(0.1, 0, 0);

    private final AdjustLauncherAngleCommand m_adjustLauncherAngleCommand = new AdjustLauncherAngleCommand(this);

    /**
     * Absolute Encoder for the Launcher Angle
     * Absolute Pulse Output (Duty Cycle)
     *  max pulse (360degrees) = 1024
     */
    private final DutyCycleEncoder m_absoluteEncoder = new DutyCycleEncoder(DIO.kPortAbsoluteEncoderLauncher);
    
    // Define the network table
    private NetworkTable m_table = NetworkTableInstance.getDefault().getTable("limelight");
    private NetworkTableEntry m_tx = m_table.getEntry("tx");
    private NetworkTableEntry m_ty = m_table.getEntry("ty");
    private NetworkTableEntry m_ta = m_table.getEntry("ta");
    private NetworkTableEntry m_tl = m_table.getEntry("tl");

    // Define the values of x and y from Limelight
    // Pos = Left of tag, Neg = Right of tag
    private double m_LimelightX;
    // Pos = Below tag, Neg = Above tag
    private double m_LimelightY;

    // Distance to apriltag
    private double m_limelightDistance;

    // limelight on or off
    private boolean m_limelightEnabled;

    // A boolean for whether or not to adjust our shot angle using the AprilTag.
    private boolean m_adjustEnabled;

    // A boolean for whether or not we see the Apriltag.
    private boolean m_seesApriltag;

    // Create a tab on shuffleboard for the vision subsystem named "Limelight"
    private final ShuffleboardTab m_limelightTab = Shuffleboard.getTab("Limelight");

    // Add the values of x and y from Limelight to the shuffleboard tab
    private final GenericEntry m_limelightXEntry = m_limelightTab.add("LimelightX", 0).getEntry();
    private final GenericEntry m_limelightYEntry = m_limelightTab.add("LimelightY", 0).getEntry();
    private final GenericEntry m_limelightDistanceApriltag = m_limelightTab.add("Distance to Apriltag", 0).getEntry();
    private final GenericEntry m_limelightAngle = m_limelightTab.add("Limelight Angle", 0).getEntry();

    /**
    * Initializes Launcher Subsystem
    */
    public LauncherSubsystem() {
        // Invert Shot Motors
        m_shotMotorFrontLeft.setInverted(true);
        m_shotMotorBackLeft.setInverted(true);

        m_entryAbsToNeo.setDouble(convertAbsAngleToNeoPos());
        
        // m_tabLauncher.addDoubleArray("LAUNCHER: Shooter Temperatures", () -> getShooterTemperatures());
        // m_tabLauncher.addDoubleArray("LAUNCHER: Angle Adjustment Temperature (F)", () -> getAngularTemperatures());
        
        //m_encoderAngleLeft.setPosition(-25.031);

        // m_encoderAngleLeft.setPosition(m_absoluteEncoder.get() / 6);
        
        // Invert Angular Motors
        m_angularMotorRight.setInverted(true);

        // Set the initial values of x and y from Limelight
        m_LimelightX = m_tx.getDouble(0.0);
        m_LimelightY = m_ty.getDouble(0.0);

        // Set m_adjustEnabled to false
        m_adjustEnabled = false;

        m_limelightEnabled = false;
    }
    
    /** Runs continuously as the subsystem is scheduled. */
    @Override
    public void periodic() {
        // Update Temperature Reads to Dashboard
        // SmartDashboard.putNumberArray("LAUNCHER: Shooter Temperatures", getShooterTemperatures());
        // SmartDashboard.putNumberArray("LAUNCHER: Angle Adjustment Temperature (F)", getAngularTemperatures());
        
        m_entryCurrentAngle.setDouble(getLauncherAngle());
        m_entryDesiredAngle.setDouble(m_desiredAngle);
        m_entryAutoAdjust.setBoolean(m_autoAdjust);
        m_entryAbsoluteAngle.setDouble(getAbsoluteAngle());
        m_entryGet.setDouble(m_absoluteEncoder.get());
        
        
        // Check Button to Reset Encoders.
        if (m_entryResetAngle.getBoolean(false)) {
            m_absoluteEncoder.reset();
            m_entryResetAngle.setBoolean(false); // Set back to False
        }

        // Set Initial Position of the Neo to the Absolute Encoder.
        if (DriverStation.isEnabled() && !m_setInitialPosition) {
            m_encoderAngleLeft.setPosition(convertAbsAngleToNeoPos());
            m_setInitialPosition = true;
        }

        // Schedule Auto Adjust Command
        if (DriverStation.isEnabled() && !m_adjustLauncherAngleCommand.isScheduled()) {
            m_adjustLauncherAngleCommand.schedule();
            m_scheduledAutoAdjust = true;
        }

        // // Bring Launcher to desired Angle.
        // if (m_autoAdjust) {
        //     double output = m_launcherController.calculate(getLauncherAngle(), m_desiredAngle);
        //     // Clamp speed down to MaxSpeed
        //     output = MathUtil.clamp(output, -0.15, 0.15);
        //     // Spin the Motor.
        //     setAngularSpeed(-output);
        //     m_autoAdjustFirstFalse = true;
        // } else if (m_autoAdjustFirstFalse) {
        //     m_autoAdjustFirstFalse = false;
        //     // stopAngularMotors();
        // }

        // Update the values of x and y from Limelight
        m_LimelightX = m_tx.getDouble(0.0);
        m_LimelightY = m_ty.getDouble(0.0);

        // Distance calculation
        m_limelightDistance = getDistance();
        m_limelightAngle.setDouble(getShotAngle());

        // Update the values of x and y from Limelight on the Shuffleboard
        m_limelightXEntry.setDouble(m_LimelightX);
        m_limelightYEntry.setDouble(m_LimelightY);
        m_limelightDistanceApriltag.setDouble(m_limelightDistance);

        // // If m_adjustEnabled is true, then adjust the desired angle of the launcher.
        // if (m_autoAdjust && m_limelightEnabled) {
        //     // Get the angle for shooting at the target.
        //     double angle = getShotAngle();

        //     // Change the angle to the previous angle if the returned value is 0.
        //     if (angle == 0) {
        //         angle = m_desiredAngle;
        //     }

        //     // Set the desired angle of the launcher to the angle for shooting at the target.
        //     // setDesiredLauncherAngle(angle);
        //     autoSetDesired(angle);
        // }

        if (hasTarget() == 1) {
            m_seesApriltag = true;
        }
        else {
            m_seesApriltag = false;
        }

        SmartDashboard.putBoolean("See Apriltag", m_seesApriltag);
    }
    
    /**
    * Set the speed of both Shooter Sides 
    * @param speed : double value from -1 to 1
    */
    public void setShooterSpeed(double speed) {
        setShooterLeftSpeed(speed);
        setShooterRightSpeed(speed);
    }
    
    /**
    * Set the Speed of the Left Side Shot Motors.
    * @param speed : double -1 to 1
    */
    public void setShooterLeftSpeed(double speed) {
        m_shotMotorFrontLeft.set(speed);
        m_shotMotorBackLeft.set(speed);
    }
    
    /**
    * Set the Speed of the Right Side Shot Motors.
    * @param speed : -1 to 1
    */
    public void setShooterRightSpeed(double speed) {
        m_shotMotorFrontRight.set(speed);
        m_shotMotorBackRight.set(speed);
    }
    
    /**
    * Set the Speed of the Shot Motors to Speeds described on the Dashboard.
    */
    public void setShooterSpeedsDifferential() {
        setShooterLeftSpeed(m_entryLeftSpeed.getDouble(0));
        setShooterRightSpeed(m_entryRightSpeed.getDouble(0));
    }
    
    /**
    * Returns the Speed of the Left Side Shot Motor Entry.
    * @return
    */
    public double getChooserLeft() {
        return m_entryLeftSpeed.getDouble(0);
    }
    
    /**
    * Returns the Speed of the Right Side Shot Motor Entry.
    * @return
    */
    public double getChooserRight() {
        return m_entryRightSpeed.getDouble(0);
    }
    
    /** 
    * Set the speed of the angle adjustment motors
    * @param speed : double value from -1 to 1
    */
    public void setAngularSpeed(double speed) {
        SmartDashboard.putNumber("Speed : ", speed);
        m_angularMotorLeft.set(speed);
        m_angularMotorRight.set(speed);
    }
    
    /** Get the temperature of the angle adjustment motors */
    public double getAngularTemperature() {
        // Return the greater of the two motor temperatures and convert to Fareinheit
        return Math.max(m_angularMotorLeft.getMotorTemperature(), m_angularMotorRight.getMotorTemperature()) * 9 / 5 + 32;
    }
    
    /** Get the temperature of the shooter adjustment motors */
    public double getShooterTemperature() {
        // Return the greater of the two motor temperatures and convert to Fareinheit
        return Math.max(m_shotMotorFrontLeft.getMotorTemperature(), m_shotMotorFrontRight.getMotorTemperature()) * 9 / 5 + 32;
    }
    
    /**
    * Get Shooter Temperatures
    * @return {frontleft, frontright, backleft, backright}
    */
    public double[] getShooterTemperatures() {
        return new double[] {
            m_shotMotorFrontLeft.getMotorTemperature() * 9 / 5 + 32,
            m_shotMotorFrontRight.getMotorTemperature() * 9 / 5 + 32,
            m_shotMotorBackLeft.getMotorTemperature() * 9 / 5 + 32,
            m_shotMotorBackRight.getMotorTemperature() * 9 / 5 + 32
        };
    }
    
    /**
    * Get Angular Temperatures
    * @return {Left, Right}
    */
    public double[] getAngularTemperatures() {
        return new double[] {
            m_angularMotorLeft.getMotorTemperature() * 9 / 5 + 32,
            m_angularMotorRight.getMotorTemperature() * 9 / 5 + 32  
        };
    }
    
    /** Slightly push the launcher upwards */
    public void pushLauncherUp() {
        //m_adjustLauncherAngleCommand.cancel();
        m_autoAdjust = false;
        setAngularSpeed(-0.15);
    }
    
    /** Slightly push the launcher downwards */
    public void pushLauncherDown() {
        //m_adjustLauncherAngleCommand.cancel();
        m_autoAdjust = false;
        setAngularSpeed(.15);
    }
    
    /**
    * Returns the desired launcher angle for the AutoAngleCommand to go to.
    */
    public double getDesiredLauncherAngle() {
        m_autoAdjust = true;
        return m_desiredAngle;
    }
    
    /**
    * Set the DesiredLauncherAngle Entry to parameter.
    * @param desiredAngle : angle to set DesiredAngle to on the dashboard.
    */
    public void setDesiredLauncherAngle(double desiredAngle) {
        m_desiredAngle = desiredAngle;
        m_autoAdjust = true;
        rescheduleAutoAdjust();
        m_encoderAngleLeft.setPosition(convertAbsAngleToNeoPos());
    }

    public void autoSetDesired(double desiredAngle) {
        m_desiredAngle = desiredAngle;
        m_autoAdjust = true;
    }
    
    /**
    * Returns the Current Launcher Angle.
    * <p>
    * RETURNS ABSOLUTE ANGLE
    * @return
    */
    public double getLauncherAngle() {
        return (-m_encoderAngleLeft.getPosition() * 2.397); // ask greg
        //return getAbsoluteAngle();
    }
    
    /**
    * Set all the Shot Motor speeds to 0.
    */
    public void stopShotMotors() {
        m_shotMotorFrontLeft.set(0);
        m_shotMotorFrontRight.set(0);
        m_shotMotorBackLeft.set(0);
        m_shotMotorBackRight.set(0);
    }
    
    /**
    * Set all the Angular Motor speeds to 0.
    */
    public void stopAngularMotors() {
        m_angularMotorLeft.set(0);
        m_angularMotorRight.set(0);
    }
    
    public void resetEncoders() {
        m_encoderAngleLeft.setPosition(0);
        m_encoderAngleRight.setPosition(0);
    }
    
    public boolean desiredWithinTolerance() {
        return (Math.abs(getAbsoluteAngle() - getDesiredLauncherAngle()) > 0.3);
    }

    public void doAutoAdjust() {
        m_autoAdjust = true;
    }
    public void stopAutoAdjust() {
        m_autoAdjust = false;
    }
    public boolean getAutoAdjust() {
        return m_autoAdjust;
    }
    public void toggleAutoAdjust() {
        m_autoAdjust = !m_autoAdjust;
    }

    /**
     * Returns the absolute angle of the Launcher, from the Absolute Encoder in degrees.
     * @return
     */
    public double getAbsoluteAngle() {
        return (m_absoluteEncoder.get() * 360 + 53) % 360; // mod 360, ask hirdt it makes sense trust.
    }

    /**
     * Converts the absolute angle to the position of the neo motor.
     * @return
     */
    public double convertAbsAngleToNeoPos() {
        return getAbsoluteAngle() * -0.4172; // ask greg
    }

    public void rescheduleAutoAdjust() {
        m_adjustLauncherAngleCommand.cancel();
        m_adjustLauncherAngleCommand.schedule();
        //m_autoAdjust = true;
    }

    /**
     * @return Whether or not the robot sees a target.
     */
    public int hasTarget() {
        // Check if the limelight sees a target by using the key, "tv"
        int hasTarget = (int) m_table.getEntry("tv").getDouble(0.0);

        return hasTarget;
    }

    /**
     * @return The horizontal offset from the crosshair to the target. (degrees)
     */
    public double getX() {
        // Get the horizontal offset from the crosshair to the target by using the key, "tx"
        return m_LimelightX;
    }

    /**
     * @return The vertical offset from the crosshair to the target. (degrees)
     */
    public double getY() {
        // Get the vertical offset from the crosshair to the target by using the key, "ty"
        return m_LimelightY;
    }

    /**
     * @return The id of the AprilTag. (using the key "tid")
     */
    public int getID() {
        return m_table.getEntry("tid").getNumber(0).intValue();
    }

    // DO NOT USE --> INSTEAD, SET THE ID's WE WISH TO SEE IN THE LIMELIGHT WEB DASHBOARD

    // /**
    //  * @param priorityId : The priority id of the Limelight.
    //  */
    // public void setPriorityId(int priorityId) {
    //   m_table.getEntry("priorityid").setNumber(priorityId);
    // }

    /**
     * @return The calculated distance to the AprilTag using tx and ty. (inches)
     */
    public double getDistance() {
        // // Get the distance to the AprilTag using ty
        // double tagHeight = 55.125; // inches
        // double cameraHeight = 11.5; // inches

        // // limelightY radians
        // double limelightY_radians = Units.degreesToRadians(m_LimelightY);

        // double hyp = ((tagHeight - cameraHeight) / Math.sin(Math.abs(limelightY_radians))); // inches

        // // The distance from the camera to the base of the speaker.
        // double distance = hyp * Math.cos(Math.abs(limelightY_radians)); // inches

        // double subwooferDistance = 36.125; // inches
        // double distanceFromSubwoofer = distance - subwooferDistance; // inches
        // return distanceFromSubwoofer;

        double targetOffsetAngle_Verticle = getY();

        double limelightMountAngleDegrees = 30.0565;

        double limelightLensHeightInches = 11.5;

        double goalHeightInches = 57.75;

        double angleToGoalDegrees = limelightMountAngleDegrees + targetOffsetAngle_Verticle;
        double angleToGoalRadian = angleToGoalDegrees * (Math.PI / 180);

        return ((goalHeightInches - limelightLensHeightInches) / Math.tan(angleToGoalRadian)) - 36.125 + 1.5;
    }

    /**
     * @return The angle for shooting at the target. (degrees)
     */
    public double getShotAngle() {
        if (hasTarget() == 0) {
            return 55;
        }

        // Get the distance to the AprilTag. (inches)
        double distance = getDistance();

        // LINEAR REGRESSION
        double m_angle = 59.05 - (0.3886 * distance);

        return m_angle;
    }

    /**
     * @param enabled : A boolean for whether or not to adjust our shot angle using the AprilTag.
     */
    public void toggleAdjustEnabled() {
        m_autoAdjust = !m_autoAdjust;
        if (m_autoAdjust) {
            // Set the Limelight LED mode to Blink.
            m_table.getEntry("ledMode").setNumber(2);
            m_limelightEnabled = true;
        }
        else {
            // Set the Limelight LED mode to On.
            m_table.getEntry("ledMode").setNumber(3);
            m_limelightEnabled = false;
        }
    }

    /**
     * @return Switch the state of the adjustEnabled boolean to off if its on.
     */
    public void disableAdjustEnabled() {
        m_autoAdjust = false;
        // Set the Limelight LED mode to On.
        m_table.getEntry("ledMode").setNumber(3);
    }
}