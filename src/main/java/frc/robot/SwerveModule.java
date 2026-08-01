// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Utils.SwerveModuleConstants;

/** This class describes the necessary variables and methods needed per swerve module to utilize the WPILib Swerve Kinematics */
public class SwerveModule {
    private TalonFX driveMotor, turnMotor;
    private TalonFXConfiguration driveMotorConfig = new TalonFXConfiguration();
    private TalonFXConfiguration turnMotorConfig = new TalonFXConfiguration();

    private CANcoder turnEncoder;
    private CANcoderConfiguration encoderConfig = new CANcoderConfiguration();

    private SwerveModuleConstants moduleConstants;

    private Rotation2d lastAngle;//records the angle the swerve module was at from the last update frame

    private PositionDutyCycle angleDutyCyle = new PositionDutyCycle(0);
    private VelocityDutyCycle velocityDutyCycle = new VelocityDutyCycle(0);

    public int moduleNumber;

    private SwerveModuleState currentState;

    //* The SwerveModule class takes in a module number and a SwerveModuleConstants variable */
    public SwerveModule(int moduleNumber, SwerveModuleConstants moduleConstants) {
        this.moduleConstants = moduleConstants;
        this.moduleNumber = moduleNumber;

        turnEncoder = new CANcoder(moduleConstants.CANCoderID);
        configEncoder();

        driveMotor = new TalonFX(moduleConstants.driveMotorID);
        turnMotor = new TalonFX(moduleConstants.turnMotorID);
        configModule();

        lastAngle = getState().angle;
    }

    public void configModule(){  
        driveMotorConfig.MotorOutput.Inverted = moduleConstants.driveInverted;
        turnMotorConfig.MotorOutput.Inverted = moduleConstants.turnInverted;

        driveMotorConfig.Slot0.kP = Constants.SwerveConstants.DrivekP;
        driveMotorConfig.Slot0.kI = Constants.SwerveConstants.DrivekI;
        driveMotorConfig.Slot0.kD = Constants.SwerveConstants.DrivekD; 
        driveMotorConfig.Slot0.kS = Constants.SwerveConstants.DriveKS;
        driveMotorConfig.Slot0.kV = Constants.SwerveConstants.DriveKV;

        turnMotorConfig.Slot0.kP = Constants.SwerveConstants.TurnkP;
        turnMotorConfig.Slot0.kI = Constants.SwerveConstants.TurnkI;
        turnMotorConfig.Slot0.kD = Constants.SwerveConstants.TurnkD;

        driveMotorConfig.CurrentLimits.StatorCurrentLimit = SwerveConstants.CurrentLimit;
        turnMotorConfig.CurrentLimits.StatorCurrentLimit = 40;

        turnMotorConfig.Feedback.SensorToMechanismRatio = (Constants.SwerveConstants.SwerveTurnRatio);//turn motor to rotor raio

        turnMotorConfig.ClosedLoopGeneral.ContinuousWrap = true;// This line tells the swerve module that it is continuous and can therefore wrap from 0-360 degrees instead of continuing > 360 or < 0

        driveMotorConfig.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = Constants.SwerveConstants.driveRamp;

        driveMotor.getConfigurator().apply(driveMotorConfig);
        turnMotor.getConfigurator().apply(turnMotorConfig);

        driveMotor.setPosition(0);
        driveMotor.setNeutralMode(NeutralModeValue.Brake);
        turnMotor.setNeutralMode(NeutralModeValue.Coast);// You can set this value to Coast in order to make setting offsets easier

        resetToAbsolute();
    }

    public void configEncoder() {
        encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1;
        encoderConfig.MagnetSensor.MagnetOffset = 0; //moduleConstants.CANCoderOffset.getRotations();
        encoderConfig.MagnetSensor.SensorDirection = moduleConstants.EncoderReversed;

        turnEncoder.getConfigurator().apply(encoderConfig);
    }

    /* This method takes in a SwerveModuleState variable and a boolean.
     * The SwerveModuleState variable tells the module what angle and velocity to set the module to.
     * The boolean tells the swerve module what type of control loop it should use, open or closed loop.
     * The SwerveModuleState is calculated elsewhere and passed into this method.
     */
    public void setDesiredState(SwerveModuleState state, boolean isOpenLoop){
        state.optimize(getState().angle);
        setAngle(state);
        setSpeed(state, isOpenLoop);
        //SmartDashboard.putNumber("Module angle", state.angle.getDegrees());
        //System.out.println("state degrees" + state.angle.getDegrees());
        //System.out.println("Module Speed" + state.speedMetersPerSecond);
        currentState = state;
    }

    /* The following three methods are used purely for odemtry and field positioning */
    public double getWheelMPS(){
        return krakenToMPS(driveMotor.getVelocity().getValueAsDouble());
    }

    public double getWheelVelocity(){
        return driveMotor.getVelocity().getValueAsDouble();
    }

    public double getModuleMeters(){
        return krakenToMeters(driveMotor.getPosition().getValueAsDouble());
    }

    public double getWheelVoltage(){
        return driveMotor.getMotorVoltage().getValueAsDouble();
    }    

    public Rotation2d getCANcoder() {
        return Rotation2d.fromRotations(turnEncoder.getAbsolutePosition().waitForUpdate(1).getValueAsDouble());
    }

    public StatusSignal<Angle> getCANcoderVal() {
        return turnEncoder.getAbsolutePosition();
    }

    private Rotation2d getAngle() {
        return Rotation2d.fromRotations(turnMotor.getPosition().getValueAsDouble());                                                                                            // Math.abs
    }

    /* This method takes in a SwerveModuleState and a boolean.
     * The SwerveModuleState tells the drive motor how fast to move.
     * The boolean tells the drive motor what control loop it should use.
     */
    private void setSpeed(SwerveModuleState desiredState, boolean isOpenLoop) {
        if(isOpenLoop){
            double output = desiredState.speedMetersPerSecond / Constants.SwerveConstants.maxSpeed;
            driveMotor.set(output);
        }else if(!isOpenLoop){
            double velocity = MPSToKraken(desiredState.speedMetersPerSecond);
            driveMotor.setControl(velocityDutyCycle.withVelocity(velocity));
        }
    }

    /* This method handles turning the swerve module to the right angle and takes in a SwerveModuleState */
    private void setAngle(SwerveModuleState desiredState){
        /* This line checks if the current angle we are telling the wheel to go to is over the acceptable minimum amount that we want it to travel.
         * It basically lowers the amount of jitering, allowing for smoother driving.
        */
        Rotation2d angle = (Math.abs(desiredState.speedMetersPerSecond) <= (Constants.SwerveConstants.maxSpeed * 0.01)) ? lastAngle : desiredState.angle;
        turnMotor.setControl(angleDutyCyle.withPosition(angle.getRotations()));
        lastAngle = angle;
    }

    /* This method is later used for x-mode */
    public void setAnglePublic(SwerveModuleState desiredState){
        Rotation2d angle = desiredState.angle;
        turnMotor.setControl(angleDutyCyle.withPosition(angle.getRotations()));
        lastAngle = angle;
    }

    //This method returns the current SwerveModuleState, aka a drive velocity and angle of the current module.
    public SwerveModuleState getState() {
        return new SwerveModuleState(krakenToMPS(driveMotor.getVelocity().getValueAsDouble()), getAngle());
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(krakenToMeters(driveMotor.getPosition().getValueAsDouble()), getAngle());
    }

    public void resetToAbsolute() {
        double cancoderpos = getCANcoder().getRotations();
        double absolutePosition = cancoderpos - moduleConstants.CANCoderOffset.getRotations();
        turnMotor.setPosition(absolutePosition);
        turnMotor.setControl(angleDutyCyle.withPosition(getState().angle.getRotations()));
        //System.out.println("abosolute Pos on Start up" + absolutePosition);
    }


    // The next few lines of code handle all of the conversions that we use for odometry
    // These allow us to count the rotations of the wheels and figure out where the robot moved in 2d space
    private double krakenToRPM(double rps) {
        double motorRPM = rps * 60;
        double mechRPM = motorRPM / Constants.SwerveConstants.SwerveDriveRatio;//Drive gear ratio 
        return mechRPM;
    }

    private double RPMToKraken(double RPM) {
        double motorRPM = RPM * Constants.SwerveConstants.SwerveDriveRatio;//Drive gear ratio
        return motorRPM / 60;
    }

    private double krakenToMPS(double krakenRPS) {
        double wheelrps = krakenRPS / Constants.SwerveConstants.SwerveDriveRatio;//Drive gear ratio
        double wheelMPS = wheelrps * Constants.SwerveConstants.wheelCircumferenceMeters;
        return wheelMPS;
    }

    private double MPSToKraken(double mps){
        double wheelRPM = (mps / Constants.SwerveConstants.wheelCircumferenceMeters) * 60;
        return RPMToKraken(wheelRPM);
    }

    private double krakenToMeters(double rot) {
        return rot / Constants.SwerveConstants.SwerveDriveRatio * Constants.SwerveConstants.wheelCircumferenceMeters;
    }

    private double metersToKraken(double meters) {
        return meters / (Constants.SwerveConstants.wheelCircumferenceMeters / Constants.SwerveConstants.SwerveDriveRatio);
    }
}