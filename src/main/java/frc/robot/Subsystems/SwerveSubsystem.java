// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.SwerveModule;

public class SwerveSubsystem extends SubsystemBase {
  // All the different variables that will be used throughout this file

  //An array of all the swerve modules on the robot
  public SwerveModule[] mSwerveModules;
  //Our odometry object
  public static SwerveDriveOdometry odometry;
  //Better odometry object
  public static SwerveDrivePoseEstimator poseEstimator;

  //gyroscope for overall robot angles, velocities, and accelerations
  public static Pigeon2 gyro = new Pigeon2(Constants.SwerveConstants.pigeonID);
  //a config for that gyro
  private static Pigeon2Configuration gyroConfig = new Pigeon2Configuration();

  //The angle the robot starts at off rip
  private static Rotation2d startOrientation = Rotation2d.fromDegrees(SwerveConstants.gyroOffset);

  //The robot likes to turn alot in auto so we add a PID controller with a low P value to turn down how fast it turns
  public static PIDController rotationPIDauto = new PIDController(0.055, 0.0, 0.0);
  //Normal PID controller for telop turning
  public static PIDController rotationPID = new PIDController(0.5, 0, 0);

  //Alliance color
  static Optional<Alliance> color;

  //2d field for logging and visualization of robot position and other field elements
  public static Field2d field = new Field2d();
  //object for a physical camera on the robot that we can send to the field2d object
  private static FieldObject2d detectorCam = field.getObject("Detection Cam");//

  //Logging for advantage scope in order to see our robot position
  private StructPublisher<Pose2d> publisher = NetworkTableInstance.getDefault().getStructTopic("MyPose", Pose2d.struct).publish();

  /** Creates a new SwerveSubsystem. */
  public SwerveSubsystem() {
    /* Stores the color object from FieldInfo in this subsystem's color object
     * This allows us to only calculate the color once instead of checking if it is present every single time we call it.
    */
    color = FieldInfo.color;

    //this line wraps the rotationPID just like in the SwerveModule class so that it doesn't go > PI or < -PI
    rotationPID.enableContinuousInput(-Math.PI, Math.PI);

    configureGyro();

    //We create an array of SwerveModule objects using the class that we made earlier
    mSwerveModules = new SwerveModule[] {
      new SwerveModule(0, Constants.FLConstants.FLConstants),
      new SwerveModule(1, Constants.FRConstants.FRConstants),
      new SwerveModule(2, Constants.BLConstants.BLConstants),
      new SwerveModule(3, Constants.BRConstants.BRConstants)
    };

    makeOdometry();

    //resetOdometry(new Pose2d(poseEstimator.getEstimatedPosition().getTranslation(), readGyro()));

    configurePathPlanner();

    //Logging
    PathPlannerLogging.setLogActivePathCallback((poses) -> field.getObject("path").setPoses(poses));
    SmartDashboard.putData("Field", field);

  }

  @Override
  public void periodic() {
    /*There is just a metric butt ton of logs in here so you can skip this unless you are interested in exactly what we are logging to the dashboard */

    SmartDashboard.putNumber("Robot Rotational Velocity", gyro.getAngularVelocityZWorld().getValueAsDouble());
    // This method will be called once per scheduler run
    // SmartDashboard.putNumber("Mod 0 CAN Pose", Rotation2d.fromDegrees(mSwerveModules[0].getCANcoder().getDegrees()).getDegrees());
    // SmartDashboard.putNumber("Mod 1 CAN Pose", Rotation2d.fromDegrees(mSwerveModules[1].getCANcoder().getDegrees()).getDegrees());
    // SmartDashboard.putNumber("Mod 2 CAN Pose", Rotation2d.fromDegrees(mSwerveModules[2].getCANcoder().getDegrees()).getDegrees());
    // SmartDashboard.putNumber("Mod 3 CAN Pose", Rotation2d.fromDegrees(mSwerveModules[3].getCANcoder().getDegrees()).getDegrees());
    
    // SmartDashboard.putNumber("Wheel MPS", mSwerveModules[0].getWheelMPS());
    // SmartDashboard.putNumber("Wheel Meters", mSwerveModules[0].getModuleMeters());

    // SmartDashboard.putNumber("wheel Velocity", mSwerveModules[0].getWheelVelocity());
    // SmartDashboard.putNumber("drive Voltage", mSwerveModules[0].getWheelVoltage());

    SmartDashboard.putNumber("Gyro Val", readGyro().getDegrees());
    SmartDashboard.putNumber("gyro 0-360 val", getgyro0to360(0).getDegrees());
    // SmartDashboard.putNumber("Heading", getHeading());
    // SmartDashboard.putNumber("pose x", poseEstimator.getEstimatedPosition().getX());
    // SmartDashboard.putNumber("pose y", poseEstimator.getEstimatedPosition().getY());
    SmartDashboard.putNumber("pose rot", poseEstimator.getEstimatedPosition().getRotation().getDegrees());

    SmartDashboard.putNumber("robot relative x Vel", getRobotRelativeSpeeds().vxMetersPerSecond);
    SmartDashboard.putNumber("robot relative y Vel", getRobotRelativeSpeeds().vyMetersPerSecond);

    //SmartDashboard.putNumber("getTrenchOffsetY", getTrenchOffsetY());

    // SmartDashboard.putNumber("Odometry x", odometry.getPoseMeters().getX());
    // SmartDashboard.putNumber("Odometry y", odometry.getPoseMeters().getY());
    //SmartDashboard.putNumber("Calculated Turret Angle", turretRotationToPose(new Pose2d(Red.HubFieldPoseRed.getX(), Red.HubFieldPoseRed.getY(), new Rotation2d())).getDegrees());
    NetworkTableInstance.getDefault().getTable("fuelCV").getEntry("Camera Pose").setDoubleArray(new Double[]{detectionCamToField().getX(), detectionCamToField().getY(), poseEstimator.getEstimatedPosition().getRotation().getRadians()});

    updateOdometry();
    //odometry.update(getRotation2d(), getModulePositions());//USE THIS WHEN TESTING AUTOS WITHOUT FIELD LOCALIZATION
    //resetOdometry(poseEstimator.getEstimatedPosition());

    field.setRobotPose(poseEstimator.getEstimatedPosition());
    //HubFieldPose.setPose(HubPose);
    detectorCam.setPose(detectionCamToField());

    publisher.set(poseEstimator.getEstimatedPosition());
  }

  /* This method instantiates both odometry objects. 
   * They both do pretty much the same thing, however, the SwerveDrivePoseEstimator is used with our vision system in order to provide better positioning.
  */
  public void makeOdometry(){
      odometry = new SwerveDriveOdometry(Constants.SwerveConstants.kinematics, getgyro0to360(-90), getModulePositions());
      poseEstimator = new SwerveDrivePoseEstimator(Constants.SwerveConstants.kinematics, getgyro0to360(-90), getModulePositions(), new Pose2d(getPose().getTranslation(), new Rotation2d()));
  }

  //Gets the position of the physical camera on the field relative to the robot's position and rotation
  public static Pose2d detectionCamToField(){
    double xlocal = VisionConstants.objectDetectionRobotToCamera.getX();
    double ylocal = VisionConstants.objectDetectionRobotToCamera.getY();

    Rotation2d currentAngle = poseEstimator.getEstimatedPosition().getRotation();
    double xGlobal = xlocal * Math.cos(currentAngle.getRadians()) - ylocal * Math.sin(currentAngle.getRadians()) + poseEstimator.getEstimatedPosition().getX();
    double yGlobal = ylocal * Math.cos(currentAngle.getRadians()) + xlocal * Math.sin(currentAngle.getRadians()) + poseEstimator.getEstimatedPosition().getY();

    return new Pose2d(xGlobal, yGlobal, poseEstimator.getEstimatedPosition().getRotation());
  }

  /* This method takes in a Traslation2d--bassically an (x, y)--, a double, and two different booleans.
   * The Translation2d is either a local or global set of x and y values to tell the robot how fast or far it should move in those directions.
   * The double is how much the robot should rotate or what rotation the robot should go to
   * The first boolean, fieldRelative, tells the robot whether it is going to drive relative to the field or relative to its "front"
   * The second boolean, isOpenLoop, tells the robot whether to use open loop control or closed loop control on the drive motors.
   */
  public void drive(Translation2d translation, double rotation, boolean fieldRelative, boolean isOpenLoop){
    SwerveModuleState[] swerveModuleStates = Constants.SwerveConstants.kinematics.toSwerveModuleStates(
      fieldRelative ? ChassisSpeeds.fromFieldRelativeSpeeds(translation.getX(), translation.getY(), rotationPID.calculate(rotation), readGyro()) :
      new ChassisSpeeds(translation.getX(), translation.getY(), rotationPIDauto.calculate(rotation))
    );
    SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, Constants.SwerveConstants.maxSpeed);

    //TODO: test this for every instance that it appears
    for(SwerveModule mod : mSwerveModules){
      mod.setDesiredState(swerveModuleStates[mod.moduleNumber], isOpenLoop);
    }
    // mSwerveModules[0].setDesiredState(swerveModuleStates[0], isOpenLoop);
    // mSwerveModules[1].setDesiredState(swerveModuleStates[1], isOpenLoop);
    // mSwerveModules[2].setDesiredState(swerveModuleStates[2], isOpenLoop);
    // mSwerveModules[3].setDesiredState(swerveModuleStates[3], isOpenLoop);
  }

  /* This method turns all of the wheels towards the center of the robot, looking like an x.
   * This manuever can be helpful when getting defended on as it makes it hard to move you.
   */
  public void xMode(){
    mSwerveModules[0].setAnglePublic(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    mSwerveModules[1].setAnglePublic(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    mSwerveModules[2].setAnglePublic(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    mSwerveModules[3].setAnglePublic(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    for(SwerveModule module : mSwerveModules){
      module.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(0)), false);
    } 
  }

  //This method gets the gyro value clamped in 0-360 degrees
  public static Rotation2d getgyro0to360(double offset){
    return Rotation2d.fromDegrees((((readGyro().getDegrees() + offset) % 360)+360)%360);
  }

  //This method gets an array of SwerveModulePositions
  public SwerveModulePosition[] getModulePositions(){
    SwerveModulePosition[] positions = new SwerveModulePosition[]{
      mSwerveModules[0].getPosition(),
      mSwerveModules[1].getPosition(),
      mSwerveModules[2].getPosition(),
      mSwerveModules[3].getPosition()
    };
    return positions;
  }

  public static void configureGyro(){
    resetGyro();
  }
  
  //This method resets the gyro value based on the alliance color
  public static void resetGyro(){
    if(color.isPresent() && color.get() == Alliance.Blue){
      gyro.setYaw(startOrientation.getDegrees() + 90);
    }else{
      gyro.setYaw(startOrientation.getDegrees() - 90);
    }
  }

  //This method gets the gyro value and flips it if you are on the red side
  public static Rotation2d readGyro(){
    return color.get() == Alliance.Blue ? gyro.getRotation2d() : gyro.getRotation2d().rotateBy(Rotation2d.fromDegrees(180));
  }

  /* This method resets both odometry objects. 
   * It is used by pathplanner in order for you to start the robot at any orientation and not need to reset the gyro when the match starts.
  */
  //TODO: check if you need the if statment and if you need to remake the odometry objects
  public void resetOdometry(Pose2d pose){
    if(color.get() == Alliance.Blue){
      startOrientation = Rotation2d.fromDegrees(pose.getRotation().getDegrees());
      resetGyro();
      
      odometry = new SwerveDriveOdometry(SwerveConstants.kinematics, Rotation2d.fromDegrees(pose.getRotation().getDegrees() + 90), getModulePositions());
      poseEstimator = new SwerveDrivePoseEstimator(SwerveConstants.kinematics, Rotation2d.fromDegrees(pose.getRotation().getDegrees() + 90), getModulePositions(), pose);
      odometry.resetPosition(pose.getRotation(), getModulePositions(), pose);//pose.getRotation()
      poseEstimator.resetPose(new Pose2d(pose.getTranslation(), pose.getRotation()));
    }else{
      startOrientation = Rotation2d.fromDegrees(pose.getRotation().getDegrees());
      resetGyro();
      
      odometry = new SwerveDriveOdometry(SwerveConstants.kinematics, Rotation2d.fromDegrees(pose.getRotation().getDegrees() + 90), getModulePositions());
      poseEstimator = new SwerveDrivePoseEstimator(SwerveConstants.kinematics, Rotation2d.fromDegrees(pose.getRotation().getDegrees() + 90), getModulePositions(), pose);
      odometry.resetPosition(pose.getRotation(), getModulePositions(), pose);//pose.getRotation()
      poseEstimator.resetPose(new Pose2d(pose.getTranslation(), pose.getRotation()));
    }
  }

  //This method updates the odometry objects with the current swerve module positions so they are able to figure out where the robot is in 2d space.
  public void updateOdometry(){
    poseEstimator.update(readGyro(), getModulePositions());
    odometry.resetPose(poseEstimator.getEstimatedPosition());
  }

  //TODO: check if you can use the poseEstimator here
  public Pose2d getPose(){
    return odometry.getPoseMeters();//poseEstimator.getEstimatedPosition();
  }

  public ChassisSpeeds getRobotRelativeSpeeds(){
    return Constants.SwerveConstants.kinematics.toChassisSpeeds(
      mSwerveModules[0].getState(),
      mSwerveModules[1].getState(),
      mSwerveModules[2].getState(),
      mSwerveModules[3].getState()
    );
  }

  //This method takes in a Pose2d and uses pathplanner to pathfind from where ever the robot is currently to that new position
  public Command PathfindToPose(Supplier<Pose2d> poseSupplier){
    return new DeferredCommand(()-> AutoBuilder.pathfindToPose(poseSupplier.get(), Constants.SwerveConstants.telePathConstraints), Set.of(this));
  }

  //This method takes in a PathPlannerPath and pathfinds to it and then runs the path
  public Command PathfindThenFollow(PathPlannerPath path){
    path.preventFlipping = false;
    return new DeferredCommand(()-> AutoBuilder.pathfindThenFollowPath(path, Constants.SwerveConstants.telePathConstraints), Set.of(this));
  }

  //This method follows a PathPlannerPath
  public Command followPath(PathPlannerPath path){
    return AutoBuilder.followPath(path);
  }

  //This method takes in a ChassisSpeeds object and drives the robot relative to its "front"
  public void driveRobotRelative(ChassisSpeeds speeds){
    drive(new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond), -speeds.omegaRadiansPerSecond / Constants.SwerveConstants.maxAngularVelocity, false, false);
  }
  
  //This method configures PathPlanner such that it can use methods like the drive method and other methods that get data from the odometry.
  public void configurePathPlanner(){
      RobotConfig config = new RobotConfig(36.287, 4.095, new ModuleConfig(0.0508, Constants.SwerveConstants.maxSpeed, 1.200, DCMotor.getKrakenX60(1), 60, 1), Constants.SwerveConstants.kinematics.getModules());
      try{
        config = RobotConfig.fromGUISettings();
        System.out.println("---------------------------Configured from GUI---------------------------");
      }catch(Exception exception){
        exception.printStackTrace();
        System.out.println("Doesn't like to config from gui settings");
      }
      AutoBuilder.configure(
              this::getPose, // Robot pose supplier
              this::resetOdometry, // Method to reset odometry (will be called if your auto has a starting pose)
              this::getRobotRelativeSpeeds, // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
              (speeds, feedforwards) -> driveRobotRelative(speeds),//drive(new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond), -speeds.omegaRadiansPerSecond / Constants.SwerveConstants.maxAngularVelocity, false, false),//drive(new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond), speeds.omegaRadiansPerSecond / 3.1154127, false, true),//driveRobotRelative(speeds), // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also optionally outputs individual module feedforwards
              new PPHolonomicDriveController( // PPHolonomicController is the built in path following controller for holonomic drive trains
                      new PIDConstants(7.5, 0.0, 0.0), // Translation PID constants// 3.8 - p
                      new PIDConstants(7.5, 0.0, 0.0) // Rotation PID constants//kp 0.00755, ki 0.0001
              ),
              config, // The robot configuration
              () -> {
                // Boolean supplier that controls when the path will be mirrored for the red alliance
                // This will flip the path being followed to the red side of the field.
                // THE ORIGIN WILL REMAIN ON THE BLUE SIDE
                if (color.isPresent()) {
                  return color.get() == DriverStation.Alliance.Red;
                }
                return false;
              },
              this // Reference to this subsystem to set requirements
      );
  }

  public SwerveModuleState[] getModuleStates(){
    SwerveModuleState[] states = new SwerveModuleState[]{
      mSwerveModules[0].getState(),
      mSwerveModules[1].getState(),
      mSwerveModules[2].getState(),
      mSwerveModules[3].getState()
    };
    return states;
  }

  public static double Clamp(double val, double minValue, double maxValue){
    return Math.max(Math.min(val, maxValue), minValue);
  }
}