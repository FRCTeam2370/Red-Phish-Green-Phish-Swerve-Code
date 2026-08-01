// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import java.util.Optional;

import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.FieldConstants.Blue;
import frc.robot.Constants.FieldConstants.Red;

public class FieldInfo extends SubsystemBase {
  public static Optional<Alliance> color;
  boolean prefireRed = false, prefireBlue = false, endgame = false;

  public static class FieldPoints {
    public Translation3d HubPose, PassPose1, PassPose2, EvilPassRight, EvilPassLeft;
    public Pose2d ClimbLeft, ClimbRight, LeftHubSweep, RightHubSweep;
    public double neutralZoneEnterX;
    public FieldPoints(){}
  }

  public static FieldPoints fieldPoints = new FieldPoints();

  /** Creates a new FieldInfo. */
  public FieldInfo() {

    /* This method only runs once at the beginning of the match and checks what alliance we are on.
     * If the alliance isn't present, then Driverstation.getAlliance().get() will return null.
     * This is problematic.
     * So we check if it is present, and if not, then we just say its blue
     */
    if(DriverStation.getAlliance().isPresent()){
      color = DriverStation.getAlliance();
    }else{
      color = Optional.ofNullable(Alliance.Blue);
    }

    if(color.get() == Alliance.Blue){
      fieldPoints.HubPose = Blue.HubFieldPoseBlue;
      fieldPoints.PassPose1 = Blue.PassPose1;
      fieldPoints.PassPose2 = Blue.PassPose2;
      fieldPoints.ClimbLeft = Blue.ClimbLeft;
      fieldPoints.ClimbRight = Blue.ClimbRight;
      fieldPoints.LeftHubSweep = Blue.StartHubSweepLeft;
      fieldPoints.RightHubSweep = Blue.StartHubSweepRight;
      fieldPoints.EvilPassLeft = Blue.EvilPassLeft;
      fieldPoints.EvilPassRight = Blue.EvilPassRight;
      fieldPoints.neutralZoneEnterX = Blue.neutralZoneEnterX;
    }else{
      fieldPoints.HubPose = Red.HubFieldPoseRed;
      fieldPoints.PassPose1 = Red.PassPose1;
      fieldPoints.PassPose2 = Red.PassPose2;
      fieldPoints.ClimbLeft = Red.ClimbLeft;
      fieldPoints.ClimbRight = Red.ClimbRight;
      fieldPoints.LeftHubSweep = Red.StartHubSweepLeft;
      fieldPoints.RightHubSweep = Red.StartHubSweepRight;
      fieldPoints.EvilPassLeft = Red.EvilPassLeft;
      fieldPoints.EvilPassRight = Red.EvilPassRight;
      fieldPoints.neutralZoneEnterX = Red.neutralZoneEnterX;
    }
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putBoolean("Hub Active", isHubActive());
    isHubActive();
    SmartDashboard.putNumber("Match Time", DriverStation.getMatchTime());
    SmartDashboard.putString("Alliace Color", color.toString());
  }

  public boolean isHubActive() {
    Optional<Alliance> alliance = color;
    // If we have no alliance, we cannot be enabled, therefore no hub.
    if (alliance.isEmpty()) {
      return false;
    }
    // Hub is always enabled in autonomous.
    if (DriverStation.isAutonomousEnabled()) {
      return true;
    }
    // At this point, if we're not teleop enabled, there is no hub.
    if (!DriverStation.isTeleopEnabled()) {
      return false;
    }

    // We're teleop enabled, compute
    double matchTime = DriverStation.getMatchTime();
    String gameData = DriverStation.getGameSpecificMessage();
    // If we have no game data, we cannot compute, assume hub is active, as its likely early in teleop.
    boolean redInactiveFirst = false;
    if(!gameData.isEmpty()){
        switch (gameData.charAt(0)) {
        case 'R' -> redInactiveFirst = true;
        case 'B' -> redInactiveFirst = false;
        default -> {
          // If we have invalid game data, assume hub is active.
          redInactiveFirst = true;
        }
      }
    }else{//assume we won auto :)
      if(alliance.get() == Alliance.Red){
        redInactiveFirst = true;
      }else{
        redInactiveFirst = false;
      }
    }
    

    // Shift was is active for blue if red won auto, or red if blue won auto.
    boolean shift1Active = switch (alliance.get()) {
      case Red -> !redInactiveFirst;
      case Blue -> redInactiveFirst;
    };

    if(matchTime < 110 && matchTime > 105){
      selectPrefire(shift1Active);
    }else if(matchTime < 85 && matchTime > 80){
      selectPrefire(!shift1Active);
    }else if(matchTime < 60 && matchTime > 55){
      selectPrefire(shift1Active);
    }else if(matchTime < 35 && matchTime > 30){
      selectPrefire(shift1Active);
    }else{
      prefireBlue = false;
      prefireRed = false;
    }

    if (matchTime > 120) {// could be -> (matchTime > 130)
      // Transition shift, hub is active.
      return true;
    } else if (matchTime > 105) {
      // Shift 1
      return shift1Active;
    } else if (matchTime > 80) {
      // Shift 2
      return !shift1Active;
    } else if (matchTime > 55) {
      // Shift 3
      return shift1Active;
    } else if (matchTime > 30) {
      // Shift 4
      return !shift1Active;
    } else {
      // End game, hub always active.
      endgame = true;
      return true;
    }
  }

  private void selectPrefire(boolean redFirst){
    if(color.get() == Alliance.Blue){
      if(redFirst){
          prefireRed= true;
          prefireBlue = false;
        }else{
          prefireBlue = true;
          prefireRed = false;
        }
    }else{
      if(redFirst){
        prefireRed= false;
        prefireBlue = true;
      }else{
        prefireBlue = false;
        prefireRed = true;
      }
    }
    
  }
}
