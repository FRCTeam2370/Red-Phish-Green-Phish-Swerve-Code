// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.Drive;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Subsystems.FieldInfo;
import frc.robot.Subsystems.SwerveSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class TeleopSwerve extends Command {
  //This spot defines all of the variables used in this file.

  //SwerveSubsystem instance
  private SwerveSubsystem mSwerve;

  //Suppliers that handle our joystick inputs
  private DoubleSupplier xSup, ySup, rotSup;
  //Supplier that handls whether the robot drives field oreinted or robot oriented
  private BooleanSupplier robotCentricSup;

  /* These SlewRateLimiters basically limit how much the input can change per second
   * This makes the driving smoother as if the input changes drastically, these limiters will smooth the change out.
  */
  private SlewRateLimiter xLimiter = new SlewRateLimiter(4);
  private SlewRateLimiter yLimiter = new SlewRateLimiter(4);
  private SlewRateLimiter rotLimiter = new SlewRateLimiter(4);

  /** Creates a new TeleopSwerve that takes in one of each of the variables above except the SlewRateLimiters */
  public TeleopSwerve(SwerveSubsystem mSwerve, DoubleSupplier xSup, DoubleSupplier ySup, DoubleSupplier rotSup, BooleanSupplier robotCentricSup) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.mSwerve = mSwerve;
    addRequirements(mSwerve);
    this.xSup = xSup;
    this.ySup = ySup;
    this.rotSup = rotSup;
    this.robotCentricSup = robotCentricSup;
    SwerveSubsystem.resetGyro();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    /* We calculate an x, y, and rotation value to pass into the drive method based on x, y, and rotation values from the joystick.
     * We first check if the value is greater than a deadband value to reduce jittering.
     * Then we flip the driving inputs if we are on the blue alliance.
     * lastly we plug everything into the drive method that we created in the SwerveSubsystem.
     * Check out RobotContainer next to see how we run the command.
     */
    double xVal = Math.abs(xSup.getAsDouble()) < SwerveConstants.deadband ? 0 : xSup.getAsDouble();
    double yVal = Math.abs(ySup.getAsDouble()) < SwerveConstants.deadband ? 0 : ySup.getAsDouble();
    double rotVal = Math.abs(rotSup.getAsDouble()) < SwerveConstants.deadband ? 0 : rotSup.getAsDouble();

    xVal *= FieldInfo.color.get() == Alliance.Blue ? -1 : 1;
    yVal *= FieldInfo.color.get() == Alliance.Blue ? -1 : 1;
    
    mSwerve.drive(new Translation2d(xLimiter.calculate(xVal), yLimiter.calculate(yVal)).times(SwerveConstants.maxSpeed), rotLimiter.calculate(rotVal * 0.4), !robotCentricSup.getAsBoolean(), true);
  }
}
