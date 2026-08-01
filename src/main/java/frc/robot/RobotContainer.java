// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;


import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Commands.Drive.ResetGyro;
import frc.robot.Commands.Drive.TeleopSwerve;
import frc.robot.Commands.Drive.XMode;
import frc.robot.Subsystems.FieldInfo;
import frc.robot.Subsystems.SwerveSubsystem;
import frc.robot.Subsystems.Vision;

public class RobotContainer {
  //Just like other files this is where all the variables for the file are created.

  //We start by creating two controller objects, one for the driver, and one for the operator
  public static final CommandXboxController driver = new CommandXboxController(0);
  public static final CommandXboxController operator = new CommandXboxController(1);
  
  /* Next we instantiate all of our subsystems.
   * It is important to do this even if VS Code yells at you saying that it isn't used.
   * Each of the subsystems might have stuff running in their periodic() methods and if we don't instantiate the subsystems here then they won't run.
  */
  private final FieldInfo mFieldInfo = new FieldInfo();
  private final SwerveSubsystem mSwerve = new SwerveSubsystem();
  private final Vision mVision = new Vision();

  //Then we have our autoChooser that gets sent to the dashboard in order to choose an auto at the start of the match
  private final SendableChooser<Command> autoChooser;
  
  //This method runs once at the beginning of the match
  public RobotContainer() {    
    /* We start our DataLogManager. */
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());

    //Put all NamedCommands here
    NamedCommands.registerCommand("Test", new ResetGyro(mSwerve));

    //Build the autoChooser
    autoChooser = AutoBuilder.buildAutoChooser();
    //Put the autoChooser on the dashboard
    SmartDashboard.putData("Auto Chooser", autoChooser);
    
    //configure all buttonbindings.
    configureBindings();
  }

  //Any buttonbindings that you want for the robot are going to go in here
  private void configureBindings() {
    //They all follow a similar format.

    /* This is a defaultCommand so it follows the format mSubsystem.setDefaultCommand(new YourCommand());
     * This command is our drive command so we give it suppliers of the driver's 0, 1, and 4 axes for the x, y, and rotation values for driving
     * Lastly we give it a false value for the RobotCentric boolean so it will drive field relative
    */
    mSwerve.setDefaultCommand(new TeleopSwerve(mSwerve, ()-> -driver.getRawAxis(0), ()-> driver.getRawAxis(1), ()-> driver.getRawAxis(4), ()-> false));

    /* The rest of the commands follow this format: 
     * controller.button().condition(new YourCommand());
    */
    driver.x().toggleOnTrue(new XMode(mSwerve));

    driver.back().onTrue(new ResetGyro(mSwerve));    
  }

  /* This method returns the autonomous command that you want to run when auto starts
   * We get the selected auto from our autoChooser
  */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
