// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import frc.robot.Constants.DriveConstants;
// import frc.robot.auto.*;
// import frc.robot.auto.plans.*;
import frc.robot.subsystems.SwerveDriveSubsystem;
import frc.utils.ControllerUtils;
import yams.mechanisms.swerve.utility.SwerveInputStream;

public class RobotContainer {
  // Controller Utils Instance
  private final ControllerUtils cutil = new ControllerUtils();

  // Auto Dropdown - Make dropdown variable and variables to be selected
  private final SendableChooser<String> m_chooser = new SendableChooser<>();
  private final String auto1 = "1";
  private final String auto2 = "2";
  private final String auto3 = "3";
  private final String auto4 = "4";
  private final String auto5 = "5";
  private final String auto6 = "6";
  private final String auto7 = "7";
  Command auto;

  // Subsystems
  private final SwerveDriveSubsystem swerve = new SwerveDriveSubsystem();

  // Commands

  private final SwerveInputStream driveStream =
      swerve
          .getAngularVelocityStream(
              cutil.getTriggerValue(Controllers.xbox_ly, 0.1, DriveConstants.joysticks.DRIVER),
              cutil.getTriggerValue(Controllers.xbox_lx, 0.1, DriveConstants.joysticks.DRIVER),
              cutil.getTriggerValue(Controllers.xbox_rx, 0.1, DriveConstants.joysticks.DRIVER))
          .withRobotRelative(
              () -> cutil.Boolsupplier(Controllers.xbox_lb, DriveConstants.joysticks.DRIVER))
          .withAllianceRelativeControl(
              () -> !cutil.Boolsupplier(Controllers.xbox_lb, DriveConstants.joysticks.DRIVER));

  public RobotContainer() {
    // Declare default command during Teleop Period as TeleopCmd(Driving Command)
    swerve.setDefaultCommand(
        swerve.drive(
            driveStream,
            cutil.getTriggerValue(Controllers.xbox_rx, 0.05, DriveConstants.joysticks.DRIVER)));

    // Add Auto options to dropdown and push to dashboard
    m_chooser.setDefaultOption("Auto[Rename Me]", auto1);
    m_chooser.addOption("Auto[Rename Me]", auto2);
    m_chooser.addOption("Auto[Rename Me]", auto3);
    m_chooser.addOption("Auto[Rename Me]", auto4);
    m_chooser.addOption("Auto[Rename Me]", auto5);
    m_chooser.addOption("Auto[Rename Me]", auto6);
    m_chooser.addOption("Auto[Rename Me]", auto7);
    SmartDashboard.putData("Auto Selector", m_chooser);
    SmartDashboard.putNumber("Auto Wait Time (Sec)", 0);

    // Configure Buttons Methods
    configureBindings();
  }

  private void configureBindings() {
    // Configure buttons
    // Prior Reference:
    // https://github.com/OysterRiverOverdrive/Charged-Up-2023-Atlas_Chainsaw/blob/main/src/main/java/frc/robot/RobotContainer.java
    cutil.supplier(Controllers.xbox_rb, DriveConstants.joysticks.DRIVER).onTrue(swerve.zeroGyro());

    cutil
        .supplier(Controllers.xbox_b, DriveConstants.joysticks.DRIVER)
        .onTrue(
            new FunctionalCommand(
                () -> {},
                () -> swerve.setXState(),
                num -> {},
                () -> cutil.Boolsupplier(Controllers.xbox_b, DriveConstants.joysticks.DRIVER),
                swerve));
  }

  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    // Return NOTHING, replace with command to be run in autonomous period
    // Prior Reference:
    // https://github.com/OysterRiverOverdrive/Charged-Up-2023-Atlas_Chainsaw/blob/main/src/main/java/frc/robot/RobotContainer.java

    switch (m_chooser.getSelected()) {
      default:
      case auto1:
        break;
      case auto2:
        break;
      case auto3:
        break;
      case auto4:
        break;
      case auto5:
        break;
      case auto6:
        break;
      case auto7:
        break;
    }
    // Create sequential command with the wait command first then run selected auto
    // auto =
    //     new SequentialCommandGroup(
    //         new BeginSleepCmd(drivetrain, SmartDashboard.getNumber("Auto Wait Time (Sec)", 0)),
    //         auto);
    return auto;
  }
}
