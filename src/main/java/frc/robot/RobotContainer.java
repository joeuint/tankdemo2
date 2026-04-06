// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.FlyWheel;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.IntakeRollers;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.IntakeArm;

public class RobotContainer {
  private CommandXboxController m_driveCtrl = new CommandXboxController(0);

  private DriveTrain m_drive = new DriveTrain();
  private FlyWheel m_flyWheel = new FlyWheel();
  private IntakeArm m_intakeArm = new IntakeArm();
  private Intake m_intake = new Intake();
  private Indexer m_indexer = new Indexer();
  private IntakeRollers m_rollers = new IntakeRollers();

  public RobotContainer() {
    configureBindings();

    SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());
  }

  private void configureBindings() {
    m_drive.setDefaultCommand(
      m_drive.drive(
      () -> -m_driveCtrl.getLeftY(), 
      () -> -m_driveCtrl.getRightX())
    );

    m_driveCtrl.rightTrigger().whileTrue(m_flyWheel.setVelocityCmd());

    m_driveCtrl.leftTrigger().whileTrue(m_intake.setVoltageCmd(Volts.of(6 )));

    m_driveCtrl.leftBumper().onTrue(
      m_flyWheel.decrementVelocity(() -> RotationsPerSecond.of(10))
    );

    m_driveCtrl.rightBumper().onTrue(
      m_flyWheel.incrementVelocity(() -> RotationsPerSecond.of(10))
    );

    m_driveCtrl.pov(0).onTrue(
      m_intakeArm.setAngle(() -> Degrees.of(90))
    );

    m_driveCtrl.pov(270).onTrue(
      m_intakeArm.retract()
    );

    m_driveCtrl.pov(90).onTrue(
      m_intakeArm.extend()
    );

    m_driveCtrl.a().whileTrue(
      m_indexer.setVoltageCmd(() -> Volts.of(8)).alongWith(m_rollers.setVoltageCmd(() -> Volts.of(8))).withName("Rollers and Indexer")
    );
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
