// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.shooter.*;


public class RobotContainer {
  private final CommandXboxController m_driverController = new CommandXboxController(0);
  private Shooter shooter;

  public RobotContainer() {
    if (RobotBase.isSimulation()) {
      Shooter shooter = new Shooter(new ShooterIOSim());
      shooter.setDefaultCommand(shooter.setVelocity(100));
    }

    shooter = new Shooter(new ShooterIOTalonFX(23));

    configureBindings();
  }

  private void configureBindings() {
    m_driverController.a().onTrue(Shooter.setVelocity(100));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }


}
