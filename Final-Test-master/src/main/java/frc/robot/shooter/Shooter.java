// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.shooter;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.shooter.ShooterIO.ShooterInputs;

import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
  private ShooterInputs[] inputs;
  private ShooterIO[] io;


  public Shooter(ShooterIO... io) {
    this.io = io;
    inputs = new ShooterInputs[io.length];
    for (int i = 0; i < io.length; i++) {
      inputs[i] = new ShooterInputs();
    }
  }

  public Command setVelocity(AngularVelocity radPerSec) {
    return this.runOnce(
        () -> {
          for (int i = 0; i < io.length; i++) {
            io[i].setVelocity(radPerSec);
          }
        });
  }


  public Command setVoltage(double volts) {
    return Commands.run(
            () -> {
              for (int i = 0; i < io.length; i++) {
                io[i].setVoltage(volts);
              }
            })
        .finallyDo(
            () -> {
              this.stopAll();
            });
  }

  private void stopAll() {
    for (int i = 0; i < io.length; i++) {
      io[i].setVoltage(0.0);
    }
  }

  @Override
  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      Logger.processInputs("Shooter" + i, inputs[i]);
    }
   
  }
}
