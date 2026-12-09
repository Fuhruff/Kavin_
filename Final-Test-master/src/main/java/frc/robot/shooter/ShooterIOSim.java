// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.shooter;

import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class ShooterIOSim implements ShooterIO {
  private final FlywheelSim shooter;

  public ShooterIOSim() {
    shooter =
        new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                DCMotor.getKrakenX60(1),
                ShooterConstants.Mechanical.J.in(KilogramSquareMeters),
                ShooterConstants.Mechanical.gearing),
            DCMotor.getKrakenX60Foc(1));
  }


  @Override
  public void updateInputs(ShooterInputs inputs) {
    shooter.update(0.02);

    inputs.velocity = shooter.getAngularVelocity().in(RotationsPerSecond);
    inputs.appliedVoltage = shooter.getInputVoltage();
    inputs.statorCurrent = shooter.getCurrentDrawAmps();
    inputs.positionRadPerSec = 0.0;
  }

  @Override
  public void setVoltage(double volts) {
    shooter.setInputVoltage(volts);
  }

  @Override
  public void setVelocity(AngularVelocity velocityRadPerSec) {
  }
}
