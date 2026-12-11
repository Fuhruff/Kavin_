package frc.robot.shooter;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {

    private final ShooterInputsAutoLogged[] inputs;
    private final ShooterIO[] io;

    public Shooter(ShooterIO... io) {

        this.io = io;

        inputs = new ShooterInputsAutoLogged[io.length];

        for (int i = 0; i < io.length; i++) {
            inputs[i] = new ShooterInputsAutoLogged();
        }
    }

    public Command setVelocity(AngularVelocity velocity) {

        return this.runOnce(() -> {

            for (ShooterIO motor : io) {
                motor.setVelocity(velocity);
            }

        });
    }

    public Command setVoltage(double volts) {

        return this.run(() -> {

            for (ShooterIO motor : io) {
                motor.setVoltage(volts);
            }

        }).finallyDo(() -> stop());
    }

    public Command stopCommand() {
        return this.runOnce(() -> stop());
    }

    private void stop() {

        for (ShooterIO motor : io) {
            motor.setVoltage(0.0);
        }
    }

    public boolean atSetpoint() {

        for (ShooterInputsAutoLogged input : inputs) {

            if (Math.abs(input.velocity - input.setpoint) > 2.0) {
                return false;
            }
        }

        return true;
    }

    @Override
    public void periodic() {

        for (int i = 0; i < io.length; i++) {

            io[i].updateInputs(inputs[i]);

            Logger.processInputs(
                "Shooter/Motor" + i,
                inputs[i]
            );
        }

        Logger.recordOutput(
            "Shooter/AtSetpoint",
            atSetpoint()
        );
    }
}