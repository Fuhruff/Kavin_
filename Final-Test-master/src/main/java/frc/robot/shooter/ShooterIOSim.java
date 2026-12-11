package frc.robot.shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class ShooterIOSim implements ShooterIO {

    private final FlywheelSim shooter;

    private final PIDController pid = new PIDController(
        ShooterConstants.SimPID.kP,
        ShooterConstants.SimPID.kI,
        ShooterConstants.SimPID.kD
    );

    private double setpoint = 0.0;
    private double position = 0.0;
    private boolean closedLoop = false;

    public ShooterIOSim() {

        DCMotor motor = DCMotor.getKrakenX60(1);

        shooter = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                motor,
                ShooterConstants.Mechanical.J
                    .in(KilogramSquareMeters),
                ShooterConstants.Mechanical.gearing
            ),
            motor
        );
    }

    @Override
    public void updateInputs(ShooterInputs inputs) {

        if (closedLoop) {

            double velocity = shooter.getAngularVelocity()
                .in(RotationsPerSecond);

            double voltage = pid.calculate(
                velocity,
                setpoint
            );

            shooter.setInputVoltage(
                MathUtil.clamp(voltage, -12.0, 12.0)
            );
        }

        shooter.update(0.02);

        double velocity = shooter.getAngularVelocity()
            .in(RotationsPerSecond);

        position += velocity * 0.02;

        inputs.velocity = velocity;
        inputs.position = position;
        inputs.appliedVoltage = shooter.getInputVoltage();
        inputs.statorCurrent = Math.abs(
            shooter.getCurrentDrawAmps()
        );
        inputs.setpoint = setpoint;
    }

    @Override
    public void setVelocity(AngularVelocity velocity) {

        setpoint = velocity.in(RotationsPerSecond);

        if (!closedLoop) {
            pid.reset();
        }

        closedLoop = true;
    }

    @Override
    public void setVoltage(double volts) {

        closedLoop = false;
        setpoint = 0.0;

        shooter.setInputVoltage(
            MathUtil.clamp(volts, -12.0, 12.0)
        );
    }
}