package frc.robot.shooter;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class ShooterIOTalonFX implements ShooterIO {

    private final TalonFX shooter;

    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Angle> position;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Voltage> volts;
    private final StatusSignal<Temperature> temp;

    private final VelocityVoltage request =
        new VelocityVoltage(0);

    private double setpoint = 0.0;

    public ShooterIOTalonFX(int id) {

        shooter = new TalonFX(id);

        TalonFXConfiguration config =
            new TalonFXConfiguration();

        // PID
        config.Slot0.kP = ShooterConstants.PID.kP;
        config.Slot0.kI = ShooterConstants.PID.kI;
        config.Slot0.kD = ShooterConstants.PID.kD;

        // Feedforward
        config.Slot0.kS = ShooterConstants.PID.kS;
        config.Slot0.kV = ShooterConstants.PID.kV;
        config.Slot0.kA = ShooterConstants.PID.kA;

        config.Slot0.StaticFeedforwardSign =
            StaticFeedforwardSignValue.UseVelocitySign;

        // Gear ratio
        config.Feedback.SensorToMechanismRatio =
            ShooterConstants.Mechanical.gearing;

        // Current limits
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 80.0;

        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 80.0;

        config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.1;

        // Apply configuration
        shooter.getConfigurator().apply(config);

        // Initialize sensor signals
        velocity = shooter.getVelocity();
        position = shooter.getPosition();
        statorCurrent = shooter.getStatorCurrent();
        supplyCurrent = shooter.getSupplyCurrent();
        volts = shooter.getMotorVoltage();
        temp = shooter.getDeviceTemp();

        BaseStatusSignal.setUpdateFrequencyForAll(
            50.0,
            velocity,
            position,
            statorCurrent,
            supplyCurrent,
            volts,
            temp
        );

        shooter.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(ShooterInputs inputs) {

        BaseStatusSignal.refreshAll(
            velocity,
            position,
            statorCurrent,
            supplyCurrent,
            volts,
            temp
        );

        inputs.velocity = velocity.getValueAsDouble();
        inputs.position = position.getValueAsDouble();
        inputs.statorCurrent = statorCurrent.getValueAsDouble();
        inputs.supplyCurrent = supplyCurrent.getValueAsDouble();
        inputs.appliedVoltage = volts.getValueAsDouble();
        inputs.temp = temp.getValueAsDouble();
        inputs.setpoint = setpoint;
    }

    @Override
    public void setVelocity(AngularVelocity velocity) {

        setpoint = velocity.in(RotationsPerSecond);

        shooter.setControl(
            request.withVelocity(setpoint)
        );
    }

    @Override
    public void setVoltage(double volts) {
        setpoint = 0.0;
        shooter.setVoltage(volts);
    }
}