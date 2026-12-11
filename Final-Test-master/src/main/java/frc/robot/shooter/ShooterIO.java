package frc.robot.shooter;

import edu.wpi.first.units.measure.AngularVelocity;
import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {

    @AutoLog
    public class ShooterInputs {

        public double velocity = 0.0;
        public double position = 0.0;
        public double temp = 0.0;
        public double statorCurrent = 0.0;
        public double supplyCurrent = 0.0;
        public double appliedVoltage = 0.0;
        public double setpoint = 0.0;
    }

    public default void updateInputs(ShooterInputs inputs) {}

    public default void setVelocity(AngularVelocity velocity) {}

    public default void setVoltage(double volts) {}
}