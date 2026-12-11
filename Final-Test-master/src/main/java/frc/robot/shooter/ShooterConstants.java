package frc.robot.shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.MomentOfInertia;

public class ShooterConstants {

    public static final int MOTOR_ID = 23;

    public static final AngularVelocity TARGET_VELOCITY =
        RPM.of(3000);

    public static class PID {
        public static final double kP = 0.006;
        public static final double kI = 0.0;
        public static final double kD = 0.004;

        public static final double kS = 0.0;
        public static final double kV = 0.0;
        public static final double kA = 0.0;
    }

    public static class SimPID {
        public static final double kP = 0.1;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
    }

    public static class Mechanical {
        public static final MomentOfInertia J =
            KilogramSquareMeters.of(0.001);

        public static final double gearing = 1.0;
    }
}