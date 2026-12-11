package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.shooter.*;

public class RobotContainer {

    private final CommandXboxController m_driverController =
        new CommandXboxController(0);

    private final Shooter shooter;

    public RobotContainer() {

        if (RobotBase.isSimulation()) {

            shooter = new Shooter(
                new ShooterIOSim()
            );

        } else {

            shooter = new Shooter(
                new ShooterIOTalonFX(
                    ShooterConstants.MOTOR_ID
                )
            );
        }

        configureBindings();
    }

    private void configureBindings() {

        
        m_driverController.a().onTrue(
            shooter.setVelocity(
                ShooterConstants.TARGET_VELOCITY
            )
        );

        
        m_driverController.b().onTrue(
            shooter.stopCommand()
        );

        
        m_driverController.x().whileTrue(
            shooter.setVoltage(3.0)
        );
    }

    public Command getAutonomousCommand() {

        return Commands.print(
            "No autonomous command configured"
        );
    }
}