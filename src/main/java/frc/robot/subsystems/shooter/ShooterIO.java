package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    public boolean leftConnected = false;
    public double leftVelocityRPS = 0.0;
    public double leftAppliedVolts = 0.0;
    public double leftSupplyCurrentAmps = 0.0;

    public boolean rightConnected = false;
    public double rightVelocityRPS = 0.0;
    public double rightAppliedVolts = 0.0;
    public double rightSupplyCurrentAmps = 0.0;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ShooterIOInputs inputs) {}

  /** Run both flywheels closed-loop at the requested velocity in rotations per second (RPS). */
  public default void setVelocity(double velocityRPS) {}

  /** Stop both flywheels (coast). */
  public default void stop() {}

  /** Update PID and feedforward gains on the motor controllers. */
  public default void configurePID(double kP, double kV) {}
}
