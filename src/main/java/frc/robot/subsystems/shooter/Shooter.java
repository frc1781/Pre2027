package frc.robot.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class Shooter extends SubsystemBase {
  // Hardware & Tuning Constants
  public static final int LEFT_CAN_ID = 41;
  public static final int RIGHT_CAN_ID = 42;
  public static final String CAN_BUS = "rio";
  public static final double STATOR_CURRENT_LIMIT = 30.0;
  public static final double DEFAULT_KV = 0.12;
  public static final double DEFAULT_KP = 0.4;
  public static final double TOLERANCE_RPS = 3.0;
  public static final double CLEAR_VELOCITY_RPS = 75.0;
  public static final double CLEAR_TIME_SECONDS = 1.0;

  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

  @AutoLogOutput(key = "Shooter/TargetVelocityRPS")
  private double targetVelocityRPS = 0.0;

  private final LoggedNetworkNumber kPEntry =
      new LoggedNetworkNumber("/Tuning/Shooter/kP", DEFAULT_KP);
  private final LoggedNetworkNumber kVEntry =
      new LoggedNetworkNumber("/Tuning/Shooter/kV", DEFAULT_KV);
  private double lastKP = DEFAULT_KP;
  private double lastKV = DEFAULT_KV;

  /** Trigger that becomes true when both flywheels are within tolerance of a non-zero target. */
  public final Trigger atSetpoint = new Trigger(this::isAtSetpoint);

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);
    Logger.recordOutput("Shooter/ActiveCommand", 
      getCurrentCommand() != null ? getCurrentCommand().getName() : "NONE");
    // Automatically push updated PID gains if changed in NetworkTables/AdvantageScope
    double currentKP = kPEntry.get();
    double currentKV = kVEntry.get();
    if (currentKP != lastKP || currentKV != lastKV) {
      io.configurePID(currentKP, currentKV);
      lastKP = currentKP;
      lastKV = currentKV;
    }
  }

  /** Ramps both flywheels to the requested velocity (RPS) while active. */
  public Command spinUp(DoubleSupplier velocityRPS) {
    return run(() -> {
          targetVelocityRPS = velocityRPS.getAsDouble();
          io.setVelocity(targetVelocityRPS);
        })
        .withName("ShooterSpinUp");
  }

  /** Runs at clearing speed for 1 second to eject any half-fed balls, then stops. */
  public Command clearAndStop() {
    return run(() -> {
          targetVelocityRPS = CLEAR_VELOCITY_RPS;
          io.setVelocity(CLEAR_VELOCITY_RPS);
        })
        .withTimeout(CLEAR_TIME_SECONDS)
        .andThen(stop())
        .withName("ShooterClearAndStop");
  }

  /** Stops the shooter flywheels immediately. */
  public Command stop() {
    return startRun(() -> {
          targetVelocityRPS = 0.0;
          io.stop();
        }, () -> {})
        .withName("ShooterStop");
  }

  /** Returns true when both left and right flywheels are within tolerance of a non-zero target. */
  @AutoLogOutput(key = "Shooter/AtSetpoint")
  public boolean isAtSetpoint() {
    return targetVelocityRPS > 1.0
        && MathUtil.isNear(targetVelocityRPS, inputs.leftVelocityRPS, TOLERANCE_RPS)
        && MathUtil.isNear(targetVelocityRPS, inputs.rightVelocityRPS, TOLERANCE_RPS);
  }
}
