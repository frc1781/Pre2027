package frc.robot.subsystems.conveyor;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Conveyor extends SubsystemBase {
  private final ConveyorIO io;
  private final ConveyorIOInputsAutoLogged inputs = new ConveyorIOInputsAutoLogged();

  @AutoLogOutput(key = "Conveyor/TargetVolts")
  private double targetVolts = 0.0;

  public Conveyor(ConveyorIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Conveyor", inputs);
    Logger.recordOutput("Conveyor/ActiveCommand",
        getCurrentCommand() != null ? getCurrentCommand().getName() : "NONE");
  }

  /** Runs the conveyor based on a duty-cycle supplier (-1.0 to 1.0), scaled to 12V. */
  public Command convey(DoubleSupplier setPoint) {
    return run(() -> {
          targetVolts = setPoint.getAsDouble() * 12.0;
          io.setVoltage(targetVolts);
        })
        .withName("ConveyorLoadFuel");
  }

  /** Reverses the conveyor at full speed (-12V) while fuel is present. */
  public Command unloadFuel(BooleanSupplier fuelPresent) {
    return run(() -> {
          targetVolts = fuelPresent.getAsBoolean() ? -12.0 : 0.0;
          io.setVoltage(targetVolts);
        })
        .withName("ConveyorUnloadFuel");
  }

  /** Stops the conveyor motor once and holds idle indefinitely. */
  public Command idle() {
    return startRun(() -> {
          targetVolts = 0.0;
          io.setVoltage(0.0);
        }, () -> {})
        .withName("ConveyorIdle");
  }
}
