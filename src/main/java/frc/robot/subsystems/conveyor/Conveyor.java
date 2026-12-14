package frc.robot.subsystems.conveyor;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class Conveyor extends SubsystemBase {
  private final ConveyorIO io;
  private final ConveyorIOInputsAutoLogged inputs = new ConveyorIOInputsAutoLogged();

  public Conveyor(ConveyorIO io) {
    this.io = io;
    Logger.recordOutput("Conveyor/currentCommand", "notStarted");
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Conveyor", inputs);
  }

  /** Runs the conveyor based on a duty-cycle supplier (-1.0 to 1.0), scaled to 12V. */
  public Command convey(DoubleSupplier setPoint) {
    return Commands.run(
        () -> {
          double volts = setPoint.getAsDouble() * 12.0;
          io.setVoltage(volts);
          Logger.recordOutput("Conveyor/currentCommand", "loadFuel");
          Logger.recordOutput("Conveyor/targetVolts", volts);
        },
        this);
  }

  /** Reverses the conveyor at full speed (-12V) while fuel is present. */
  public Command unloadFuel(BooleanSupplier fuelPresent) {
    return Commands.run(
        () -> {
          double volts = fuelPresent.getAsBoolean() ? -12.0 : 0.0;
          io.setVoltage(volts);
          Logger.recordOutput("Conveyor/currentCommand", "unloadFuel");
          Logger.recordOutput("Conveyor/targetVolts", volts);
        },
        this);
  }

  /** Stops the conveyor motor. */
  public Command idle() {
    return Commands.runOnce(
        () -> {
          io.setVoltage(0.0);
          Logger.recordOutput("Conveyor/currentCommand", "idle");
          Logger.recordOutput("Conveyor/targetVolts", 0.0);
        },
        this);
  }
}

