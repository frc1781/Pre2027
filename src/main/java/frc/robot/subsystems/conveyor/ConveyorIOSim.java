package frc.robot.subsystems.conveyor;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class ConveyorIOSim implements ConveyorIO {
  private final DCMotorSim sim;
  private double appliedVolts = 0.0;

  public ConveyorIOSim() {
    // Models a standard NEO motor with a 1:1 gearing and low moment of inertia (0.001 kg*m^2)
    DCMotor gearbox = DCMotor.getNEO(1);
    sim = new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, 0.001, 1.0), gearbox);
  }

  @Override
  public void updateInputs(ConveyorIOInputs inputs) {
    sim.setInputVoltage(appliedVolts);
    sim.update(0.02); // 20ms periodic loop

    inputs.connected = true;
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = sim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
  }
}

