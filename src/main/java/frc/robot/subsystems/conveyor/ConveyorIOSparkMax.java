package frc.robot.subsystems.conveyor;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

public class ConveyorIOSparkMax implements ConveyorIO {
  private final SparkMax motor;

  public static final int MOTOR_CAN_ID = 46;
  public static final int CURRENT_LIMIT_AMPS = 40;

  public ConveyorIOSparkMax() {
    motor = new SparkMax(MOTOR_CAN_ID, MotorType.kBrushless);

    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(IdleMode.kCoast);
    config.smartCurrentLimit(CURRENT_LIMIT_AMPS);
    config.inverted(true);
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(ConveyorIOInputs inputs) {
    // Check if the CAN bus is reporting active faults or zero bus voltage to determine connection
    inputs.connected = motor.getBusVoltage() > 0.0 && !motor.hasActiveFault();
    inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
    inputs.currentAmps = motor.getOutputCurrent();
  }

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(volts);
  }
}
