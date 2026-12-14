package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

public class ShooterIOTalonFX implements ShooterIO {
  private final TalonFX leftShooter;
  private final TalonFX rightShooter;

  private final VelocityVoltage velocityReq = new VelocityVoltage(0).withSlot(0);
  private final NeutralOut neutralOut = new NeutralOut();

  private final StatusSignal<AngularVelocity> leftVelocity;
  private final StatusSignal<Voltage> leftVoltage;
  private final StatusSignal<Current> leftCurrent;

  private final StatusSignal<AngularVelocity> rightVelocity;
  private final StatusSignal<Voltage> rightVoltage;
  private final StatusSignal<Current> rightCurrent;

  public ShooterIOTalonFX() {
    CANBus canBus = new CANBus(Shooter.CAN_BUS);
    leftShooter = new TalonFX(Shooter.LEFT_CAN_ID, canBus);
    rightShooter = new TalonFX(Shooter.RIGHT_CAN_ID, canBus);

    Slot0Configs slot0 = new Slot0Configs().withKV(Shooter.DEFAULT_KV).withKP(Shooter.DEFAULT_KP);

    TalonFXConfiguration leftConfig =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs().withStatorCurrentLimit(Shooter.STATOR_CURRENT_LIMIT))
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withInverted(InvertedValue.CounterClockwise_Positive))
            .withSlot0(slot0);

    TalonFXConfiguration rightConfig =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs().withStatorCurrentLimit(Shooter.STATOR_CURRENT_LIMIT))
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withSlot0(slot0);

    leftShooter.getConfigurator().apply(leftConfig);
    rightShooter.getConfigurator().apply(rightConfig);

    leftVelocity = leftShooter.getVelocity();
    leftVoltage = leftShooter.getMotorVoltage();
    leftCurrent = leftShooter.getSupplyCurrent();

    rightVelocity = rightShooter.getVelocity();
    rightVoltage = rightShooter.getMotorVoltage();
    rightCurrent = rightShooter.getSupplyCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, leftVelocity, leftVoltage, leftCurrent, rightVelocity, rightVoltage, rightCurrent);
    leftShooter.optimizeBusUtilization();
    rightShooter.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    var leftStatus = BaseStatusSignal.refreshAll(leftVelocity, leftVoltage, leftCurrent);
    var rightStatus = BaseStatusSignal.refreshAll(rightVelocity, rightVoltage, rightCurrent);

    inputs.leftConnected = leftStatus.isOK();
    inputs.leftVelocityRPS = leftVelocity.getValueAsDouble();
    inputs.leftAppliedVolts = leftVoltage.getValueAsDouble();
    inputs.leftSupplyCurrentAmps = leftCurrent.getValueAsDouble();

    inputs.rightConnected = rightStatus.isOK();
    inputs.rightVelocityRPS = rightVelocity.getValueAsDouble();
    inputs.rightAppliedVolts = rightVoltage.getValueAsDouble();
    inputs.rightSupplyCurrentAmps = rightCurrent.getValueAsDouble();
  }

  @Override
  public void setVelocity(double velocityRPS) {
    leftShooter.setControl(velocityReq.withVelocity(velocityRPS));
    rightShooter.setControl(velocityReq.withVelocity(velocityRPS));
  }

  @Override
  public void stop() {
    leftShooter.setControl(neutralOut);
    rightShooter.setControl(neutralOut);
  }

  @Override
  public void configurePID(double kP, double kV) {
    Slot0Configs slot0 = new Slot0Configs().withKP(kP).withKV(kV);
    leftShooter.getConfigurator().apply(slot0);
    rightShooter.getConfigurator().apply(slot0);
  }
}
