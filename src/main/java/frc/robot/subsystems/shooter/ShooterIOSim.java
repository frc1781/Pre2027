package frc.robot.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class ShooterIOSim implements ShooterIO {
  private final DCMotorSim leftSim;
  private final DCMotorSim rightSim;

  private final PIDController leftPID = new PIDController(Shooter.DEFAULT_KP, 0.0, 0.0);
  private final PIDController rightPID = new PIDController(Shooter.DEFAULT_KP, 0.0, 0.0);
  private SimpleMotorFeedforward ff = new SimpleMotorFeedforward(0.0, Shooter.DEFAULT_KV);

  private boolean closedLoop = false;
  private double targetRPS = 0.0;
  private double leftVolts = 0.0;
  private double rightVolts = 0.0;

  public ShooterIOSim() {
    DCMotor motor = DCMotor.getKrakenX60(1);
    leftSim = new DCMotorSim(LinearSystemId.createDCMotorSystem(motor, 0.004, 1.0), motor);
    rightSim = new DCMotorSim(LinearSystemId.createDCMotorSystem(motor, 0.004, 1.0), motor);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    if (closedLoop) {
      double leftVelRPS = leftSim.getAngularVelocityRPM() / 60.0;
      double rightVelRPS = rightSim.getAngularVelocityRPM() / 60.0;

      leftVolts = ff.calculate(targetRPS) + leftPID.calculate(leftVelRPS, targetRPS);
      rightVolts = ff.calculate(targetRPS) + rightPID.calculate(rightVelRPS, targetRPS);
    }

    leftVolts = MathUtil.clamp(leftVolts, -12.0, 12.0);
    rightVolts = MathUtil.clamp(rightVolts, -12.0, 12.0);

    leftSim.setInputVoltage(leftVolts);
    rightSim.setInputVoltage(rightVolts);
    leftSim.update(0.02);
    rightSim.update(0.02);

    inputs.leftConnected = true;
    inputs.leftVelocityRPS = leftSim.getAngularVelocityRPM() / 60.0;
    inputs.leftAppliedVolts = leftVolts;
    inputs.leftSupplyCurrentAmps = leftSim.getCurrentDrawAmps();

    inputs.rightConnected = true;
    inputs.rightVelocityRPS = rightSim.getAngularVelocityRPM() / 60.0;
    inputs.rightAppliedVolts = rightVolts;
    inputs.rightSupplyCurrentAmps = rightSim.getCurrentDrawAmps();
  }

  @Override
  public void setVelocity(double velocityRPS) {
    closedLoop = true;
    targetRPS = velocityRPS;
  }

  @Override
  public void stop() {
    closedLoop = false;
    targetRPS = 0.0;
    leftVolts = 0.0;
    rightVolts = 0.0;
  }

  @Override
  public void configurePID(double kP, double kV) {
    leftPID.setP(kP);
    rightPID.setP(kP);
    ff = new SimpleMotorFeedforward(0.0, kV);
  }
}
