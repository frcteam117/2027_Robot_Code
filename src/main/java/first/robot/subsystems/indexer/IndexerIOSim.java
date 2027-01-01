package first.robot.subsystems.indexer;

import static org.wpilib.units.Units.*;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.LinearSystemSim;
import org.wpilib.system.RobotController;

import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.robot.generated.TunerConstants;
import first.robot.subsystems.claw.ClawConstants;

public class IndexerIOSim implements IndexerIO {
  private final TalonFX talon;
  private final FlywheelSim simModel = new FlywheelSim(
      Models.angularVelocityFromPhysicalConstants(
          DCMotor.getKrakenX60(1), IndexerConstants.simMOI, IndexerConstants.gearRatio),
      DCMotor.getKrakenX60(1));

  public IndexerIOSim() {
    talon = new TalonFX(IndexerConstants.CAN_ID, IndexerConstants.kCANBus);
    talon.getSimState().setMotorType(TalonFXSimState.MotorType.KrakenX60);
    

    talon.getConfigurator().apply(IndexerConstants.talonFXConfigs);
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    var talonFXSim = talon.getSimState();
    talonFXSim.setSupplyVoltage(RobotController.getBatteryVoltage());
    var motorVoltage = talonFXSim.getMotorVoltageMeasure().in(Volts);
    simModel.setInputVoltage(motorVoltage);
    simModel.update(0.020); // TODO: THIS COULD POSSIBLY BE WRONG

    talonFXSim.setRotorVelocity(simModel.getAngularVelocity() * (IndexerConstants.gearRatio) / (2 * Math.PI));

    inputs.connected = true;
    inputs.measuredRPS = simModel.getAngularVelocity() / (2 * Math.PI);
    inputs.appliedVolts = simModel.getInputVoltage();
    inputs.currentAmps = Math.abs(simModel.getMotorCurrent());
  }

  @Override
  public void updateConfig() {
    talon.getConfigurator().apply(IndexerConstants.slot0Configs);
  }

  @Override
  public void setVelocity(double velocityRPS) {
    VelocityVoltage velocityRequest = new VelocityVoltage(velocityRPS);

    talon.setControl(velocityRequest);
  }

  @Override
  public void setVoltage(double voltage) {
    voltage = Math.clamp(voltage, -12, 12);
    talon.setVoltage(voltage);
  }

  @Override
  public void stop() {
    talon.setVoltage(0);
  }
}
