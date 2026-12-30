package first.robot.subsystems.indexer;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import first.robot.generated.TunerConstants;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristConstants;
import first.robot.subsystems.indexer.IndexerIO.IndexerIOInputs;

public class IndexerIOReal implements IndexerIO {
  public final TalonFX talonFX = new TalonFX(IndexerConstants.CAN_ID, IndexerConstants.kCANBus);

  public IndexerIOReal() {
    talonFX.getConfigurator().apply(IndexerConstants.talonFXConfigs);
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    inputs.connected = talonFX.isConnected();
    inputs.measuredRPS = talonFX.getVelocity().getValueAsDouble();
    inputs.appliedVolts = talonFX.getMotorVoltage().getValueAsDouble();
    inputs.currentAmps = Math.abs(talonFX.getSupplyCurrent().getValueAsDouble());
  }

  @Override
  public void updateConfig() {
    talonFX.getConfigurator().apply(IndexerConstants.slot0Configs);
  }

  @Override
  public void setVelocity(double velocityRPS) {
    VelocityVoltage velocityRequest = new VelocityVoltage(velocityRPS);

    talonFX.setControl(velocityRequest);
  }

  @Override
  public void setVoltage(double voltage) {
    voltage = Math.clamp(voltage, -12, 12);
    talonFX.setVoltage(voltage);
  }

  @Override
  public void stop() {
    talonFX.setVoltage(0);
  }
}
