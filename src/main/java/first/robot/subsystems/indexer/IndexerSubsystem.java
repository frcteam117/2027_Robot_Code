package first.robot.subsystems.indexer;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine.Mechanism;

public class IndexerSubsystem extends SubsystemBase {
  public final IndexerIO io;
  private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();

  private double goalVelocity = 0;

  public IndexerSubsystem(IndexerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    var slot0 = IndexerConstants.slot0Configs;
    if (slot0.kS != IndexerConstants.tunable_kS.getAsDouble()
        || slot0.kV != IndexerConstants.tunable_kV.getAsDouble()
        || slot0.kA != IndexerConstants.tunable_kA.getAsDouble()
        || slot0.kP != IndexerConstants.tunable_kP.getAsDouble()
        || slot0.kI != IndexerConstants.tunable_kI.getAsDouble()
        || slot0.kD != IndexerConstants.tunable_kD.getAsDouble()) {
      slot0.kS = IndexerConstants.tunable_kS.getAsDouble();
      slot0.kV = IndexerConstants.tunable_kV.getAsDouble();
      slot0.kA = IndexerConstants.tunable_kA.getAsDouble();
      slot0.kP = IndexerConstants.tunable_kP.getAsDouble();
      slot0.kI = IndexerConstants.tunable_kI.getAsDouble();
      slot0.kD = IndexerConstants.tunable_kD.getAsDouble();
      io.updateConfig();
    }

    io.updateInputs(inputs);
    Logger.processInputs("Indexer", inputs);
    Logger.recordOutput("Indexer/goalRPS", goalVelocity);//This goes to the wrong place lol
  }

  public void setVelocity(double velocity) {
    goalVelocity = velocity;
    io.setVelocity(velocity);
  }

  public void setVoltage(double voltage) {
    goalVelocity = 0;
    io.setVoltage(voltage);
  }

  public void stop() {
    goalVelocity = 0;
    io.stop();
  }
}
