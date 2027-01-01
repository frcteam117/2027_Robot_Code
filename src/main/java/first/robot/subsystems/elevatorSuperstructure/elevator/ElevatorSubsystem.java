package first.robot.subsystems.elevatorSuperstructure.elevator;

import first.robot.subsystems.elevatorSuperstructure.elevator.ElevatorIO.ElevatorInputs;
import org.littletonrobotics.junction.Logger;

public class ElevatorSubsystem {

  private final ElevatorIO io;
  // private final ElevatorIOInputs inputs = new ElevatorIOInputs();
  private final ElevatorMutInputsAutoLogged inputs = new ElevatorMutInputsAutoLogged();
  // we're just gonna trust that the other subsystems wont edit the io :3
  public ElevatorSubsystem(ElevatorIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);
    // Logger.recordOutput("Elevator/State/x_99999999", inputs.getPositionRotations());

    // there's GOTTA be a better way but hey it works - checking if all the values are the same and
    // if so not updating
    if (!(ElevatorConstants.talonFXConfigs.Slot0.kS == ElevatorConstants.tunable_kS.getAsDouble()
        && ElevatorConstants.talonFXConfigs.Slot0.kV == ElevatorConstants.tunable_kV.getAsDouble()
        && ElevatorConstants.talonFXConfigs.Slot0.kA == ElevatorConstants.tunable_kA.getAsDouble()
        && ElevatorConstants.talonFXConfigs.Slot0.kP == ElevatorConstants.tunable_kP.getAsDouble()
        && ElevatorConstants.talonFXConfigs.Slot0.kD == ElevatorConstants.tunable_kD.getAsDouble()
        && ElevatorConstants.talonFXConfigs.Slot0.kG
            == ElevatorConstants.tunable_kG.getAsDouble())) {

      ElevatorConstants.talonFXConfigs.Slot0.kS = ElevatorConstants.tunable_kS.getAsDouble();
      ElevatorConstants.talonFXConfigs.Slot0.kV = ElevatorConstants.tunable_kV.getAsDouble();
      ElevatorConstants.talonFXConfigs.Slot0.kA = ElevatorConstants.tunable_kA.getAsDouble();
      ElevatorConstants.talonFXConfigs.Slot0.kP = ElevatorConstants.tunable_kP.getAsDouble();
      ElevatorConstants.talonFXConfigs.Slot0.kD = ElevatorConstants.tunable_kD.getAsDouble();
      ElevatorConstants.talonFXConfigs.Slot0.kG = ElevatorConstants.tunable_kG.getAsDouble();
      io.updateConfig();
    }
  }

  public ElevatorInputs getInputs() {
    return inputs;
  }

  public ElevatorIO getIO() {
    return io;
  }

  public void setNextPosition(double safeRotations) {
    double debugSafeRots = safeRotations;
    if (debugSafeRots < ElevatorConstants.bottomRotations) {
      debugSafeRots = ElevatorConstants.bottomRotations;
    }
    if (debugSafeRots > ElevatorConstants.topRotations) {
      debugSafeRots = ElevatorConstants.topRotations;
    }
    inputs.nextPositionRotations = debugSafeRots;
  }
}
