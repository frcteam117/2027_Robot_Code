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
  }

  public ElevatorInputs getInputs() {
    return inputs;
  }

  public ElevatorIO getIO() {
    return io;
  }
}
