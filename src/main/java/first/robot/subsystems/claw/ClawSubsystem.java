package first.robot.subsystems.claw;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class ClawSubsystem extends SubsystemBase {

  // change to get IDs from constants once ported into actual repo vvv
  private final ClawIO io;
  // private final ElevatorIOInputs inputs = new ElevatorIOInputs();
  private final ClawIOInputsAutoLogged inputs = new ClawIOInputsAutoLogged();

  public ClawSubsystem(ClawIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Claw", inputs);
  }

  public Command runForward(ClawSubsystem claw) {
    return claw.run(
        () -> {
          io.setVelocity(1);
        });
  }

  public Command stop(ClawSubsystem claw) {
    return claw.run(
        () -> {
          io.setVelocity(0);
        });
  }

  // TODO: ADJUST ONCE GEAR RATIOS ARE KNOWN!!!
  // also idk if requesting every loop even when not moving is best? but we shall find out
}
