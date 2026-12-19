package first.robot.subsystems.can_range;

import org.wpilib.command2.SubsystemBase;
import first.robot.subsystems.can_range.RangeIO.RangeIOInputs;

public class RangeSubsystem extends SubsystemBase {
  RangeIO rangeIO = null;

  public RangeSubsystem(RangeIO rangeIO) {
    this.rangeIO = rangeIO;
  }

  @Override
  public void periodic() {
    RangeIOInputs inputs = new RangeIOInputs();
    rangeIO.updateInputs(inputs);
  }
}
