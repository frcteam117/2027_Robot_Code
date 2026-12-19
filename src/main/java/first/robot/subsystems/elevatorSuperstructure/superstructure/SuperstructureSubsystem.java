package first.robot.subsystems.elevatorSuperstructure.superstructure;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import first.robot.subsystems.elevatorSuperstructure.arm.ArmConstants;
import first.robot.subsystems.elevatorSuperstructure.arm.ArmIO;
import first.robot.subsystems.elevatorSuperstructure.arm.ArmSubsystem;
import first.robot.subsystems.elevatorSuperstructure.elevator.*;
import first.robot.subsystems.elevatorSuperstructure.superstructure.SuperstructureIO.SuperstructureInputs;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristConstants;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristIO;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristSubsystem;

public class SuperstructureSubsystem extends SubsystemBase {

  private final ElevatorSubsystem elevator;
  private final ArmSubsystem arm;
  private final WristSubsystem wrist;

  private final SuperstructureInputs inputs;

  public SuperstructureSubsystem(ElevatorIO elevatorIO, ArmIO armIO, WristIO wristIO) {
    // System.out.println("HIJK " + ElevatorConstants.talonFXConfigs.Slot0.kS);
    elevator = new ElevatorSubsystem(elevatorIO);
    arm = new ArmSubsystem(armIO);
    wrist = new WristSubsystem(wristIO);

    inputs = new SuperstructureInputs(elevator.getInputs(), arm.getInputs(), wrist.getInputs());
  }

  @Override
  public void periodic() {
    elevator.periodic();
    arm.periodic();
    wrist.periodic();
  }

  public SuperstructureInputs getInputs() {
    return inputs;
  }

  public Command ElevatorTop(SuperstructureSubsystem soup) {
    return soup.runOnce(
        () -> {
          elevator.getIO().setPosition(ElevatorConstants.topRotations);
        });
  }

  public Command ElevatorMid(SuperstructureSubsystem soup) {
    return soup.runOnce(
        () -> {
          elevator.getIO().setPosition(ElevatorConstants.midRotations);
        });
  }

  public Command ElevatorBottom(SuperstructureSubsystem soup) {
    return soup.runOnce(
        () -> {
          elevator.getIO().setPosition(ElevatorConstants.bottomRotations);
        });
  }

  public Command WristUp(SuperstructureSubsystem soup) {
    return soup.run(
        () -> {
          wrist.getIO().setPosition(WristConstants.topRotations);
        });
  }

  public Command WristDown(SuperstructureSubsystem soup) {
    return soup.run(
        () -> {
          wrist.getIO().setPosition(WristConstants.bottomRotations);
        });
  }

  public Command WristMid(SuperstructureSubsystem soup) {
    return soup.run(
        () -> {
          wrist.getIO().setPosition(WristConstants.midRotations);
        });
  }

  public Command ArmUp(SuperstructureSubsystem soup) {
    return soup.run(
        () -> {
          arm.getIO().setPosition(ArmConstants.topRotations);
        });
  }

  public Command ArmMid(SuperstructureSubsystem soup) {
    return soup.run(
        () -> {
          arm.getIO().setPosition(ArmConstants.midRotations);
        });
  }

  public Command ArmDown(SuperstructureSubsystem soup) {
    return soup.run(
        () -> {
          arm.getIO().setPosition(ArmConstants.bottomRotations);
        });
  }
}
