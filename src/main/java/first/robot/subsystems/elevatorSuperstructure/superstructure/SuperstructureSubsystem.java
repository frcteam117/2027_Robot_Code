package first.robot.subsystems.elevatorSuperstructure.superstructure;

import org.littletonrobotics.junction.Logger;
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

  private double lastSafeElevatorRotations = 0;
  private double lastSafeArmRotations = 0;
  private double lastSafeWristRotations = 0;

  private final SuperstructureInputs inputs;

  public SuperstructureSubsystem(ElevatorIO elevatorIO, ArmIO armIO, WristIO wristIO) {
    elevator = new ElevatorSubsystem(elevatorIO);
    arm = new ArmSubsystem(armIO);
    wrist = new WristSubsystem(wristIO);

    inputs =
        new SuperstructureInputs(elevator.getInputs(), arm.getInputs(), wrist.getInputs());
  }

  @Override
  public void periodic() {
    // Logger.recordOutput("Elevator/State/x_888888", elevator.getInputs().getPositionRotations());
    elevator.periodic();

    arm.periodic();

    wrist.periodic();
    //
    elevator.getIO().setPosition(elevator.getInputs().getNextPositionRotations());
    
    arm.getIO().setPosition(arm.getInputs().getNextPositionRotations());

    wrist.getIO().setPosition(wrist.getInputs().getNextPositionRotations());
    //
    double nextElevatorRots = 
          elevator.getInputs().getPositionRotations() +
          elevator.getInputs().getVelocityRotationsPerSec() * 0.02;

    double nextArmRots = 
          arm.getInputs().getPositionRotations() +
          arm.getInputs().getVelocityRotationsPerSec() * 0.02;

    double nextWristRots = 
          wrist.getInputs().getPositionRotations() +
          wrist.getInputs().getVelocityRotationsPerSec() * 0.02;
    // update simulation values for soup collision sim
    SuperstructureCommands.simulateSuperstructure(nextElevatorRots, nextArmRots, nextWristRots);
  }

  public SuperstructureInputs getInputs() {
    return inputs;
  }

  public void RequestElevatorPosition(
    double requestedRots) {
      Logger.recordOutput("Elevator/RequestedPositionRotations",requestedRots);
      //===
      double nextArmRots = 
        arm.getInputs().getPositionRotations() +
        arm.getInputs().getVelocityRotationsPerSec() * 0.02;
      double nextWristRots = 
          wrist.getInputs().getPositionRotations() +
          wrist.getInputs().getVelocityRotationsPerSec() * 0.02;

      Boolean isSafe = SuperstructureCommands.isStateSafe(
        requestedRots,
        nextArmRots,
        nextWristRots
      );

      if (isSafe) {
        lastSafeElevatorRotations = requestedRots;
        elevator.setNextPosition(requestedRots);
      }
      else {
        elevator.setNextPosition(lastSafeElevatorRotations);
      }
  }

  public Command RequestRaiseElevator(SuperstructureSubsystem soup) {
    return soup.run(
      () -> RequestElevatorPosition(
      elevator.getInputs().getNextPositionRotations() + ElevatorConstants.rotRate * 0.05));
  }
  public Command RequestLowerElevator(SuperstructureSubsystem soup) {
    return soup.run(
      () -> RequestElevatorPosition(
      elevator.getInputs().getNextPositionRotations() - ElevatorConstants.rotRate * 0.05));
  }

  //===
  public void RequestArmPosition(
    double requestedRots) {
      Logger.recordOutput("Arm/RequestedPositionRotations",requestedRots);
      //===
      double nextElevatorRots = 
        elevator.getInputs().getPositionRotations() +
        elevator.getInputs().getVelocityRotationsPerSec() * 0.02;
      double nextWristRots = 
          wrist.getInputs().getPositionRotations() +
          wrist.getInputs().getVelocityRotationsPerSec() * 0.02;

      Boolean isSafe = SuperstructureCommands.isStateSafe(
        nextElevatorRots,
        requestedRots,
        nextWristRots
      );

      if (isSafe) {
        lastSafeArmRotations = requestedRots;
        arm.setNextPosition(requestedRots);
      }
      else {
        arm.setNextPosition(lastSafeArmRotations);
      }
  }

  public Command RequestRaiseArm(SuperstructureSubsystem soup) {
    return soup.run(
      () -> RequestArmPosition(
      arm.getInputs().getNextPositionRotations() + ArmConstants.rotRate * 0.05));
  }
  public Command RequestLowerArm(SuperstructureSubsystem soup) {
    return soup.run(
      () -> RequestArmPosition(
      arm.getInputs().getNextPositionRotations() - ArmConstants.rotRate * 0.05));
  }

  //===
  // NOTE: if the tuning values are dif in sim,
  // replace getPositionRotations with getNextPositionRotations to test simulation :3
  public void RequestWristPosition(double requestedRots) {
      Logger.recordOutput("Wrist/RequestedPositionRotations",requestedRots);
      //===
      double nextElevatorRots = 
        elevator.getInputs().getPositionRotations() +
        elevator.getInputs().getVelocityRotationsPerSec() * 0.02;
      double nextArmRots = 
          arm.getInputs().getPositionRotations() +
          arm.getInputs().getVelocityRotationsPerSec() * 0.02;

      Boolean isSafe = SuperstructureCommands.isStateSafe(
        nextElevatorRots,
        nextArmRots,
        requestedRots
      );

      if (isSafe) {
        lastSafeWristRotations = requestedRots;
        wrist.setNextPosition(requestedRots);
      }
      else {
        wrist.setNextPosition(lastSafeWristRotations);
      }
  }

  public Command RequestRaiseWrist(SuperstructureSubsystem soup) {
    return soup.run(
      () -> RequestWristPosition(
      wrist.getInputs().getNextPositionRotations() + WristConstants.rotRate * 0.05));
  }
  public Command RequestLowerWrist(SuperstructureSubsystem soup) {
    return soup.run(
      () -> RequestWristPosition(
      wrist.getInputs().getNextPositionRotations() - WristConstants.rotRate * 0.05));
  }

  //===

  // raises/lowers elevator without checking for collision stuff - NOT TO BE USED UNLESS DEBUGGING
  // BC MAY RISK ROBOT MECHS
  // public Command RaiseElevatorDebugCommand(SuperstructureSubsystem soup) {
  //   return soup.runOnce(
  //       () ->
  //           elevator.setNextPosition(
  //               elevator.getInputs().getNextPositionRotations() + ElevatorConstants.rotRate));
  // }

  // public Command LowerElevatorDebugCommand(SuperstructureSubsystem soup) {
  //   return soup.runOnce(
  //       () ->
  //           elevator.setNextPosition(
  //               elevator.getInputs().getNextPositionRotations() - ElevatorConstants.rotRate));
  // }
}
