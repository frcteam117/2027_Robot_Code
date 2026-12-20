// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot.subsystems.elevatorSuperstructure.elevator;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.*;
import first.robot.generated.TunerConstants;

public class ElevatorIOSim implements ElevatorIO {
  // it feels weird to init the real motors in the sim class???
  // TODO: is this safe???? its what was in the docs!
  private final TalonFX
      leaderTalon; // = new TalonFX(ElevatorConstants.leaderCANID, TunerConstants.kCANBus);
  // private final TalonFX
  //     followerTalon; // = new TalonFX(ElevatorConstants.followerCANID,
  // TunerConstants.kCANBus);

  private final DCMotorSim talonSimModel =
      new DCMotorSim(
          Models.elevatorFromPhysicalConstants(
              DCMotor.getKrakenX60Foc(1),
              ElevatorConstants.mechanismMass,
              ElevatorConstants.mechanismPulleyRadius,
              ElevatorConstants.gearRatio),
          DCMotor.getKrakenX60Foc(1));

  // TalonFXSimState rightTalonFXSim;// = leaderTalon.getSimState();

  public ElevatorIOSim() {
    leaderTalon = new TalonFX(ElevatorConstants.leaderCANID, TunerConstants.kCANBus1);
    // followerTalon = new TalonFX(ElevatorConstants.followerCANID, TunerConstants.kCANBus);

    // followerTalon.setControl(
    //     new Follower(ElevatorConstants.leaderCANID, MotorAlignmentValue.Aligned));

    // talonFXSim = leaderTalon.getSimState();
    // System.out.println("HIJK2 " + ElevatorConstants.talonFXConfigs.Slot0.kS);
    leaderTalon.getConfigurator().apply(ElevatorConstants.talonFXConfigs);
    // followerTalon.getConfigurator().apply(talonFXConfigs);

    var talonFXSim = leaderTalon.getSimState();
    talonFXSim.Orientation = ChassisReference.CounterClockwise_Positive;
    talonFXSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(ElevatorMutInputs inputs) {
    var talonFXSim = getTalonSimState();
    var talonSimModel = getTalonSimModel();

    // Update simulation state
    // elevatorSim.setInputVoltage(MathUtil.clamp(elevatorAppliedVolts, -12.0, 12.0));
    // elevatorSim.update(0.02);

    // inputs.connected = true;
    // inputs.positionRotations = talonFXSim.getPosition().getValue();
    // inputs.velocityRotationsPerSec = talonFXSim.getVelocity().getValue();
    // inputs.appliedVolts = talonFXSim.getSupplyVoltage().getValue();
    // // -> should these be thru the simModel? theres no way to get these values from the
    // TalonFXSimState class
    // inputs.currentAmps = Math.abs(talonFXSim.getSupplyCurrent().getValueAsDouble());
    // inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};
    // inputs.odometryPositionsRotations = new double[] {inputs.positionRotations};

    inputs.connected = true;
    inputs.positionRotations = talonSimModel.getAngularPosition() / (Math.PI * 2); // convert radians -> rotations

    // this is in RPS, is RPM better?
    inputs.velocityRotationsPerSec =
        talonSimModel.getAngularVelocity() / (Math.PI * 2); // convert radians/s -> rotations/s
    // the interwebs says appliedVolts is the same as InputVoltage here, i hope it's right
    inputs.appliedVolts = talonSimModel.getInputVoltage();
    inputs.currentAmps = Math.abs(talonSimModel.getCurrentDraw());
    inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
    inputs.odometryPositionsRotations = new double[] {inputs.positionRotations};
    //
    // set the supply voltage of the TalonFX

    talonFXSim.setSupplyVoltage(RobotController.getBatteryVoltage());

    // get the motor voltage of the TalonFX
    var motorVoltage = talonFXSim.getMotorVoltageMeasure().in(Volts);

    // use the motor voltage to calculate new position and velocity
    // using WPILib's DCMotorSim class for physics simulation
    // TODO: add hardstops to non sim IO
    // also is this a good way to do the voltage? idk
    if (inputs.positionRotations > ElevatorConstants.topRotations) {
      inputs.positionRotations = ElevatorConstants.topRotations;
      talonSimModel.setInputVoltage(0);
    } else if (inputs.positionRotations < ElevatorConstants.bottomRotations) {
      inputs.positionRotations = ElevatorConstants.bottomRotations;
      talonSimModel.setInputVoltage(0);
    } else {
      talonSimModel.setInputVoltage(motorVoltage);
    }
    talonSimModel.update(0.020); // assume 20 ms loop time

    // apply the new rotor position and velocity to the TalonFX;
    // note that this is rotor position/velocity (before gear ratio), but
    // DCMotorSim returns mechanism position/velocity (after gear ratio)
    talonFXSim.setRawRotorPosition(
        talonSimModel.getAngularPosition() * (ElevatorConstants.gearRatio));
    talonFXSim.setRotorVelocity(
        talonSimModel.getAngularVelocity() * (ElevatorConstants.gearRatio));
  }

  //   @Override
  //   public void setOpenLoop(double output) {
  //     elevatorClosedLoop = false;
  //     elevatorAppliedVolts = output;
  //   }

  @Override
  public void setVelocity(double velocityRotationsPerSec) {
    VelocityVoltage velocityRequest = new VelocityVoltage(velocityRotationsPerSec);

    leaderTalon.setControl(velocityRequest);
  }

  @Override
  public void setPosition(double rotations) {
    // create a Motion Magic request, voltage output
    final MotionMagicVoltage m_request = new MotionMagicVoltage(0);

    // configure using gear ratios on real elevator, then make specific commands
    leaderTalon.setControl(m_request.withPosition(rotations));
  }

  // is this a safe way to do this? vvv
  public TalonFXSimState getTalonSimState() {
    return leaderTalon.getSimState();
  }

  public DCMotorSim getTalonSimModel() {
    return talonSimModel;
  }
}
// TODO: ask for help on the sim part, this IO structure isnt one im familiar
// with and idk what is right/wrong
