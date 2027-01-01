// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot.subsystems.elevatorSuperstructure.elevator;

import first.robot.util.CustomConversions;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.units.Unit;
import org.wpilib.units.Units;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.UnitConversions;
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
  

  private final ElevatorSim talonSimModel =
    new ElevatorSim(
        Models.linearPositionFromPhysicalConstants(
            DCMotor.getKrakenX60Foc(1),
            ElevatorConstants.mechanismMass,
            ElevatorConstants.mechanismPulleyRadius,
            ElevatorConstants.gearRatio),
        DCMotor.getKrakenX60Foc(1),
        CustomConversions.elevatorRotationsToMeters(ElevatorConstants.bottomRotations),
        CustomConversions.elevatorRotationsToMeters(ElevatorConstants.topRotations),
        true, // simulateGravity     
        CustomConversions.elevatorRotationsToMeters(ElevatorConstants.bottomRotations) // startingHeightMeters
    );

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

    double circumference = 2.0 * Math.PI * ElevatorConstants.mechanismPulleyRadius;

    double pulleyRotations = talonSimModel.getPosition() / circumference;
    double pulleyRPS = talonSimModel.getVelocity() / circumference;

    inputs.connected = true;
    inputs.positionRotations = pulleyRotations;
    inputs.velocityRotationsPerSec = pulleyRPS;
    inputs.appliedVolts = talonSimModel.getInput(0);
    inputs.currentAmps = Math.abs(talonSimModel.getMotorCurrent());
    inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
    inputs.odometryPositionsRotations = new double[] {inputs.positionRotations};

    talonFXSim.setSupplyVoltage(RobotController.getBatteryVoltage());
    var motorVoltage = talonFXSim.getMotorVoltageMeasure().in(Volts);

    talonSimModel.setInputVoltage(motorVoltage);
    talonSimModel.update(0.020);

    talonFXSim.setRawRotorPosition(pulleyRotations * ElevatorConstants.gearRatio);
    talonFXSim.setRotorVelocity(pulleyRPS * ElevatorConstants.gearRatio);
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

  public ElevatorSim getTalonSimModel() {
    return talonSimModel;
  }

  @Override
  public void updateConfig() {
    leaderTalon.getConfigurator().apply(ElevatorConstants.talonFXConfigs.Slot0);
  }
}
