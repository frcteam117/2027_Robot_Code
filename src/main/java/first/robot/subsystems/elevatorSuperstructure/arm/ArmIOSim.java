package first.robot.subsystems.elevatorSuperstructure.arm;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Voltage;
import org.wpilib.simulation.*;
import first.robot.generated.TunerConstants;

import org.wpilib.math.system.DCMotor;

public class ArmIOSim implements ArmIO {
  private final TalonFX talon;

  private final DCMotorSim talonSimModel =
      new DCMotorSim(
          Models.angularPositionFromPhysicalConstants(
              DCMotor.getKrakenX60Foc(1), ArmConstants.mechanismMOI, ArmConstants.gearRatio),
          DCMotor.getKrakenX60Foc(1));

  public ArmIOSim() {
    talon = new TalonFX(ArmConstants.CANID, TunerConstants.kCANBus1);
    talon.getConfigurator().apply(ArmConstants.talonFXConfigs);
    var talonFXSim = talon.getSimState();
    talonFXSim.Orientation = ChassisReference.CounterClockwise_Positive;
    talonFXSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(ArmMutInputs inputs) {
    var talonFXSim = getTalonSimState();
    var talonSimModel = getTalonSimModel();

    inputs.connected = true;
    inputs.positionRotations = talonSimModel.getAngularPosition() / (Math.PI * 2); // convert radians -> rotations
    // this is in RPS, is RPM better?
    inputs.velocityRotationsPerSec =
        talonSimModel.getAngularVelocity() / (Math.PI * 2); // convert radians/s -> rotations/s
    // the interwebs says appliedVolts is the same as InputVoltage here, i hope it's right
    inputs.appliedVolts = talonSimModel.getInputVoltage();
    inputs.currentAmps = Math.abs(talonSimModel.getMotorCurrent());
    inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
    inputs.odometryPositionsRotations = new double[] {inputs.positionRotations};
    //

    // set the supply voltage of the TalonFX
    talonFXSim.setSupplyVoltage(RobotController.getBatteryVoltage());

    // get the motor voltage of the TalonFX
    var motorVoltage = talonFXSim.getMotorVoltageMeasure();

    // use the motor voltage to calculate new position and velocity
    // using WPILib's DCMotorSim class for physics simulation
<<<<<<< HEAD
    talonSimModel.setInputVoltage(motorVoltage);
    // }
    talonSimModel.update(0.020);
=======
    // if (inputs.positionRotations > ArmConstants.topRotations) {
    //   inputs.positionRotations = ArmConstants.topRotations;
    //   talonSimModel.setInputVoltage(0);
    // } else if (inputs.positionRotations < ArmConstants.bottomRotations) {
    //   inputs.positionRotations = ArmConstants.bottomRotations;
    //   talonSimModel.setInputVoltage(0);
    // } else {
    //   talonSimModel.setInputVoltage(motorVoltage.in(Volts));
    // }
    talonSimModel.setInputVoltage(motorVoltage.in(Volts));
    talonSimModel.update(0.020); // assume 20 ms loop time
>>>>>>> object-detection-and-soup-tuning

    // apply the new rotor position and velocity to the TalonFX;
    // note that this is rotor position/velocity (before gear ratio), but
    // DCMotorSim returns mechanism position/velocity (after gear ratio)
    talonFXSim.setRawRotorPosition(
        UnitConversions.radiansToRotations(talonSimModel.getAngularPosition()) * (ArmConstants.gearRatio));
    talonFXSim.setRotorVelocity(
        UnitConversions.radiansToRotations(talonSimModel.getAngularVelocity()) * (ArmConstants.gearRatio));
  }
  //   @Override
  //   public void setOpenLoop(double output) {
  //     elevatorClosedLoop = false;
  //     elevatorAppliedVolts = output;
  //   }

  @Override
  public void setVelocity(double velocityRotationsPerSec) {
    VelocityVoltage velocityRequest = new VelocityVoltage(velocityRotationsPerSec);

    talon.setControl(velocityRequest);
  }

  @Override
  public void setPosition(double rotations) {
    final MotionMagicVoltage m_request = new MotionMagicVoltage(0);
    // configure using gear ratios on real elevator, then make specific commands
    talon.setControl(m_request.withPosition(rotations));
  }

  // is this a safe way to do this? vvv
  public TalonFXSimState getTalonSimState() {
    return talon.getSimState();
  }

  public DCMotorSim getTalonSimModel() {
    return talonSimModel;
  }

  @Override
  public void updateConfig() {
    talon.getConfigurator().apply(ArmConstants.talonFXConfigs.Slot0);
  }
}
