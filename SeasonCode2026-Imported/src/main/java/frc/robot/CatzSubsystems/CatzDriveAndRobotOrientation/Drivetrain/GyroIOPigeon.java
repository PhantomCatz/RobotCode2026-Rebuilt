package frc.robot.CatzSubsystems.CatzDriveAndRobotOrientation.Drivetrain;

import static frc.robot.CatzSubsystems.CatzDriveAndRobotOrientation.Drivetrain.DriveConstants.GYRO_ID;


import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;


import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import org.wpilib.math.util.Units;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/** IO implementation for Pigeon2 */
public class GyroIOPigeon implements GyroIO {

  private final Pigeon2 pigeon;
  private final CANPort PIGEON_BUS_ID = CANPort.CAN_S4;
  private final StatusSignal<Angle> yaw;
  private final StatusSignal<AngularVelocity> yawVelocity;

  public GyroIOPigeon() {
    pigeon = new Pigeon2(GYRO_ID, new CANBus(PIGEON_BUS_ID)); // TODO why different than shoving in the id of the bus may need the * since it is on the CAN FD bus
    yaw = pigeon.getYaw();
    yawVelocity = pigeon.getAngularVelocityZWorld();

    pigeon.getConfigurator().apply(new Pigeon2Configuration());
    pigeon.getConfigurator().setYaw(0.0);
    // pigeon.getConfigurator().apply(new GyroTrimConfigs().withGyroScalarZ(-3)); //brute force gyro correction code

    yaw.setUpdateFrequency(DriveConstants.GYRO_UPDATE_FREQUENCY);
    yawVelocity.setUpdateFrequency(100.0);
    pigeon.optimizeBusUtilization();
    // CANBusManager.register(PIGEON_BUS_ID, yaw, yawVelocity);
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.gyroConnected = BaseStatusSignal.refreshAll(yaw, yawVelocity).isOK();
    inputs.gyroYawVel = Units.degreesToRadians(yawVelocity.getValueAsDouble());
    // if(Math.signum(inputs.gyroYawVel) == 1){
    //   inputs.gyroAngle = yaw.getValueAsDouble() * 0.99;
    // }else if(Math.signum(inputs.gyroYawVel) == -1){
    //   inputs.gyroAngle = yaw.getValueAsDouble() * 1.01;
    // }else{
    //   inputs.gyroAngle = yaw.getValueAsDouble();
    // }
    inputs.gyroAngle = yaw.getValueAsDouble();
  }
}
