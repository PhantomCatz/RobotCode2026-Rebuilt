package frc.robot.CatzSubsystems.CatzDriveAndRobotOrientation.Drivetrain;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class GyroIOInputsAutoLogged extends GyroIO.GyroIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("GyroAngle", gyroAngle);
    table.put("GyroYawDegrees", gyroYawDegrees);
    table.put("GyroRollDegrees", gyroRollDegrees);
    table.put("GyroPitch", gyroPitch);
    table.put("GyroConnected", gyroConnected);
    table.put("GyroYawVel", gyroYawVel);
    table.put("GyroAccelX", gyroAccelX);
    table.put("GyroAccelY", gyroAccelY);
  }

  @Override
  public void fromLog(LogTable table) {
    gyroAngle = table.get("GyroAngle", gyroAngle);
    gyroYawDegrees = table.get("GyroYawDegrees", gyroYawDegrees);
    gyroRollDegrees = table.get("GyroRollDegrees", gyroRollDegrees);
    gyroPitch = table.get("GyroPitch", gyroPitch);
    gyroConnected = table.get("GyroConnected", gyroConnected);
    gyroYawVel = table.get("GyroYawVel", gyroYawVel);
    gyroAccelX = table.get("GyroAccelX", gyroAccelX);
    gyroAccelY = table.get("GyroAccelY", gyroAccelY);
  }

  public GyroIOInputsAutoLogged clone() {
    GyroIOInputsAutoLogged copy = new GyroIOInputsAutoLogged();
    copy.gyroAngle = this.gyroAngle;
    copy.gyroYawDegrees = this.gyroYawDegrees;
    copy.gyroRollDegrees = this.gyroRollDegrees;
    copy.gyroPitch = this.gyroPitch;
    copy.gyroConnected = this.gyroConnected;
    copy.gyroYawVel = this.gyroYawVel;
    copy.gyroAccelX = this.gyroAccelX;
    copy.gyroAccelY = this.gyroAccelY;
    return copy;
  }
}
