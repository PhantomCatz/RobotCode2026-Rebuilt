package frc.robot.CatzSubsystems.CatzIntake.CatzIntakeBlocker;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class IntakeBlockerIOInputsAutoLogged extends IntakeBlockerIO.IntakeBlockerIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("IsLeaderConnected", isLeaderConnected);
    table.put("IsFollowerConnected", isFollowerConnected);
    table.put("Position", position);
    table.put("VelocityRPS", velocityRPS);
    table.put("AccelerationRPS", accelerationRPS);
    table.put("AppliedVolts", appliedVolts);
    table.put("SupplyCurrentAmps", supplyCurrentAmps);
    table.put("TorqueCurrentAmps", torqueCurrentAmps);
    table.put("TempCelcius", tempCelcius);
  }

  @Override
  public void fromLog(LogTable table) {
    isLeaderConnected = table.get("IsLeaderConnected", isLeaderConnected);
    isFollowerConnected = table.get("IsFollowerConnected", isFollowerConnected);
    position = table.get("Position", position);
    velocityRPS = table.get("VelocityRPS", velocityRPS);
    accelerationRPS = table.get("AccelerationRPS", accelerationRPS);
    appliedVolts = table.get("AppliedVolts", appliedVolts);
    supplyCurrentAmps = table.get("SupplyCurrentAmps", supplyCurrentAmps);
    torqueCurrentAmps = table.get("TorqueCurrentAmps", torqueCurrentAmps);
    tempCelcius = table.get("TempCelcius", tempCelcius);
  }

  public IntakeBlockerIOInputsAutoLogged clone() {
    IntakeBlockerIOInputsAutoLogged copy = new IntakeBlockerIOInputsAutoLogged();
    copy.isLeaderConnected = this.isLeaderConnected;
    copy.isFollowerConnected = this.isFollowerConnected.clone();
    copy.position = this.position;
    copy.velocityRPS = this.velocityRPS;
    copy.accelerationRPS = this.accelerationRPS;
    copy.appliedVolts = this.appliedVolts.clone();
    copy.supplyCurrentAmps = this.supplyCurrentAmps.clone();
    copy.torqueCurrentAmps = this.torqueCurrentAmps.clone();
    copy.tempCelcius = this.tempCelcius.clone();
    return copy;
  }
}
