package frc.robot.CatzSubsystems.CatzDriveAndRobotOrientation.Drivetrain;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class ModuleIOInputsAutoLogged extends ModuleIO.ModuleIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("IsDriveMotorConnected", isDriveMotorConnected);
    table.put("DrivePositionUnits", drivePositionUnits);
    table.put("DriveVelocityRPS", driveVelocityRPS);
    table.put("DriveAppliedVolts", driveAppliedVolts);
    table.put("DriveSupplyCurrentAmps", driveSupplyCurrentAmps);
    table.put("DriveTorqueCurrentAmps", driveTorqueCurrentAmps);
    table.put("IsSteerMotorConnected", isSteerMotorConnected);
    table.put("SteerAbsoluteInitPosition", steerAbsoluteInitPosition);
    table.put("SteerAppliedVolts", steerAppliedVolts);
    table.put("IsAbsEncoderConnected", isAbsEncoderConnected);
    table.put("RawAbsEncPosition", rawAbsEncPosition);
    table.put("RawAbsEncValueRotation", rawAbsEncValueRotation);
    table.put("SteerAbsPosition", steerAbsPosition);
    table.put("SteerTorqueCurrentAmps", steerTorqueCurrentAmps);
    table.put("SteerSupplyCurrentAmps", steerSupplyCurrentAmps);
    table.put("SteerPosition", steerPosition);
    table.put("SteerVelocityRadsPerSec", steerVelocityRadsPerSec);
  }

  @Override
  public void fromLog(LogTable table) {
    isDriveMotorConnected = table.get("IsDriveMotorConnected", isDriveMotorConnected);
    drivePositionUnits = table.get("DrivePositionUnits", drivePositionUnits);
    driveVelocityRPS = table.get("DriveVelocityRPS", driveVelocityRPS);
    driveAppliedVolts = table.get("DriveAppliedVolts", driveAppliedVolts);
    driveSupplyCurrentAmps = table.get("DriveSupplyCurrentAmps", driveSupplyCurrentAmps);
    driveTorqueCurrentAmps = table.get("DriveTorqueCurrentAmps", driveTorqueCurrentAmps);
    isSteerMotorConnected = table.get("IsSteerMotorConnected", isSteerMotorConnected);
    steerAbsoluteInitPosition = table.get("SteerAbsoluteInitPosition", steerAbsoluteInitPosition);
    steerAppliedVolts = table.get("SteerAppliedVolts", steerAppliedVolts);
    isAbsEncoderConnected = table.get("IsAbsEncoderConnected", isAbsEncoderConnected);
    rawAbsEncPosition = table.get("RawAbsEncPosition", rawAbsEncPosition);
    rawAbsEncValueRotation = table.get("RawAbsEncValueRotation", rawAbsEncValueRotation);
    steerAbsPosition = table.get("SteerAbsPosition", steerAbsPosition);
    steerTorqueCurrentAmps = table.get("SteerTorqueCurrentAmps", steerTorqueCurrentAmps);
    steerSupplyCurrentAmps = table.get("SteerSupplyCurrentAmps", steerSupplyCurrentAmps);
    steerPosition = table.get("SteerPosition", steerPosition);
    steerVelocityRadsPerSec = table.get("SteerVelocityRadsPerSec", steerVelocityRadsPerSec);
  }

  public ModuleIOInputsAutoLogged clone() {
    ModuleIOInputsAutoLogged copy = new ModuleIOInputsAutoLogged();
    copy.isDriveMotorConnected = this.isDriveMotorConnected;
    copy.drivePositionUnits = this.drivePositionUnits;
    copy.driveVelocityRPS = this.driveVelocityRPS;
    copy.driveAppliedVolts = this.driveAppliedVolts;
    copy.driveSupplyCurrentAmps = this.driveSupplyCurrentAmps;
    copy.driveTorqueCurrentAmps = this.driveTorqueCurrentAmps;
    copy.isSteerMotorConnected = this.isSteerMotorConnected;
    copy.steerAbsoluteInitPosition = this.steerAbsoluteInitPosition;
    copy.steerAppliedVolts = this.steerAppliedVolts;
    copy.isAbsEncoderConnected = this.isAbsEncoderConnected;
    copy.rawAbsEncPosition = this.rawAbsEncPosition;
    copy.rawAbsEncValueRotation = this.rawAbsEncValueRotation;
    copy.steerAbsPosition = this.steerAbsPosition;
    copy.steerTorqueCurrentAmps = this.steerTorqueCurrentAmps;
    copy.steerSupplyCurrentAmps = this.steerSupplyCurrentAmps;
    copy.steerPosition = this.steerPosition;
    copy.steerVelocityRadsPerSec = this.steerVelocityRadsPerSec;
    return copy;
  }
}
