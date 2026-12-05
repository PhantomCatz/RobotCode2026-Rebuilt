package frc.robot.CatzSubsystems.CatzVision.ApriltagScanning;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class VisionIOInputsAutoLogged extends ApriltagScanningIO.VisionIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("HasTargets", hasTargets);
    table.put("CalculatedPose", calculatedPose);
    table.put("TemperatureCelcius", temperatureCelcius);
  }

  @Override
  public void fromLog(LogTable table) {
    hasTargets = table.get("HasTargets", hasTargets);
    calculatedPose = table.get("CalculatedPose", calculatedPose);
    temperatureCelcius = table.get("TemperatureCelcius", temperatureCelcius);
  }

  public VisionIOInputsAutoLogged clone() {
    VisionIOInputsAutoLogged copy = new VisionIOInputsAutoLogged();
    copy.hasTargets = this.hasTargets;
    copy.calculatedPose = this.calculatedPose;
    copy.temperatureCelcius = this.temperatureCelcius;
    return copy;
  }
}
