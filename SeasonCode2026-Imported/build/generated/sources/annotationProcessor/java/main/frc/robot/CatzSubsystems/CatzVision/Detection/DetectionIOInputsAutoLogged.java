package frc.robot.CatzSubsystems.CatzVision.Detection;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class DetectionIOInputsAutoLogged extends DetectionIO.DetectionIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("NearestFuel", nearestFuel);
    table.put("NearestGroupFuel", nearestGroupFuel);
  }

  @Override
  public void fromLog(LogTable table) {
    nearestFuel = table.get("NearestFuel", nearestFuel);
    nearestGroupFuel = table.get("NearestGroupFuel", nearestGroupFuel);
  }

  public DetectionIOInputsAutoLogged clone() {
    DetectionIOInputsAutoLogged copy = new DetectionIOInputsAutoLogged();
    copy.nearestFuel = this.nearestFuel;
    copy.nearestGroupFuel = this.nearestGroupFuel;
    return copy;
  }
}
