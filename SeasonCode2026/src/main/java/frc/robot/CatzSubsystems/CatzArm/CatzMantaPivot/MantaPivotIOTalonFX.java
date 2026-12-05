package frc.robot.CatzSubsystems.CatzArm.CatzMantaPivot;


import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;

import frc.robot.CatzAbstractions.io.GenericTalonFXIOReal;

public class MantaPivotIOTalonFX extends GenericTalonFXIOReal<MantaPivotIO.MantaPivotIOInputs> implements MantaPivotIO{

    private final CANcoder encoder;

    private final boolean[] connectedBuffer;

    public MantaPivotIOTalonFX(MotorIOTalonFXConfig config){
        super(config, true);
        encoder = new CANcoder(0, new CANBus("rio"));
        encoder.getConfigurator().apply(MantaPivotConstants.getEncoderConfig());
        StatusCode status = encoder.getConfigurator().apply(MantaPivotConstants.getEncoderConfig());
        if (!status.isOK()) {
            System.out.println("FAILED TO CONFIGURE CANCODER: " + status.toString());
        }
        connectedBuffer = (followerTalons != null) ? new boolean[followerTalons.length] : new boolean[0];
    }

    // @Override
    // public void setMotionMagicSetpoint(double target){
    //     double feedforward; // TODO make feedforward logic
    //     if(CatzMantaPivot.Instance.getLatencyCompensatedPosition() > 0.28){
    //         feedforward = 0.0;
    //     }else{
    //         feedforward = -MantaPivotConstants.GRAVITY_FEEDFORWARD* Math.sin(CatzMantaPivot.Instance.getLatencyCompensatedPosition() * 2 * Math.PI);
    //     }
    //     // Logger.recordOutput("Intake Deploy Setpoint", target);
    //     setControl(new MotionMagicVoltage(target).withFeedForward(feedforward));
    // }

    @Override
    public void setVoltageSetpoint(double target){
        double feedforward = -MantaPivotConstants.GRAVITY_FEEDFORWARD * Math.sin(CatzMantaPivot.Instance.getLatencyCompensatedPosition() * 2 * Math.PI);
        setControl(new VoltageOut(target + feedforward));
    }

	@Override
	public void updateInputs(MantaPivotIOInputs inputs) {

		inputs.isLeaderConnected = internalPositionRotations.getStatus().isOK();

		if(followerTalons != null && followerTalons.length > 0) {
			for(int i = 0; i < followerTalons.length; i++) {
				connectedBuffer[i] = appliedVoltage.get(i+1).getStatus().isOK();
			}
		}
		inputs.isFollowerConnected = connectedBuffer;

		inputs.positionRot = BaseStatusSignal.getLatencyCompensatedValueAsDouble(internalPositionRotations, velocityRps);
		inputs.velocityRPS = velocityRps.getValueAsDouble();
		inputs.accelerationRPS = acceleration.getValueAsDouble();

		int count = appliedVoltage.size();

		if (inputs.appliedVolts == null || inputs.appliedVolts.length != count) {
			inputs.appliedVolts = new double[count];
			inputs.supplyCurrentAmps = new double[count];
			inputs.torqueCurrentAmps = new double[count];
			inputs.tempCelcius = new double[count];
		}

		for (int i = 0; i < count; i++) {
			inputs.appliedVolts[i] = appliedVoltage.get(i).getValueAsDouble();
			inputs.supplyCurrentAmps[i] = supplyCurrent.get(i).getValueAsDouble();
			inputs.torqueCurrentAmps[i] = torqueCurrent.get(i).getValueAsDouble();
			inputs.tempCelcius[i] = tempCelsius.get(i).getValueAsDouble();
		}
        // inputs.positionRot = encoder.getPosition().getValueAsDouble();
        // inputs.velocityRPS = encoder.getVelocity().getValueAsDouble();
	}
}
