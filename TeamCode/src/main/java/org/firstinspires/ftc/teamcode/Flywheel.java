package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {
    public DcMotorEx lsM;
    private double encoderCPM = 28;
    private double gearRatio = 2;
    private double kV, kS, kP;
    public void init(HardwareMap hwmap) {
        lsM = hwmap.get(DcMotorEx.class, "lsM");
        lsM.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setMotorPower(double power) {
        lsM.setPower(power);
    }

    public double getTicksPerSecond() {
        return lsM.getVelocity();
    }

    public double getRPM() {
        return ((getTicksPerSecond() / encoderCPM) * 60) / gearRatio;
    }
}
