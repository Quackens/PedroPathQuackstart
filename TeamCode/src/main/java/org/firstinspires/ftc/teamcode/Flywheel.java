package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {
    public DcMotorEx lsM;
    private double encoderCPM = 28;
    private double gearRatio = 1;
    private double kV = 0.000175, kS = 0.067, kP = 0.001;
    public double goalRPM;
    public void init(HardwareMap hardwaremap) {
        lsM = hardwaremap.get(DcMotorEx.class, "lsM");
        lsM.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lsM.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void setTurretPower(double power) {
        lsM.setPower(power);
    }

    public void stopTurret() {
        lsM.setPower(0);
    }

    public void setTurretRPM(double targetRpm) {
        // this must be called every loop.
        double error = targetRpm - getRPM();
        double ff = (kV * targetRpm) + kS;
        double fb = error * kP;
        double power = ff + fb;
        setTurretPower(power);
    }

    public double getTicksPerSecond() {
        return lsM.getVelocity();
    }

    public double getRPM() {
        return ((getTicksPerSecond() / encoderCPM) * 60) / gearRatio;
    }
}
