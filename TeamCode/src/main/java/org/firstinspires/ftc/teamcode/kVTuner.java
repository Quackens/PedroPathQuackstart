package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class kVTuner extends OpMode {
    Flywheel flywheel = new Flywheel();
    public static double kV = 0.000175;
    public double kS = 0.067;
    public double goalRPM = 1500;

    double[] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int incrementIndex = 4;

    @Override
    public void init() {
        flywheel.init(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed() && incrementIndex < 4) {
            incrementIndex++;
        } else if (gamepad1.dpadLeftWasPressed() && incrementIndex > 0) {
            incrementIndex--;
        }

        if (gamepad1.a) {
            goalRPM = 1500;
        }
        else if (gamepad1.b) {
            goalRPM = 800;
        }
        else if (gamepad1.y) {
            goalRPM = 3200;
        }

        double currentStep = increments[incrementIndex];
        if (gamepad1.dpadUpWasPressed()) { kV += currentStep; }
        if (gamepad1.dpadDownWasPressed()) { kV -= currentStep; }

        double power = (kV * goalRPM) + kS;
        flywheel.setTurretPower(power);

        telemetry.addData("Step", "%.6f", currentStep);
        telemetry.addData("kV", "%.6f", kV);
        telemetry.addData("RPM", flywheel.getRPM());
        telemetry.addData("TPS", flywheel.getTicksPerSecond());
    }
}
