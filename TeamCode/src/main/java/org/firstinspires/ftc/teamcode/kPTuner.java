package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class kPTuner extends OpMode {
    Flywheel flywheel = new Flywheel();
    public static double kV = 0.0005;
    public double kS = 0.067;
    public double kP = 0.0007;
    public double goalRPM = 2600;

    double[] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int incrementIndex = 2;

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
            goalRPM = 2600;
        }
        else if (gamepad1.b) {
            goalRPM = 1300;
        }

        double currentStep = increments[incrementIndex];
        if (gamepad1.dpadUpWasPressed()) { kP += currentStep; }
        if (gamepad1.dpadDownWasPressed()) { kP -= currentStep; }

        double feedForward = (kV * goalRPM) + kS;
        double error = goalRPM - flywheel.getRPM();
        double feedback = error * kP;
        flywheel.setTurretPower(feedForward + feedback);

        telemetry.addData("Step", "%.6f", currentStep);
        telemetry.addData("kP", "%.6f", kP);
        telemetry.addData("error", error);
        telemetry.addData("RPM", flywheel.getRPM());
    }
}
