package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;

import com.qualcomm.hardware.rev.Rev9AxisImu;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Turret {
    public double heading = 0.0;
    public boolean enabled = false;
    public boolean changed = false;
//    public DcMotorEx hsM;
    public Flywheel flywheel;
    public double yaw = 0.0;
    public double servoPos = 0.5;
    public double targetHeading = 0.0;
    public double error = 0.0;

    public double slidePause = 0.5;
    public long velocitySetAt;
    public long intakeStartedAt;
    public long kickStartedAt;

    public Servo headingServo;

    public CRServo slideServo;

    public Drive driveVariables;
    public DcMotorEx kicker;
    public DcMotorEx intake;

    private boolean kick = false;

    private final double IntakeForce = -1.0;
    private final double OutakeForce = 0.6;

    private double intakeForce = 0;

    public final double KickForce = 0.8;

    private final double NectarPose = 0.55;
    private final double PollenPose = 0.35;

    private double pollenV = 265.0;
    private double nectarV = -50;

    private final double PollenClose = 0.3 ;
    DcMotorControllerEx kickerController;

    public Turret(HardwareMap hardwareMap) {
        headingServo = hardwareMap.get(Servo.class, "turretR");
        slideServo = hardwareMap.get(CRServo.class, "slide");
        kicker = hardwareMap.get(DcMotorEx.class, "kickM");
        intake = hardwareMap.get(DcMotorEx.class, "iM");
        kickerController = (DcMotorControllerEx)kicker.getController();

        //slideServo.setPosition(0.5);
        slidePause = (PollenClose);

        headingServo.setPosition(0.5);
        servoPos = 0.5;
    }

    public void setVelocity(double v) {
        changed = true;
        flywheel.goalRPM = v;
        velocitySetAt = System.currentTimeMillis();
    }

    public void enable() {
        changed = true;
        enabled = true;
    }

    public void disable() {
        changed = true;
        enabled = false;
    }

    public void setPollen(){
        slidePause = PollenPose;
        enabled = true;
        flywheel.goalRPM = pollenV;
    }

    public void setNectar(){
        slidePause = NectarPose;
        enabled = true;
        flywheel.goalRPM = nectarV;
    }

    public void enableKick(){
        kick = true;
    }

    public void enableIntake(){
        intakeForce = IntakeForce;
    }

    public void enableOutake(){
        intakeForce = OutakeForce;
    }

    public void setClose(){
        slidePause = (PollenClose);
        flywheel.goalRPM = 50;
    }

    public void update() {
        flywheel.setTurretRPM(driveVariables.goalRPM);
        /*
        yaw = turretImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) + 90.0;
        error = targetHeading - yaw;
        servoPos = (1.0 / 180.0) * (error * 0.1);
         */

//        servoPos = (1.0 / 180.0) * AngleUnit.normalizeDegrees(targetHeading - heading) + 180;
        headingServo.setPosition(servoPos);
//        headingServo.setPosition(((servoPos * 2.0 + 1.0) / 2.0));

//        slideServo.setPosition(slidePause); // Don't change unless needed

        if (kick){
            kicker.setPower(KickForce);
            slideServo.setPower(1.0);
            kick = false;
        } else {
            kicker.setPower(0);
            slideServo.setPower(0.0);
        }

        intake.setPower(intakeForce);

//        setVelocity(driveVariables.distanceToHive);

        intakeForce = 0.0;
    }

    public void setHeading(double heading) {
        this.heading = heading;
    }

    public void debug(Telemetry telemetry) {
        telemetry.addData("Target Heading:", targetHeading);
        telemetry.addData("Servo Pos", servoPos);
        telemetry.addData("Kicker mA", kickerController.getMotorCurrent(0, CurrentUnit.MILLIAMPS));
        telemetry.addData("Turret Motor Goal RPM", flywheel.goalRPM);
        telemetry.addData("Turret Motor RPM", flywheel.getRPM());
    }
}
