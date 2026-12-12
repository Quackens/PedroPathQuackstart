package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.localizers.CustomIMU;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.pedropathing.follower.Follower.Mode.FOLLOW;
import static com.pedropathing.follower.Follower.Mode.IDLE;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import android.util.SparseArray;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name="Use this Drive Coach. Please! Otherwise it's not my fault, it's yours.", preselectTeleOp = "Drive")
public class SimpleAuto extends OpMode {

    private JoinedTelemetry joinedTelemetry;
    private CustomIMU imu;
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    public Turret turret;
    public double velocity = 200;
    private DcMotorEx intakeMotor;
    private double intakePower = 1.0;
    private DcMotorControllerEx intakeCtl;
    public static double xPos;
    public static double yPos;
    public static double robotHeading;
    long time = System.currentTimeMillis();
    GoBildaPrismDriver prism;

    // Poses!
    private final Pose startPose = p.of(58.75, 8.5, 90);
    private final Pose shootPose = p.of(58.75, 12, 90);
    private final Pose controlPose = p.of(15, 15, 180);
    private final Pose gardenPose = p.of(11, 11, 270);
    private final Pose endPose = p.of(10, 95, 90);

    // Paths!
    private Path startToPark;
    private Path startToScore;
    private Path gardenToScore;
    private Path gardenToPark;
    private Path scoreToGarden;
    private Path parkToGarden;

    PrismAnimations.Solid solid;

    public void updatePos() {
        robotHeading = Math.toDegrees(follower.localizer.pose().heading());
        xPos = follower.localizer.pose().x();
        yPos = follower.localizer.pose().y();
    }

    public Command spinTurret(long duration) {
        return Command.build()
                .setStart(() -> turret.setVelocity(270))
                .setDone(() -> System.currentTimeMillis() - turret.velocitySetAt >= duration)
                .requiring(turret, duration);
    }

    public Command spinIntake(long duration) {
        return Command.build()
                .setStart(() -> turret.intakeStartedAt = System.currentTimeMillis())
                .setExecute(() -> turret.enableIntake())
                .setDone(() -> System.currentTimeMillis() - turret.intakeStartedAt >= duration)
                .requiring(turret, duration);
    }

    public Command fire(long duration) {
        return Command.build()
                .setStart(() -> turret.kickStartedAt = System.currentTimeMillis())
                .setExecute(() -> turret.enableKick())
                .setDone(() -> System.currentTimeMillis() - turret.kickStartedAt >= duration)
                .requiring(turret, duration);
    }

    @Override
    public void init() {
//        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
//        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//        intakeCtl = (DcMotorControllerEx)intakeMotor.getController();

        if (gamepad1.b){
            solid = new PrismAnimations.Solid(Color.RED);
        }
        else {
            solid = new PrismAnimations.Solid(Color.BLUE);
        }
//
        turret = new Turret(hardwareMap);

        startToPark = Paths.curve(startPose, shootPose, controlPose, endPose).tangent();
        startToScore = Paths.line(startPose, shootPose).linear(startPose, shootPose);
        gardenToScore = Paths.line(gardenPose, shootPose).linear(gardenPose, shootPose);
        gardenToPark = Paths.line(gardenPose, endPose).linear(gardenPose, endPose);
        scoreToGarden = Paths.line(shootPose, gardenPose).linear(shootPose, gardenPose);
        parkToGarden = Paths.line(endPose, gardenPose).linear(endPose, gardenPose);

        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start() {
//        follower.update();
//        follower.follow(startToScore);
//        follower.follow(scoreToGarden);
//        schedule(sequential(
//                        parallel(
//                                spinTurret(3000),
//                                sequential(
//                                        follow(follower, startToScore),
//                                        fire(2000),
//                                        parallel(
//                                                follow(follower, scoreToGarden),
//                                                spinIntake(5000)
//                                        )
//                                )
//                        )
//                )
//        );
        schedule(parallel(
                spinTurret(1000),
                follow(follower, startToScore)
        ));
        schedule(parallel(
                spinTurret(3000),
                fire(3000)
        ));
        schedule(parallel(
                follow(follower, scoreToGarden),
                spinIntake(5000)
        ));
    }

    @Override
    public void loop() {
        joinedTelemetry.addData("x", follower.localizer.pose().x());
        joinedTelemetry.addData("y", follower.localizer.pose().y());
        joinedTelemetry.addData("Heading", Math.toDegrees(follower.localizer.pose().heading()));
        joinedTelemetry.addData("Follow state", follower.mode());

        turret.update();
        joinedTelemetry.update();
        follower.update();
        Scheduler.execute();
        updatePos();
    }
}