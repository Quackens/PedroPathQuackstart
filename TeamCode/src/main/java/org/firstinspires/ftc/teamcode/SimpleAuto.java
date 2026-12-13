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
    public AutoTurret turret;
    public double velocity = 200;
    private DcMotorEx intakeMotor;
    private double intakePower = 1.0;
    private DcMotorControllerEx intakeCtl;
    public static double xPos;
    public static double yPos;
    public static double robotHeading;
    public static Color allianceColor = Color.BLUE;
    long time = System.currentTimeMillis();
    GoBildaPrismDriver prism;

    // Poses!
    private final Pose startPose = p.of(58.75, 9, 90);
    private final Pose shootPose = p.of(58.75, 12, 90);
    private final Pose controlPose = p.of(20, 20, 180);
    private final Pose gardenPose = p.of(11, 11, 270);
    private final Pose endPose = p.of(12, 95, 90);
    private final Pose wallPose = p.of(9, 12, 0);

    // Paths!
    private Path startToPark;
    private Path startToScore;
    private Path gardenToScore;
    private Path gardenToPark;
    private Path scoreToGarden;
    private Path parkToGarden;
    private Path wallToPark;
    private Path scoreToPark;

    PrismAnimations.Solid solid;

    public void updatePos() {
        robotHeading = Math.toDegrees(follower.localizer.pose().heading());
        xPos = follower.localizer.pose().x();
        yPos = follower.localizer.pose().y();
    }

    public Command spinTurret(long duration) {
        return Command.build()
                .setStart(() -> turret.enableTurret())
                .setDone(() -> System.currentTimeMillis() - turret.velocitySetAt >= duration)
                .setEnd((endCondition) -> {
                    turret.disableTurret();
                })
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

    Command fireTurret;

    @Override
    public void init() {
        prism = hardwareMap.get(GoBildaPrismDriver.class,"prism");
        prism.clearAllAnimations();

        if (gamepad1.b){
            solid = new PrismAnimations.Solid(Color.RED);
            allianceColor = Color.RED;
        }
        else if (gamepad1.x){
            solid = new PrismAnimations.Solid(Color.BLUE);
            allianceColor = Color.BLUE;
        }
        else {
            solid = new PrismAnimations.Solid(Color.WHITE);
            allianceColor = Color.WHITE;
        }
        solid.setBrightness(50);
        solid.setStartIndex(0);
        solid.setStopIndex(23);
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, solid);
//
        turret = new AutoTurret(hardwareMap);

        startToPark = Paths.curve(startPose, shootPose, controlPose, endPose).tangent();
        startToScore = Paths.line(startPose, shootPose).linear(startPose, shootPose);
        gardenToScore = Paths.line(gardenPose, shootPose).linear(gardenPose, shootPose);
        gardenToPark = Paths.line(gardenPose, endPose).linear(gardenPose, endPose);
        scoreToGarden = Paths.line(shootPose, gardenPose).linear(shootPose, gardenPose);
        parkToGarden = Paths.line(endPose, gardenPose).linear(endPose, gardenPose);
        wallToPark = Paths.through(wallPose, controlPose, endPose).tangent();
        scoreToPark = Paths.curve(shootPose, controlPose, endPose).tangent();

        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.update();

        fireTurret = sequential(
                follow(follower, startToScore).with(spinTurret(3000)),
                spinTurret(8000).with(fire(8000)).with(spinIntake(8000)),
                follow(follower, scoreToPark)
        );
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
//        schedule(sequential(
//                spinTurret(1000),
//                follow(follower, startToScore)
//        ));
//        schedule(sequential(
//                spinTurret(3000),
//                fire(3000)
//        ));
//        schedule(sequential(
//                follow(follower, scoreToGarden),
//                spinIntake(5000)
//        ));
        schedule(sequential(
                fireTurret
        ));
        follower.update();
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