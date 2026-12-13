package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.localizers.CustomIMU;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name="Wall to Park Auto", preselectTeleOp = "Drive")
public class WallAuto extends OpMode {

    private JoinedTelemetry joinedTelemetry;
    private CustomIMU imu;
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    public AutoTurret turret;
    public SimpleAuto simpleAuto;
    public double velocity = 200;
    private DcMotorEx intakeMotor;
    private double intakePower = 1.0;
    private DcMotorControllerEx intakeCtl;
    long time = System.currentTimeMillis();
    GoBildaPrismDriver prism;

    // Poses!
    private final Pose startPose = p.of(58.75, 8.5, 90);
    private final Pose shootPose = p.of(58.75, 12, 90);
    private final Pose controlPose = p.of(15, 15, 180);
    private final Pose gardenPose = p.of(11, 11, 270);
    private final Pose endPose = p.of(10, 95, 90);
    private final Pose wallPose = p.of(33, 133, 270);
    private final Pose wallEndPose = p.of(9.5, 114, 270);

    // Paths!
    private Path startToPark;
    private Path startToScore;
    private Path gardenToScore;
    private Path gardenToPark;
    private Path scoreToGarden;
    private Path parkToGarden;
    private Path wallToPark;

    PrismAnimations.Solid solid;

    public void updatePos() {
        SimpleAuto.robotHeading = Math.toDegrees(follower.localizer.pose().heading());
        SimpleAuto.xPos = follower.localizer.pose().x();
        SimpleAuto.yPos = follower.localizer.pose().y();
    }

    public Command spinTurret(long duration) {
        return Command.build()
                .setStart(() -> turret.enableTurret())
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
        prism = hardwareMap.get(GoBildaPrismDriver.class,"prism");
        prism.clearAllAnimations();

        if (gamepad1.b){
            solid = new PrismAnimations.Solid(Color.RED);
            SimpleAuto.allianceColor = Color.RED;
        }
        else if (gamepad1.x){
            solid = new PrismAnimations.Solid(Color.BLUE);
            SimpleAuto.allianceColor = Color.BLUE;
        }
        else {
            solid = new PrismAnimations.Solid(Color.WHITE);
            SimpleAuto.allianceColor = Color.WHITE;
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
        wallToPark = Paths.line(wallPose, wallEndPose).linear(wallEndPose, wallEndPose);

        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(wallPose);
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
                follow(follower, wallToPark)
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