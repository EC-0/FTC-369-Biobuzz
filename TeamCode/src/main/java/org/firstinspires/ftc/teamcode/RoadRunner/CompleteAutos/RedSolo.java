package org.firstinspires.ftc.teamcode.RoadRunner.CompleteAutos;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.RoadRunner.PoseStorage;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Limelight;
import org.firstinspires.ftc.teamcode.Subsystems.RobotLocalizer;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Stopper;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.ExtraActions;

@Autonomous (name = "Red Solo")
public class RedSolo extends LinearOpMode {

    double ty, tyMargin = 0.05;

    Shooter shooter;
    Limelight limelight;
    MecanumDrive drivetrain;
    Turret turret;
    Stopper stopper;
    Intake intake;
    RobotLocalizer localizer;
    FlowerIntake flowerIntake;
    ExtraActions ea;

    Pose2d initialPose = new Pose2d(62, -14, Math.toRadians(270));
    Pose2d garden = new Pose2d(62, -63, Math.toRadians(270));
    Pose2d shoot = new Pose2d(-65, -22, Math.toRadians(180));
    Pose2d flower = new Pose2d(-70,-25, Math.toRadians(180));
    Pose2d otherFlower = new Pose2d(23, -64, Math.toRadians(270));

    @Override
    public void runOpMode() throws InterruptedException {

        shooter = new Shooter(hardwareMap);
        limelight = new Limelight(hardwareMap);
        drivetrain = new MecanumDrive(hardwareMap, initialPose);
        turret = new Turret(hardwareMap);
        stopper = new Stopper(hardwareMap);
        intake = new Intake(hardwareMap);
        localizer = new RobotLocalizer(hardwareMap, initialPose, RobotLocalizer.allianceColor.RED);
        flowerIntake = new FlowerIntake(hardwareMap);
        ea = new ExtraActions(turret, localizer, limelight, shooter, stopper, drivetrain, intake, flowerIntake);

        limelight.switchPipeline(2);

        Action startToOtherFlower = drivetrain.actionBuilder(initialPose)
                .strafeToLinearHeading(new Vector2d(23,-64), Math.toRadians(270))
                .build();

        Action gardenToStart = drivetrain.actionBuilder(garden)
                .strafeToLinearHeading(new Vector2d(62, -14), Math.toRadians(270))
                .build();

        Action startToGarden = drivetrain.actionBuilder(initialPose)
                .strafeToLinearHeading(new Vector2d(62, -63), Math.toRadians(270))
                .build();

        Action gardenToShoot1 = drivetrain.actionBuilder(garden)
                .strafeToLinearHeading(new Vector2d(50,-10), Math.toRadians(180))
                .build();

        Action gardenToShoot2 = drivetrain.actionBuilder(new Pose2d(50, -10, Math.toRadians(180)))
                .strafeToLinearHeading(new Vector2d(-50, -10), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-66, -22), Math.toRadians(180))
                .build();

        Action gardenToShoot = drivetrain.actionBuilder(garden)
                .setTangent(Math.toRadians(90))
                .splineToSplineHeading(new Pose2d(38, -13, Math.toRadians(180)), Math.toRadians(180))
                .splineToSplineHeading(new Pose2d(-65, -13, Math.toRadians(180)), Math.toRadians(180))
                .build();

        Action shootToFlower = drivetrain.actionBuilder(shoot)
                .strafeToLinearHeading(new Vector2d(-70,-25), Math.toRadians(180))
                .build();

        Action flowerToOtherFlower = drivetrain.actionBuilder(flower)
                .strafeToLinearHeading(new Vector2d(23,-64), Math.toRadians(270))
                .build();

        Action intakeFromFlower = new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                new ParallelAction(
                        new SleepAction(3),
                        ea.prepare()
                );
                return false;
            }
        };

        Action updateTy = new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                ty = limelight.getTy();
                return false;
            }
        };

        Action limelightGetClosest = new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                limelight.getClosest();
                return false;
            }
        };

        Action poseTracking = new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                localizer.updateBotPosition();
                PoseStorage.savedPose = localizer.getBotPose();
                limelight.getClosest();
                shooter.regression(localizer.getDistanceToGoal());
                return true;
            }
        };

        stopper.setStopper(0.34);

        waitForStart();

        Actions.runBlocking(new RaceAction(
                new SequentialAction(
                        ea.raiseFlowerIntake(),
                        ea.prepare(),
                        ea.shoot(),
                        ea.lowerFlowerIntake(),
                        new RaceAction(
                                startToGarden,
                                ea.maintainOnMove()
                        ),
                        new SleepAction(0.5),
                        limelightGetClosest,
                        updateTy,
                        new SleepAction(0.5),
                        limelightGetClosest,
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                telemetry.addData("i see tags?", limelight.tagVisible());
                                telemetry.addData("old ty", ty);
                                telemetry.addData("new ty", limelight.getTy());
                                telemetry.update();
                                return false;
                            }
                        }
                ),
                poseTracking,
                ea.maintainOnMove()
        ));
        if (!limelight.tagVisible() || ty < limelight.getTy() - tyMargin) {
            Actions.runBlocking(new RaceAction(
                    new SequentialAction(
                            ea.pipelineSwitch(3),
                            new RaceAction(
                                    gardenToShoot,
                                    ea.maintainOnMove()
                            ),
                            ea.shoot(),
                            new RaceAction(
                                    shootToFlower,
                                    ea.maintainOnMove()
                            ),
                            limelightGetClosest,
                            updateTy,
                            ea.shootForLonger(),
                            flowerToOtherFlower,
                            intakeFromFlower
                            // add checking tags after flower idk?
                    ),
                    poseTracking,
                    ea.maintainOnMove()
            ));
        }
        else {
            Actions.runBlocking(new RaceAction(
                    new SequentialAction(
                            gardenToStart,
                            ea.shoot(),
                            startToOtherFlower,
                            intakeFromFlower
                            // add checking tags after flower idk?
                    ),
                    poseTracking,
                    ea.maintainOnMove()
            ));
        }

//        Actions.runBlocking(new RaceAction(
//                new SequentialAction(
//                        ea.raiseFlowerIntake(),
//                        ea.prepare(),
//                        ea.shoot(),
//                        ea.lowerFlowerIntake(),
//                        new RaceAction(
//                                startToGarden,
//                                ea.maintainOnMove()
//                        ),
//                        new SleepAction(0.5),
//                        limelightGetClosest,
//                        updateTy,
//                        new SleepAction(0.5),
//                        limelightGetClosest,
//                        new Action() {
//                            @Override
//                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//                                telemetry.addData("i see tags?", limelight.tagVisible());
//                                telemetry.addData("old ty", ty);
//                                telemetry.addData("new ty", limelight.getTy());
//                                telemetry.update();
//                                return false;
//                            }
//                        }
//                ),
//                poseTracking,
//                ea.maintainOnMove()
//        ));
//        if (!limelight.tagVisible() || ty < limelight.getTy() - tyMargin) {
//            Actions.runBlocking(new RaceAction(
//                    new SequentialAction(
//                            ea.pipelineSwitch(3),
//                            new RaceAction(
//                                    gardenToShoot1,
//                                    ea.maintainOnMove()
//                            ),
//                            ea.raiseFlowerIntake(),
//                            new RaceAction(
//                                    gardenToShoot2,
//                                    ea.maintainOnMove()
//                            ),
//                            ea.lowerFlowerIntake(),
//                            ea.shoot(),
//                            new RaceAction(
//                                    shootToFlower2,
//                                    ea.maintainOnMove()
//                            ),
//                            limelightGetClosest,
//                            updateTy,
//                            ea.shootForLonger()
//                    ),
//                    poseTracking,
//                    ea.maintainOnMove()
//            ));
//        }
//        else {
//
//        }
    }
}
