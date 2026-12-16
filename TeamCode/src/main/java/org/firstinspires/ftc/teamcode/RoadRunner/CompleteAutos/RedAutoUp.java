package org.firstinspires.ftc.teamcode.RoadRunner.CompleteAutos;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Limelight;
import org.firstinspires.ftc.teamcode.Subsystems.RobotLocalizer;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Stopper;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.ExtraActions;

@Autonomous (name = "Red Up w/ Pose Tracking and Flower Intake")
public class RedAutoUp extends LinearOpMode {

    boolean flower1free = true, flower2free = true, underhive = true;

    double flowerIntakeTime = 3;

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
    Pose2d garden = new Pose2d(62, -59, Math.toRadians(270));
    Pose2d shoot = new Pose2d(-48,-10, Math.toRadians(270));
    Pose2d flower2 = new Pose2d(-56, -20, Math.toRadians(180));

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
        ea = new ExtraActions(turret, localizer, drivetrain, limelight, shooter, stopper, intake, flowerIntake);

        limelight.switchPipeline(1);

        Action startToGarden = drivetrain.actionBuilder(initialPose)
                .strafeToLinearHeading(new Vector2d(62, -59), Math.toRadians(270))
                .build();

        Action gardenToShoot_UnderHive = drivetrain.actionBuilder(garden)
                .setTangent(Math.toRadians(110))
                .splineToConstantHeading(new Vector2d(38, -10), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-48, -10), Math.toRadians(180))
                .build();

        Action shootToFlower2_UnderHive = drivetrain.actionBuilder(shoot)
                .strafeToLinearHeading(new Vector2d(-48, -20), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-56, -20), Math.toRadians(180))
                .build();

        Action flower2ToShoot_UnderHive = drivetrain.actionBuilder(flower2)
                .strafeToLinearHeading(new Vector2d(-48, -20), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-48, -10), Math.toRadians(270))
                .build();

        Action shootToPark_UnderHive = drivetrain.actionBuilder(shoot)
                .strafeToLinearHeading(new Vector2d(-22, -58), Math.toRadians(90))
                .build();

        RaceAction chargeUp = new RaceAction(
                ea.primer(),
                new SleepAction(1.5)
        );


        waitForStart();

        intake.intakePower(0.85);

        Actions.runBlocking(
                new RaceAction(
                        new SequentialAction(
                                new RaceAction(
                                        ea.primer(),
                                        new SleepAction(1.5)
                                ),
                                ea.shoot(),
                                ea.useStopper(),
                                ea.setFlowerIntake(0.2),
                                startToGarden,
                                new SleepAction(0.5),
                                ea.setFlowerIntake(0.7)
                        ),
                        ea.saveYourPose(),
                        ea.primer()
                )
        );

        if (underhive) {
            Actions.runBlocking(new RaceAction(
                    new SequentialAction(
                            gardenToShoot_UnderHive,
                            new SleepAction(1)
                    ),
                    ea.saveYourPose(),
                    ea.primer()
            ));

            limelight.getClosest();
            if (limelight.getTag() != null) {
                Actions.runBlocking(new RaceAction(
                        new SequentialAction(
                                ea.shoot(),
                                ea.useStopper()
                        ),
                        ea.primer(),
                        ea.saveYourPose()
                ));
                if (flower2free) {
                    Actions.runBlocking(new RaceAction(
                            new SequentialAction(
                                    ea.setFlowerIntake(0.2),
                                    shootToFlower2_UnderHive,
                                    new SleepAction(flowerIntakeTime),
                                    flower2ToShoot_UnderHive,
                                    ea.setFlowerIntake(0.7)
                            ),
                            ea.primer(),
                            ea.saveYourPose()
                    ));
                    limelight.getClosest();
                    if (limelight.getTag() != null) {

                        Actions.runBlocking(
                                new SequentialAction(
                                        new RaceAction(
                                                new SequentialAction(
                                                        ea.shoot(),
                                                        ea.useStopper()
                                                ),
                                                ea.primer(),
                                                ea.saveYourPose()
                                        ),
                                        new RaceAction(
                                                shootToPark_UnderHive,
                                                ea.turretReset(),
                                                ea.saveYourPose()
                                        )
                                )
                        );
                    }
                }
            }
        }
    }
}
