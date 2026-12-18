package org.firstinspires.ftc.teamcode.RoadRunner.SimpleAutos.Experimental;

import android.app.Notification;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.RoadRunner.SimpleAutos.FunFunPitsOfHappiness.BackgroundActions;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Limelight;
import org.firstinspires.ftc.teamcode.Subsystems.PIDF_Controller;
import org.firstinspires.ftc.teamcode.Subsystems.RobotLocalizer;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Stopper;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.PoseStorage;

@Autonomous (name = "RedDown w/ Pose Tracking") @Disabled
public class RedDowner extends LinearOpMode {

    double shootTime = 3, tipTime = 3.5, lenience = 50, targetVelocity;
    Shooter shooter;

    Limelight limelight;
    MecanumDrive drivetrain;
    Turret turret;
    Stopper stopper;
    Intake intake;
    RobotLocalizer localizer;
    BackgroundActions ba;
    Pose2d initialPose = new Pose2d(-62,-10, Math.toRadians(270));
    Pose2d shoot = new Pose2d(50, -50, Math.toRadians(270));

    @Override
    public void runOpMode() throws InterruptedException {
        shooter = new Shooter(hardwareMap);
        limelight = new Limelight(hardwareMap);
        drivetrain = new MecanumDrive(hardwareMap, initialPose);
        turret = new Turret(hardwareMap);
        stopper = new Stopper(hardwareMap);
        intake = new Intake(hardwareMap);
        localizer = new RobotLocalizer(hardwareMap ,initialPose, RobotLocalizer.allianceColor.RED);
        ba = new BackgroundActions(turret, localizer, limelight, shooter, stopper, drivetrain);

        limelight.switchPipeline(1);

        Action startToPark = drivetrain.actionBuilder(initialPose)
                .strafeToLinearHeading(new Vector2d(-50,-10), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(-50,-56), Math.toRadians(90))
                .build();

        Action startToShoot = drivetrain.actionBuilder(initialPose)
                .strafeToLinearHeading(new Vector2d(-50,-10), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(-50,-50), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(50,-50), Math.toRadians(270))
                .build();

        Action shootToStart = drivetrain.actionBuilder(shoot)
                .strafeToLinearHeading(new Vector2d(-50,-50), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(-50,-10), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(-62,-10), Math.toRadians(270))
                .build();

        Action shootToPark = drivetrain.actionBuilder(shoot)
                .strafeToLinearHeading(new Vector2d(-50,-50), Math.toRadians(90))
                .strafeToLinearHeading(new Vector2d(-45,-56), Math.toRadians(90))
                .build();

        RaceAction getReady = new RaceAction(
                new SleepAction(3.0),
                ba.combinedActions(1450)
        );

        RaceAction waitForTip = new RaceAction(
                new SleepAction(tipTime + shootTime),
                ba.getClosest(),
                ba.getTag()
        );

        RaceAction starttoshoot = new RaceAction(
                startToShoot,
                ba.combinedActions(1450)
        );

        RaceAction shoottostart = new RaceAction(
                shootToStart,
                ba.combinedActions(1450)
        );

        RaceAction refresh = new RaceAction(
                new SleepAction(1.0),
                ba.combinedActions(1450)
        );

        RaceAction refreshAndWait = new RaceAction(
                new SleepAction(shootTime),
                ba.combinedActions(1450)
        );

        RaceAction shoot = new RaceAction(
                ba.combinedActions(1450),
                ba.stopperAction(0.1),
                new SleepAction(shootTime)
        );

        waitForStart();

        Actions.runBlocking(new RaceAction(
                new SequentialAction(
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                // starts intaking and starts up the stopper
                                stopper.setStopper(0.8);

                                intake.intakePower(0.9);
                                return false;
                            }
                        },
                        getReady,
                        waitForTip,
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                telemetry.addData("ethans goober value", "9999");
                                telemetry.update();

                                // refreshes the limelight
                                limelight.getClosest();

                                telemetry.addData("currentagsisee", limelight.tagVisible());
                                telemetry.update();
                                return false;
                            }
                        }
                ),
                new Action() {
                    @Override
                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                        localizer.updateBotPosition();
                        PoseStorage.savedPose = localizer.getBotPose();
                        return true;
                    }
                }
        ));

        // checks if the hive is tipped or not
        if (limelight.tagVisible()) {

            Actions.runBlocking(new RaceAction(
                    new SequentialAction(
                            refresh,
                            new Action() {
                                @Override
                                public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                    shooter.setPIDTarget(1560);
                                    shooter.setVelocity(shooter.shooterPID(shooter.getShooterVelocity()));
                                    return false;
                                }
                            },
                            new SleepAction(1.0),
                            new Action() {
                                @Override
                                public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                    intake.intakePower(0.9);
                                    return false;
                                }
                            },
                            new RaceAction(
                                    ba.combinedActions(1560),
                                    ba.stopperAction(0.1),
                                    new SleepAction(shootTime)
                            ),
                            new Action() {
                                @Override
                                public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                    stopper.setStopper(0.8);
                                    intake.intakePower(0.0);
                                    return false;
                                }
                            },
                            new RaceAction(
                                    startToPark,
                                    new Action() {
                                        @Override
                                        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                            turret.update(-2);
                                            return true;
                                        }
                                    }
                            )
                    ),
                    new Action() {
                        @Override
                        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                            localizer.updateBotPosition();
                            PoseStorage.savedPose = localizer.getBotPose();
                            return true;
                        }
                    }
            ));

        }
        else {

            Actions.runBlocking(new RaceAction(
                    new SequentialAction(
                            new Action() {
                                @Override
                                public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                    telemetry.addData("dfghjkdfghjk", "dfghjklsdfghjk");
                                    telemetry.update();
                                    return false;
                                }
                            },
                            starttoshoot,
                            new Action() {
                                @Override
                                public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                    telemetry.addData("skbidi skbidi", "WAAAAH");
                                    telemetry.update();
                                    return false;
                                }
                            },
                            new SleepAction(1.0),
                            new Action() {
                                @Override
                                public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                    limelight.getClosest();
                                    return false;
                                }
                            }
                    ),
                    new Action() {
                        @Override
                        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                            localizer.updateBotPosition();
                            PoseStorage.savedPose = localizer.getBotPose();
                            return true;
                        }
                    }
            ));

            // checks if the hive is tipped or not
            if (limelight.tagVisible()) {

                Actions.runBlocking(new RaceAction(
                        new SequentialAction(
                                refresh,
                                new Action() {
                                    @Override
                                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                        // waits until flywheel power is good
                                        shooter.setPIDTarget(1600);
                                        shooter.setVelocity(shooter.shooterPID(shooter.getShooterVelocity()));
                                        return false;
                                    }
                                },
                                new SleepAction(1.0),
                                new Action() {
                                    @Override
                                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                        intake.intakePower(0.9);
                                        return false;
                                    }
                                },
                                new RaceAction(
                                        ba.combinedActions(1600),
                                        ba.stopperAction(0.1),
                                        new SleepAction(shootTime)
                                ),
                                new Action() {
                                    @Override
                                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                        stopper.setStopper(0.8);

                                        intake.intakePower(0.0);
                                        return false;
                                    }
                                },
                                new RaceAction(
                                        shootToPark,
                                        new Action() {
                                            @Override
                                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                                turret.update(-2);
                                                return true;
                                            }
                                        }
                                )
                        ),
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                localizer.updateBotPosition();
                                PoseStorage.savedPose = localizer.getBotPose();
                                return true;
                            }
                        }
                ));

            }
            else {

                Actions.runBlocking(new RaceAction(
                        new SequentialAction(
                                shoottostart,
                                refresh,
                                new Action() {
                                    @Override
                                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                        shooter.setPIDTarget(1560);
                                        shooter.setVelocity(shooter.shooterPID(shooter.getShooterVelocity()));
                                        return false;
                                    }
                                },
                                new SleepAction(1.0),
                                new Action() {
                                    @Override
                                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                        intake.intakePower(0.9);
                                        return false;
                                    }
                                },
                                new RaceAction(
                                        ba.combinedActions(1560),
                                        ba.stopperAction(0.1),
                                        new SleepAction(shootTime)
                                ),
                                new Action() {
                                    @Override
                                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                        stopper.setStopper(0.8);

                                        intake.intakePower(0.0);
                                        return false;
                                    }
                                },
                                new RaceAction(
                                        startToPark,
                                        new Action() {
                                            @Override
                                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                                turret.update(-2);
                                                return true;
                                            }
                                        }
                                )
                        ),
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                localizer.updateBotPosition();
                                PoseStorage.savedPose = localizer.getBotPose();
                                return true;
                            }
                        }
                ));
            }
        }
        turret.update(2);
        PoseStorage.savedPose = localizer.getBotPose();
    }
}