package org.firstinspires.ftc.teamcode.RoadRunner.SimpleAutos.Experimental;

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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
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
import org.firstinspires.ftc.teamcode.Subsystems.FlowerIntake;

@Autonomous (name = "RedUp w/ Pose Tracking") @Disabled
public class RedUpper extends LinearOpMode {
    double shootTime = 3, tipTime = 3.5, lenience = 50, targetVelocity = 1650;
    FlowerIntake flowerIntake;
    Limelight limelight;
    MecanumDrive drivetrain;
    Turret turret;
    Shooter shooter;
    Stopper stopper;
    Intake intake;
    RobotLocalizer localizer;
    BackgroundActions ba;
    Pose2d initialPose = new Pose2d(62, -12, Math.toRadians(270));
    Pose2d garden = new Pose2d(62, -58, Math.toRadians(270));
    Pose2d shoot = new Pose2d(-62, -45, Math.toRadians(270));
    Pose2d park = new Pose2d(-25, -62, Math.toRadians(270));
    @Override
    public void runOpMode() throws InterruptedException {
        flowerIntake = new FlowerIntake(hardwareMap);
        limelight = new Limelight(hardwareMap);
        drivetrain = new MecanumDrive(hardwareMap, initialPose);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        stopper = new Stopper(hardwareMap);
        intake = new Intake(hardwareMap);
        localizer = new RobotLocalizer(hardwareMap ,initialPose, RobotLocalizer.allianceColor.RED);
        ba = new BackgroundActions(turret, localizer, limelight, shooter, stopper, drivetrain);

        limelight.switchPipeline(1);

        Action startToGarden = drivetrain.actionBuilder(initialPose)
                .strafeToLinearHeading(new Vector2d(62, -58), Math.toRadians(270))
                .build();

        Action gardenToShoot = drivetrain.actionBuilder(garden)
                .strafeToLinearHeading(new Vector2d(62, -45), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(-62, -45), Math.toRadians(270))
                .build();

        Action shootToGarden = drivetrain.actionBuilder(shoot)
                .strafeToLinearHeading(new Vector2d(62, -50), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(62, -58), Math.toRadians(270))
                .build();

        Action shootToPark = drivetrain.actionBuilder(shoot)
                .strafeToLinearHeading(new Vector2d(-25, -45), Math.toRadians(90))
                .strafeToLinearHeading(new Vector2d(-25, -56), Math.toRadians(90))
                .build();

        Action gardenToPark = drivetrain.actionBuilder(garden)
                .strafeToLinearHeading(new Vector2d(62, -40), Math.toRadians(90))
                .strafeToLinearHeading(new Vector2d(-25, -56), Math.toRadians(90))
                .build();

        Action gardenToStart = drivetrain.actionBuilder(garden)
                .strafeToLinearHeading(new Vector2d(62,-12), Math.toRadians(270))
                .build();

        RaceAction starttogarden = new RaceAction(
                startToGarden,
                ba.combinedActions(1600)
        );

        RaceAction gardentoshoot = new RaceAction(
                gardenToShoot,
                ba.combinedActions(1600)
        );

        RaceAction shoottogarden = new RaceAction(
                shootToGarden,
                ba.combinedActions(1600)
        );

        RaceAction getReady = new RaceAction(
                new SleepAction(2.0),
                ba.update(),
                ba.setTurretPower()
        );

        RaceAction waitForTip = new RaceAction(
                new SleepAction(tipTime),
                ba.getClosest(),
                ba.dontGetTag(),
                ba.combinedActions(1600)
        );

        RaceAction refresh = new RaceAction(
                new SleepAction(1.0),
                ba.combinedActions(1600)
        );

        RaceAction refreshAndWait = new RaceAction(
                new SleepAction(shootTime),
                ba.combinedActions(1600)
        );

        RaceAction gardentostart = new RaceAction(
                gardenToStart,
                ba.combinedActions(1600)
        );

        RaceAction shoot = new RaceAction(
                ba.combinedActions(1600),
                ba.stopperAction(0.1),
                new SleepAction(shootTime)
        );

        waitForStart();

        Actions.runBlocking(new RaceAction(
                new SequentialAction(
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                stopper.setStopper(0.8);
                                return false;
                            }
                        },
                        getReady,
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                shooter.setPIDTarget(1500);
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
                                ba.combinedActions(1500),
                                ba.stopperAction(0.1),
                                new SleepAction(shootTime)
                        ),
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                stopper.setStopper(0.8);
                                return false;
                            }
                        },
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                flowerIntake.setFlowerIntake(0.2);
                                return false;
                            }
                        },
                        starttogarden,
                        gardentostart,
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                flowerIntake.setFlowerIntake(0.7);
                                return false;
                            }
                        },
                        new SleepAction(0.5),
                        waitForTip,
                        new Action() {
                            @Override
                            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                // just updates the limelight again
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

        if (limelight.tagVisible()) {

            Actions.runBlocking(new RaceAction(
                    new SequentialAction(
                            refresh,
                            new Action() {
                                @Override
                                public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                    // waits until flywheel power is good enough
                                    shooter.setPIDTarget(1500);
                                    shooter.setVelocity(shooter.shooterPID(shooter.getShooterVelocity()));
                                    return false;
                                }
                            },
                            new RaceAction(
                                    new SleepAction(1.0),
                                    new Action() {
                                        @Override
                                        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                            shooter.setPIDTarget(1500);
                                            shooter.setVelocity(shooter.shooterPID(shooter.getShooterVelocity()));
                                            return true;
                                        }
                                    }

                            ),

                            new Action() {
                                @Override
                                public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                    intake.intakePower(0.9);
                                    stopper.setStopper(0.1);
                                    return false;
                                }
                            },
                            new RaceAction(
                                    ba.combinedActions(1500),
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
                            starttogarden,
                            new RaceAction(
                                    gardenToPark,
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
                            starttogarden,
                            gardentoshoot,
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

            if (limelight.tagVisible()) {

                // refreshes the aim and flywheel power
                Actions.runBlocking(new RaceAction(
                        new SequentialAction(
                                refresh,
                                new Action() {
                                    @Override
                                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                        shooter.setPIDTarget(1525);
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
                                        ba.combinedActions(1525),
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
                                shoottogarden,
                                gardentostart,
                                refresh,
                                new Action() {
                                    @Override
                                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                                        shooter.setPIDTarget(1500);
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
                                        ba.combinedActions(1500),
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
                                startToGarden,
                                new RaceAction(
                                        gardenToPark,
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