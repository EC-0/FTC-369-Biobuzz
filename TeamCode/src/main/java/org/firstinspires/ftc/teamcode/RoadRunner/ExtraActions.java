package org.firstinspires.ftc.teamcode.RoadRunner;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SleepAction;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Limelight;
import org.firstinspires.ftc.teamcode.Subsystems.RobotLocalizer;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Stopper;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.PoseStorage;

public class ExtraActions {
    Turret turret;
    RobotLocalizer localizer;
    MecanumDrive drivetrain;
    Limelight limelight;
    Shooter shooter;
    Stopper stopper;
    Intake intake;
    FlowerIntake flowerIntake;

    public ExtraActions(Turret turret, RobotLocalizer localizer, Limelight limelight, Shooter shooter, Stopper stopper, MecanumDrive drivetrain, Intake intake, FlowerIntake flowerIntake) {
        this.turret = turret;
        this.localizer = localizer;
        this.limelight = limelight;
        this.shooter = shooter;
        this.stopper = stopper;
        this.drivetrain = drivetrain;
        this.intake = intake;
        this.flowerIntake = flowerIntake;
    }

    public Action maintainOnMove() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                intake.intakePower(0.9);
                limelight.getClosest();
                if(limelight.tagVisible()){
                    turret.limelightTracking();;
                }
                else {
                    turret.update(localizer.angleToGoal());
                }
                shooter.regression(localizer.getDistanceToGoal());
                stopper.setStopper(0.34);
                return true;
            }
        };
    }

    public Action shoot() {
        return new RaceAction(
                new SleepAction(2.5),
                new Action() {
                    @Override
                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                        intake.intakePower(0.9);
                        limelight.getClosest();
                        if(limelight.tagVisible()){
                            turret.limelightTracking();;
                        }
                        else {
                            turret.update(localizer.angleToGoal());
                        }
                        shooter.regression(localizer.getDistanceToGoal());
                        stopper.setStopper(0.1);
                        return true;
                    }
                }
        );
    }

    public Action shootForLonger() {
        return new RaceAction(
                new SleepAction(5),
                new Action() {
                    @Override
                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                        intake.intakePower(0.9);
                        limelight.getClosest();
                        if(limelight.tagVisible()){
                            turret.limelightTracking();;
                        }
                        else {
                            turret.update(localizer.angleToGoal());
                        }
                        shooter.regression(localizer.getDistanceToGoal());
                        stopper.setStopper(0.1);
                        return true;
                    }
                }
        );
    }

    public Action prepare() {
        return new RaceAction(
                new SleepAction(1.5),
                new Action() {
                    @Override
                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                        intake.intakePower(0.9);
                        limelight.getClosest();
                        if(limelight.tagVisible()){
                            turret.limelightTracking();;
                        }
                        else {
                            turret.update(localizer.angleToGoal());
                        }
                        shooter.regression(localizer.getDistanceToGoal());
                        stopper.setStopper(0.34);
                        return true;
                    }
                }
        );
    }

    public Action shootOnTheMove() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                intake.intakePower(0.9);
                limelight.getClosest();
                if(limelight.tagVisible()){
                    turret.limelightTracking();;
                }
                else {
                    turret.update(localizer.angleToGoal());
                }
                shooter.regression(localizer.getDistanceToGoal());
                stopper.setStopper(0.1);
                return true;
            }
        };
    }

    public Action raiseFlowerIntake() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                flowerIntake.setFlowerIntake(0.7);
                return false;
            }
        };
    }

    public Action lowerFlowerIntake() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                flowerIntake.setFlowerIntake(0.01);
                return false;
            }
        };
    }

    public Action pipelineSwitch(int pipeline) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                limelight.switchPipeline(pipeline);
                return false;
            }
        };
    }
}
