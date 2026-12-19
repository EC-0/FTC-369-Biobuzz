package org.firstinspires.ftc.teamcode.RoadRunner;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SleepAction;

import org.firstinspires.ftc.teamcode.MecanumDrive;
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

    public ExtraActions(Turret turret, RobotLocalizer localizer, Limelight limelight, Shooter shooter, Stopper stopper, MecanumDrive drivetrain) {
        this.turret = turret;
        this.localizer = localizer;
        this.limelight = limelight;
        this.shooter = shooter;
        this.stopper = stopper;
        this.drivetrain = drivetrain;
    }

    // the aiming part of the turret
    public Action update() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                turret.update(localizer.angleToGoal());
                if(limelight.tagVisible()){
                    turret.limelightTracking();;
                }
                return true;
            }
        };
    }

    public Action maintainOnMove() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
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
                new SleepAction(3),
                new Action() {
                    @Override
                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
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
}
