package org.firstinspires.ftc.teamcode.RoadRunner.SimpleAutos.FunFunPitsOfHappiness;

import android.app.slice.SliceMetrics;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Limelight;
import org.firstinspires.ftc.teamcode.Subsystems.RobotLocalizer;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Stopper;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.PoseStorage;

public class BackgroundActions {
    Turret turret;
    RobotLocalizer localizer;
    MecanumDrive drivetrain;
    Limelight limelight;
    Shooter shooter;
    Stopper stopper;

    public BackgroundActions(Turret turret, RobotLocalizer localizer, Limelight limelight, Shooter shooter, Stopper stopper, MecanumDrive drivetrain) {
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

    // sets the power of the flywheel
    public Action setTurretPower() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                shooter.regression(localizer.getDistanceToGoal());
                return true;
            }
        };
    }

    // updates the localizer
    public Action updateLocalizer() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                localizer.updateBotPosition();
                turret.update(localizer.angleToGoal());
                if(limelight.tagVisible()){
                    turret.limelightTracking();
                }
                return true;
            }
        };
    }

    // updates and gets the closest april tag
    public Action getClosest() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                limelight.getClosest();
                return true;
            }
        };
    }

    // combines update(), setTurretPower() and getClosest()
    public Action combinedActions(double vel) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                shooter.setPIDTarget(vel);
                shooter.setVelocity(shooter.shooterPID(shooter.getShooterVelocity()));
//                localizer.updateBotPosition();
                limelight.getClosest();
                if (limelight.tagVisible()) {
                    turret.limelightTracking();
                }
                else {
                    turret.update(localizer.angleToGoal());
                }
                PoseStorage.savedPose = localizer.getBotPose();
                return true;
            }
        };
    }

    // only returns and ends the action when it spots tags
    public Action getTag() {
        return  new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                return (limelight.tagVisible());
            }
        };
    }

    // only returns and ends the action when it doesn't spot a tag
    public Action dontGetTag() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                return (limelight.tagVisible());
            }
        };
    }

    // just sets the stopper
    public Action stopperAction(double power) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                stopper.setStopper(power);
                return true;
            }
        };
    }

}