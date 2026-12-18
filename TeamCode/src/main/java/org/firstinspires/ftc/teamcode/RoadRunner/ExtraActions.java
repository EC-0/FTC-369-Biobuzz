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

    public ExtraActions(Turret turret, RobotLocalizer localizer, MecanumDrive drivetrain, Limelight limelight, Shooter shooter, Stopper stopper, Intake intake, FlowerIntake flowerIntake) {
        this.turret = turret;
        this.localizer = localizer;
        this.drivetrain = drivetrain;
        this.limelight = limelight;
        this.shooter = shooter;
        this.stopper = stopper;
        this.intake = intake;
        this.flowerIntake = flowerIntake;
    }

    public Action shoot() {
        return new RaceAction(
                new Action() {
                    @Override
                    public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                        intake.intakePower(0.85);
                        stopper.setStopper(0.1);
                        limelight.getClosest();
                        if (limelight.tagVisible()) {
                            turret.limelightTracking();
                        }
                        else {
                            turret.update(localizer.angleToGoal());
                        }
                        shooter.regression(localizer.getDistanceToGoal());
                        return true;
                    }
                },
                new SleepAction(3)
        );
    }

    public Action maintainShooting() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {

                    intake.intakePower(0.85);
                    limelight.getClosest();
                    if (limelight.tagVisible()) {
                        turret.limelightTracking();
                    }
                    else {
                        turret.update(localizer.angleToGoal());
                    }
                    shooter.regression(localizer.getDistanceToGoal());
                    return true;
            }
        };
    }

    public Action setFlowerIntake(double pos) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                flowerIntake.setFlowerIntake(pos);
                return false;
            }
        };
    }

    public Action saveYourPose() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                localizer.updateBotPosition();
                PoseStorage.savedPose = localizer.getBotPose();
                return true;
            }
        };
    }

    public Action turretReset() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                turret.update(-2);
                return true;
            }
        };
    }

    public Action useStopper() {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                stopper.setStopper(0.7);
                return false;
            }
        };
    }
}
