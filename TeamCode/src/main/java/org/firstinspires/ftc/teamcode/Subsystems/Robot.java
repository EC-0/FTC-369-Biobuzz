package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Robot {
    Drivetrain drive;
    RobotLocalizer localizer;
    Limelight limelight;
    Intake intake;
    Shooter outtake;
    Turret turret;
    Shooter shooter;
    Stopper stopper;
    FlowerIntake flowerIntake;
    RobotLocalizer.allianceColor allianceColor;
    Telemetry telemetry;
    FtcDashboard dash;

    Gamepad gamepad1;
    Gamepad gamepad2;
    private ElapsedTime tagLostTimer = new ElapsedTime();
    private boolean usingLimelight = false;
    private boolean turretLockEnabled = false;
    private boolean manualTurret = false;
    private double holdFlowerPose = .7;

    // Velocity estimation fields for Shoot-on-the-Move
    private Pose2d lastBotPose = null;
    private long lastPoseTimeNanos = 0;
    private double fieldVelX = 0.0;
    private double fieldVelY = 0.0;
    private static final double VEL_FILTER_ALPHA = 0.25;

    public Robot(Telemetry telemetry, HardwareMap hardwareMap, RobotLocalizer.allianceColor allianceColor, Pose2d startPose, Gamepad gamepad1, Gamepad gamepad2){
        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        outtake = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        flowerIntake = new FlowerIntake(hardwareMap);
        limelight = new Limelight(hardwareMap);
        stopper = new Stopper(hardwareMap);
        this.allianceColor = allianceColor;
        dash = FtcDashboard.getInstance();
        localizer = new RobotLocalizer(hardwareMap, startPose, allianceColor);

        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;

        limelight.switchPipeline(allianceColor == RobotLocalizer.allianceColor.BLUE ? 0: 1);
        this.telemetry = telemetry;
    }

    public void start(){
        holdFlowerPose = .7;
        flowerIntake.setFlowerIntake(holdFlowerPose);
    }

    public void update(){
        TelemetryPacket packet = new TelemetryPacket();

        localizer.updateBotPosition();
        limelight.getClosest();

        Pose2d currentBotPose = localizer.getBotPose();
        updateFieldVelocity(currentBotPose);

        double distanceToGoal = localizer.getDistanceToGoal();

        // Calculate Shoot-on-the-Move solution whenever we have a valid pose
        MobileShoot mobileShot = null;
        if (currentBotPose != null) {
            mobileShot = MobileShoot.calculate(
                    currentBotPose.position.x, currentBotPose.position.y, currentBotPose.heading.log(), fieldVelX, fieldVelY, localizer.GOAL_X, localizer.GOAL_Y
            );
        }

        // Use virtual distance for shooter speed when turret lock is active
        double shootingDistance = (turretLockEnabled && mobileShot != null) ? mobileShot.effectiveDistance : distanceToGoal;

        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.left_trigger, gamepad1.right_trigger);
        if (turretLockEnabled && !manualTurret) {
            boolean isMoving = Math.hypot(fieldVelX, fieldVelY) > 3.0; // > 3 in/s counts as moving
            if (!isMoving && limelight.getTag() != null) {
                tagLostTimer.reset();
                usingLimelight = true;
            } else if (isMoving || tagLostTimer.seconds() > 0.25) {
                usingLimelight = false;
            }

            if (usingLimelight) {
                turret.limelightTracking();
                telemetry.addData("Turret locked", "Limelight Active");
            } else if (mobileShot != null) {
                turret.update(mobileShot.compensatedBotErrorDeg);
                telemetry.addData("Turret Lock", "SHOOT ON THE MOVE ACTIVE");
                telemetry.addData("Shot Valid", mobileShot.isValid);
                telemetry.addData("Effective Distance", mobileShot.effectiveDistance);
                localizer.printTelem(telemetry);
            }
        } else {
            usingLimelight = false;
            telemetry.addData("Turret Lock", "DISABLED");
            turret.setPowerRaw(0);
        }

        if(gamepad2.left_trigger > 0.1){
            turret.setPowerRaw(.5*-gamepad2.left_trigger);
            manualTurret = true;
        }
        else{
            manualTurret = false;
        }

        if(gamepad2.rightStickButtonWasPressed()){
            turret.resetEncoder();
        }

        if (gamepad2.leftBumperWasPressed()) {
            shooter.setShooterMode();
        }
        if (gamepad2.rightBumperWasPressed()) {
            turretLockEnabled = !turretLockEnabled;
        }
        if (gamepad1.x) {
            drive.resetHeading();
        }

        // Normal shooting button (gamepad1.a) with Shoot-on-the-Move safety gate
        if (gamepad1.a) {
            intake.intakePower(0.9);
            boolean canFire = !turretLockEnabled || usingLimelight || (mobileShot != null && mobileShot.isValid && turret.isOnTarget(3.0));
            if(canFire){
                stopper.setStopper(0.1);
            }
            else{
                stopper.setStopper(0.34);
            }
        } else if (gamepad2.a) {
            intake.intakePower(0.6);
            stopper.setStopper(.34);
        } else if (gamepad2.b) {
            intake.intakePower(-.8);
        } else {
            intake.intakePower(0.0);
            stopper.setStopper(.34);
        }

        // Flower Intake find pos value if .1 or .9
        if(gamepad1.leftBumperWasPressed()) {
            if (holdFlowerPose == .7) {
                holdFlowerPose = .2;
            } else {
                holdFlowerPose = .7;
            }
        }

        flowerIntake.setFlowerIntake(holdFlowerPose);

        if (gamepad2.bWasPressed()) {
            shooter.setShooterPower(shootingDistance, 50);
        }
        if (gamepad2.xWasPressed()) {
            shooter.setShooterPower(shootingDistance, -50);
        }
        shooter.setShooterPower(shootingDistance);

        // gamepad 2 stuff
        if (gamepad2.yWasPressed()) {
            turret.setPowerRaw(0);
        }
        if (gamepad2.backWasPressed()) {
            currentBotPose = new Pose2d(68, -68, 90);
        }
        if(gamepad2.dpadUpWasPressed()){
            shooter.setVerticalTranslation(20);
        }
        if(gamepad2.dpadDownWasPressed()){
            shooter.setVerticalTranslation(-20);
        }

        telemetry.addData("flyPower", shooter.getFlyPower());
        if (currentBotPose != null) {
            telemetry.addData("Robot X", currentBotPose.position.x);
            telemetry.addData("Robot Y", currentBotPose.position.y);
            telemetry.addData("Robot Heading", Math.toDegrees(currentBotPose.heading.log()));
            telemetry.addData("Field Vel X/Y", String.format("%.1f / %.1f", fieldVelX, fieldVelY));
        }

        packet.put("Turret Actual Velocity", shooter.getShooterVelocity());
        packet.put("Turret Desired Power", 3.36048 * shootingDistance + 1300.87065);

        telemetry.addData("distance from goal", distanceToGoal);
        telemetry.addData("Distance from April Tag", limelight.getDistance());
        telemetry.addData("LIMELIGHT", limelight.getTag());
        dash.sendTelemetryPacket(packet);
        telemetry.update();
    }

    private void updateFieldVelocity(Pose2d currentPose) {
        long now = System.nanoTime();
        if (currentPose == null) {
            return;
        }
        if (lastBotPose == null || lastPoseTimeNanos == 0) {
            lastBotPose = currentPose;
            lastPoseTimeNanos = now;
            return;
        }
        double dt = (now - lastPoseTimeNanos) / 1e9;
        if (dt > 0.001 && dt < 0.25) {
            double rawVx = (currentPose.position.x - lastBotPose.position.x) / dt;
            double rawVy = (currentPose.position.y - lastBotPose.position.y) / dt;
            fieldVelX += VEL_FILTER_ALPHA * (rawVx - fieldVelX);
            fieldVelY += VEL_FILTER_ALPHA * (rawVy - fieldVelY);
        }
        lastBotPose = currentPose;
        lastPoseTimeNanos = now;
    }
}
