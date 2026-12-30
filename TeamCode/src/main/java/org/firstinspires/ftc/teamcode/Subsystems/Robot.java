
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
    LED led;
    RobotLocalizer.allianceColor allianceColor;
    Telemetry telemetry;
    FtcDashboard dash;
    Gamepad gamepad1;
    Gamepad gamepad2;

    private ElapsedTime tagLostTimer = new ElapsedTime();
    private boolean usingLimelight = false;
    private boolean turretLockEnabled = false;
    private boolean manualTurret = false;
    private double holdFlowerPose = .8;
    private int pipelineColor = 0;

    private boolean isMoving = false;

    public Robot(Telemetry telemetry, HardwareMap hardwareMap, RobotLocalizer.allianceColor allianceColor, Pose2d startPose, Gamepad gamepad1, Gamepad gamepad2) {
        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        outtake = new Shooter(hardwareMap);
        limelight = new Limelight(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        flowerIntake = new FlowerIntake(hardwareMap);
        stopper = new Stopper(hardwareMap);
        led = new LED(hardwareMap);

        this.allianceColor = allianceColor;
        dash = FtcDashboard.getInstance();
        localizer = new RobotLocalizer(hardwareMap, startPose, allianceColor);
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;

        pipelineColor = allianceColor == RobotLocalizer.allianceColor.RED ? 2 : 0;

        limelight.switchPipeline(allianceColor == RobotLocalizer.allianceColor.BLUE ? 0: 2);
        this.telemetry = telemetry;
    }

    public void start() {
        holdFlowerPose = .8;
        flowerIntake.setFlowerIntake(holdFlowerPose);
    }

    public void update() {
        TelemetryPacket packet = new TelemetryPacket();
        localizer.updateBotPosition();
        limelight.getClosest();
        Pose2d currentBotPose = localizer.getBotPose();
        double distanceToGoal = localizer.getDistanceToGoal();

        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.left_trigger, gamepad1.right_trigger);

        // Check actual robot movement using Pinpoint velocity (inches per second)
/*
        double robotSpeed = Math.hypot(localizer.getVelocityX(), localizer.getVelocityY());

        boolean isMoving = robotSpeed > 1.0;

        if (turretLockEnabled && !manualTurret) {
            if (limelight.tagVisible()) {
                tagLostTimer.reset();
                usingLimelight = true;
            } else if (tagLostTimer.seconds() > 0.1 ) {
                usingLimelight = false;
            }

            if (!isMoving && usingLimelight) {
                double tx = limelight.getTx();
                turret.limelightTracking();
                telemetry.addData("Turret locked", "Limelight Active");

            } else if (currentBotPose != null) {
                turret.update(localizer.angleToGoalWithVelocity(telemetry));
                telemetry.addData("Turret Lock", "ODOMETRY ACTIVE (Moving)");
                telemetry.addData("Hive Target X", localizer.GOAL_X);
                telemetry.addData("Hive Target Y", localizer.GOAL_Y);
                localizer.printTelem(telemetry);

            } else {
                turret.setPowerRaw(0);
                telemetry.addData("Turret Lock", "WAITING FOR MOVEMENT");
            }

        } else {
            telemetry.addData("Turret Lock", "DISABLED");
            if (!manualTurret) {
                turret.setPowerRaw(0);
            }
        }
 */

        double robotSpeed = Math.hypot(localizer.getVelocityX(), localizer.getVelocityY());
        if (robotSpeed > 3.0) {
            isMoving = true;
        } else if (robotSpeed < 0.5) {
            isMoving = false;
        }

        if (turretLockEnabled && !manualTurret) {
            if (limelight.tagVisible()) {
                tagLostTimer.reset();
                usingLimelight = true;
            } else if (tagLostTimer.seconds() > 0.4) {
                usingLimelight = false;
            }

            if (!isMoving && usingLimelight) {
                turret.limelightTracking();
                telemetry.addData("Turret locked", "Limelight Active");
            } else if (currentBotPose != null) {
                turret.update(localizer.angleToGoalWithVelocity(telemetry));
                telemetry.addData("Turret Lock", "ODOMETRY ACTIVE (Moving)");
                telemetry.addData("Hive Target X", localizer.GOAL_X);
                telemetry.addData("Hive Target Y", localizer.GOAL_Y);
                localizer.printTelem(telemetry);
            } else {
                turret.setPowerRaw(0);
                telemetry.addData("Turret Lock", "WAITING FOR MOVEMENT");
            }
        } else {
            telemetry.addData("Turret Lock", "DISABLED");
            if (!manualTurret) {
                turret.setPowerRaw(0);
            }
        }

        if (gamepad2.left_trigger > 0.1) {
            turret.setPowerRaw(.5 * -gamepad2.left_trigger);
            manualTurret = true;
        } else {
            manualTurret = false;
        }

        if (gamepad2.rightStickButtonWasPressed()) {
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

        if (gamepad1.a) {
            intake.intakePower(0.85);
            stopper.setStopper(.1);
        } else if (gamepad1.b) {
            intake.intakePower(0.6);
            stopper.setStopper(.34);
        } else {
            intake.intakePower(0.0);
            stopper.setStopper(.34);
        }

        //Flower Intake find pos value if .1 or .9
        if(gamepad1.leftBumperWasPressed()) {
            if (holdFlowerPose == .8) {
                holdFlowerPose = 0.05;
            } else {
                holdFlowerPose = .8;
            }
        }

        flowerIntake.setFlowerIntake(holdFlowerPose);

        if (gamepad2.bWasPressed()) {
            shooter.setShooterPower(distanceToGoal, 50);
        }

        if (gamepad2.xWasPressed()) {
            shooter.setShooterPower(distanceToGoal, -50);
        }

        shooter.setShooterPower(distanceToGoal);

        if(currentBotPose != null) {
            //1 scoring 2 raudience
            if (currentBotPose.position.x > 0) {
                limelight.switchPipeline(pipelineColor);
            } else {
                limelight.switchPipeline(1 + pipelineColor);
            }
        }

        //SET LED TO GREEN
        if(currentBotPose != null && Math.abs(currentBotPose.position.x) > 43.515748 && (RobotLocalizer.allianceColor.BLUE == allianceColor? currentBotPose.position.y > -30 : currentBotPose.position.y < 30)) {
            led.setColor(0.5);
        }
        else{
            led.setColor(0);
        }
        // gamepad 2 stuff
        if (gamepad2.yWasPressed()) {
            turret.setPowerRaw(0);
        }

        if (gamepad2.backWasPressed()) {
            currentBotPose = new Pose2d(68, -68, 90);
        }

        if (gamepad2.dpadUpWasPressed()) {
            shooter.setVerticalTranslation(20);
        }

        if (gamepad2.dpadDownWasPressed()) {
            shooter.setVerticalTranslation(-20);
        }

        if (gamepad2.dpadLeftWasPressed()) {
            localizer.goalXInc(-2);
        }

        if (gamepad2.dpadRightWasPressed()) {
            localizer.goalXInc(2);
        }

        telemetry.addData("flyPower", shooter.getFlyPower());
        telemetry.addData("Robot Speed (in/s)", robotSpeed);
        telemetry.addData("Robot Moving", isMoving);

        if (currentBotPose != null) {
            telemetry.addData("Robot X", currentBotPose.position.x);
            telemetry.addData("Robot Y", currentBotPose.position.y);
            telemetry.addData("Robot Heading", Math.toDegrees(currentBotPose.heading.log()));
        }

        packet.put("Turret Actual Velocity", shooter.getShooterVelocity());
        packet.put("Turret Desired Power", 3.36048 * distanceToGoal + 1300.87065);

        telemetry.addData("distance from goal", distanceToGoal);
        telemetry.addData("LIMELIGHT", limelight.tagVisible());

        dash.sendTelemetryPacket(packet);
        telemetry.update();
    }

    public double getTurretTargetAngle() {
        return turret.getTargetAngle();
    }

    public double getVelocityX() {
        return localizer.getVelocityX();
    }

    public double getVelocityY() {
        return localizer.getVelocityY();
    }

    public double getX() {
        return localizer.getBotPose().position.x;
    }

    public double getY() {
        return localizer.getBotPose().position.y;
    }

    public double getHeadingRadians() {
        return localizer.getBotPose().heading.toDouble();
    }
}