package org.firstinspires.ftc.teamcode.RoadRunner.CompleteAutos;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Limelight;
import org.firstinspires.ftc.teamcode.Subsystems.RobotLocalizer;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Stopper;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

@Autonomous (name = "Red Up w/ Pose Tracking and Flower Intake")
public class RedAutoUp extends LinearOpMode {

    double shootTime = 3, tipTime = 5;

    Shooter shooter;
    Limelight limelight;
    MecanumDrive drivetrain;
    Turret turret;
    Stopper stopper;
    Intake intake;
    RobotLocalizer localizer;

    Pose2d initialPose = new Pose2d(62, -14, Math.toRadians(270));
    Pose2d garden = new Pose2d(62, -59, Math.toRadians(270));

    @Override
    public void runOpMode() throws InterruptedException {

        shooter = new Shooter(hardwareMap);
        limelight = new Limelight(hardwareMap);
        drivetrain = new MecanumDrive(hardwareMap, initialPose);
        turret = new Turret(hardwareMap);
        stopper = new Stopper(hardwareMap);
        intake = new Intake(hardwareMap);
        localizer = new RobotLocalizer(hardwareMap, initialPose, RobotLocalizer.allianceColor.RED);

        limelight.switchPipeline(1);

        Action startToGarden = drivetrain.actionBuilder(initialPose)
                .strafeToLinearHeading(new Vector2d(62, -59), Math.toRadians(270))
                .build();

        waitForStart();

    }
}
