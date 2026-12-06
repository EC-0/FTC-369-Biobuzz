package org.firstinspires.ftc.teamcode.TeleOpClasses;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RoadRunner.PoseStorage;
import org.firstinspires.ftc.teamcode.Subsystems.Robot;
import org.firstinspires.ftc.teamcode.Subsystems.RobotLocalizer;

@TeleOp(name = "Blue Teleop")
public class BlueTele extends OpMode {
    Robot robot;
    @Override
    public void init() {
        robot = new Robot(telemetry, hardwareMap, RobotLocalizer.allianceColor.BLUE, PoseStorage.savedPose, gamepad1, gamepad2);
        robot.start();
    }

    @Override
    public void loop() {
        robot.update();
    }
}
