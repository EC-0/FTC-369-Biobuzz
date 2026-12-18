
package org.firstinspires.ftc.teamcode.TeleOpClasses;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RoadRunner.PoseStorage;
import org.firstinspires.ftc.teamcode.Subsystems.Robot;
import org.firstinspires.ftc.teamcode.Subsystems.RobotLocalizer;

@Config
@TeleOp(name = "SOTM Test", group = "Test")
public class SOTM extends OpMode {
    Robot robot;
    public static double VELOCITY_SCALE = 0.25;
    FtcDashboard dashboard;
    TelemetryPacket packet;
    @Override
    public void init() {
        robot = new Robot(telemetry, hardwareMap, RobotLocalizer.allianceColor.BLUE, PoseStorage.savedPose, gamepad1, gamepad2);
        robot.start();
        dashboard = FtcDashboard.getInstance();
    }

    @Override
    public void loop() {
        robot.update();
        packet = new TelemetryPacket(false);
        double x = robot.getX();
        double y = robot.getY();
        double vx = robot.getVelocityX();
        double vy = robot.getVelocityY();
        packet.put("X", x);
        packet.put("Y", y);
        packet.put("Vx", vx);
        packet.put("Vy", vy);
        packet.put("Heading", robot.getHeadingRadians());
        // Draw robot on Dashboard field
        packet.fieldOverlay().setStroke("#00BFFF");
        // Draw velocity vector
        double endX = x + vx * VELOCITY_SCALE;
        double endY = y + vy * VELOCITY_SCALE;
        drawVector(packet.fieldOverlay(), x, y, endX, endY, "#FFD700");
        dashboard.sendTelemetryPacket(packet);
        telemetry.addData("X", x);
        telemetry.addData("Y", y);
        telemetry.addData("Velocity X", vx);
        telemetry.addData("Velocity Y", vy);
        telemetry.addData("Heading", robot.getHeadingRadians());
        telemetry.addData("Storage X", PoseStorage.savedPose.position.x);
        telemetry.addData("Storage Y", PoseStorage.savedPose.position.y);
        telemetry.addData("Storage Heading", PoseStorage.savedPose.heading.toDouble());
        telemetry.update();
    }
    private void drawVector(Canvas canvas, double x1, double y1, double x2, double y2, String color) {
        double length = Math.hypot(x2 - x1, y2 - y1);
        if (length < 0.5) {
            return;
        }
        canvas.setStroke(color);
        canvas.setStrokeWidth(2);
        canvas.strokeLine(x1, y1, x2, y2);
        double angle = Math.atan2(y2 - y1, x2 - x1);
        double headLen = 2.0;
        double headAngle = Math.toRadians(25);
        canvas.strokeLine(x2, y2, x2 - headLen * Math.cos(angle - headAngle), y2 - headLen * Math.sin(angle - headAngle));
        canvas.strokeLine(x2, y2, x2 - headLen * Math.cos(angle + headAngle), y2 - headLen * Math.sin(angle + headAngle));
    }
}
