package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;

public class RobotLocalizer {
    MecanumDrive drive;
    public enum allianceColor {BLUE, RED}
    allianceColor alliance;
    public double GOAL_X = 10;
    public double GOAL_Y;
    double targetFieldAngle;
    double targetRelativeAngle;

    public RobotLocalizer(HardwareMap hardwareMap, Pose2d startPose, allianceColor alliance){
        drive = new MecanumDrive(hardwareMap, startPose);
        this.alliance = alliance;

        if(alliance == allianceColor.BLUE){//FIND THE ACTUAL VALUES FOR THESE
            GOAL_Y = 10;
        }
        else{
            GOAL_Y = -10;
        }
    }
    public void updateBotPosition(){
        drive.updatePoseEstimate();
    }
    public Pose2d getBotPose(){
        return drive.localizer.getPose();
    }
    public double getDistanceToGoal(){
        Pose2d currentPose = getBotPose();
        goalTarget();
        return Math.hypot((Math.abs(GOAL_X - currentPose.position.x)), (Math.abs(GOAL_Y - currentPose.position.y)));
    }
    public double angleToGoal(){
        Pose2d currentPose = getBotPose();
        goalTarget();

        targetFieldAngle = Math.atan2(GOAL_Y - currentPose.position.y, GOAL_X - currentPose.position.x);
        targetRelativeAngle = AngleUnit.normalizeRadians(targetFieldAngle - currentPose.heading.log());
        return Math.toDegrees(targetRelativeAngle) % 360; //TODO YO FIX TS BRO WE HAVE TO DELETE THE 180 ROTATIONAL TRANSLATION TWIN
    }
    public void goalTarget(){
        Pose2d currentPose = getBotPose();
        if(currentPose.position.x <0){
            GOAL_X = -10;
        }
        else{
            GOAL_X = 10;
        }
    }
    public void printTelemetry(Telemetry t){
        t.addData("relative angle:", targetRelativeAngle);
        t.addData("field angle", targetFieldAngle);
    }
    public void goalXInc(double inc){
        GOAL_Y+=inc;
    }
    public void setBotPosition(Pose2d pose){
        drive.localizer.setPose(pose);
    }

    public double getVelocityX() {
        return ((PinpointLocalizer) drive.localizer).getVelocityX();
    }

    public double getVelocityY() {
        return ((PinpointLocalizer) drive.localizer).getVelocityY();
    }

    public double angleToGoalWithVelocity(Telemetry telemetry) {
        Pose2d currentPose = getBotPose();
        goalTarget();
        PinpointLocalizer pinpoint = (PinpointLocalizer) drive.localizer;
        targetFieldAngle = pinpoint.getAngleToRadians(GOAL_X, GOAL_Y, currentPose, telemetry);
        targetRelativeAngle = AngleUnit.normalizeRadians(targetFieldAngle - currentPose.heading.log());
        return Math.toDegrees(targetRelativeAngle) % 360;
    }



}
