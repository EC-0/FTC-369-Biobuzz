package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.util.Range;

public class MobileShoot {
    public final double fieldAimAngleRadians;
    public final double turretAngleRad;
    public final double requiredBallSpeed;
    public final double targetDistance;
    public final boolean isValid;
    public MobileShoot(double fieldAimAngleRadians, double turretAngleRad, double requiredBallSpeed, double targetDistance, boolean isValid){
        this.fieldAimAngleRadians = fieldAimAngleRadians;
        this.turretAngleRad = turretAngleRad;
        this.requiredBallSpeed = requiredBallSpeed;
        this.targetDistance = targetDistance;
        this.isValid = isValid;
    }
    public static MobileShoot calculate(double robotX, double robotY, double robotHeading, double velocityX, double velocityY, double goalX, double goalY, double baseShotSpeed){
        double dx = goalX - robotX;
        double dy = goalY - robotY;
        double distance = Math.hypot(dx, dy);
        double targetAngle = Math.atan2(dy, dx);
        double robotSpeed = Math.hypot(velocityX, velocityY);

        if(robotSpeed < 0.5){
            double turretAngle = normalizeAngle(targetAngle - robotHeading);
            return new MobileShoot(targetAngle, turretAngle, baseShotSpeed, distance, true);
        }

        double robotVelocityAngle = Math.atan2(velocityY, velocityX);
        double alpha = normalizeAngle(targetAngle - robotVelocityAngle);
        double velocityShooterSins = Math.pow(baseShotSpeed,2) + Math.pow(robotSpeed, 2) - (2.0 * baseShotSpeed * robotSpeed * Math.cos(alpha));

        if(velocityShooterSins <= 1e-6){
            return new MobileShoot(targetAngle, 0.0,0.0, distance, false);
        }
        double requiredShooterSpeed = Math.sqrt(velocityShooterSins);
        double sinDelta = (robotSpeed * Math.sin(alpha))/requiredShooterSpeed;
        if(Math.abs(sinDelta) > 1.0){
            return new MobileShoot(targetAngle, 0.0, requiredShooterSpeed, distance, false);
        }
        double delta = Math.asin(Range.clip(sinDelta, -1.0,1.0));

        double compensatedFieldAngle = normalizeAngle(targetAngle + delta);
        double compensatedTurretAngle = normalizeAngle(compensatedFieldAngle - robotHeading);

        return new MobileShoot(compensatedFieldAngle, compensatedTurretAngle, requiredShooterSpeed, distance, true);

    }

    public static double normalizeAngle(double angleRad) {
        while (angleRad > Math.PI) angleRad -= 2.0 * Math.PI;
        while (angleRad <= -Math.PI) angleRad += 2.0 * Math.PI;
        return angleRad;
    }






}


