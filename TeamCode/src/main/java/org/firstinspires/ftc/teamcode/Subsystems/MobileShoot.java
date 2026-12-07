package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.util.Range;

public class MobileShoot {
    public static final double SAFE_MIN_DEG = 20.0;
    public static final double SAFE_MAX_DEG = 340.0;

    public static double HORIZONTAL_BALL_SPEED_IN_PER_SEC = 140.0;

    public final double compensatedBotErrorDeg;
    public final double effectiveDistance;
    public final double actualDistance;
    public final boolean isValid;

    public MobileShoot(double compensatedBotErrorDeg, double effectiveDistance,
                       double actualDistance, boolean isValid) {
        this.compensatedBotErrorDeg = compensatedBotErrorDeg;
        this.effectiveDistance = effectiveDistance;
        this.actualDistance = actualDistance;
        this.isValid = isValid;
    }

    public static MobileShoot calculate(double robotX, double robotY, double robotHeadingRad,
                                        double velocityX, double velocityY,
                                        double goalX, double goalY) {
        double dx = goalX - robotX;
        double dy = goalY - robotY;
        double actualDist = Math.hypot(dx, dy);

        if (actualDist < 1e-6) {
            return new MobileShoot(180.0, 0.0, 0.0, false);
        }

        double flightTime = actualDist / HORIZONTAL_BALL_SPEED_IN_PER_SEC;
        double virtualGoalX = goalX - (velocityX * flightTime);
        double virtualGoalY = goalY - (velocityY * flightTime);

        double effectiveDist = Math.hypot(virtualGoalX - robotX, virtualGoalY - robotY);
        flightTime = effectiveDist / HORIZONTAL_BALL_SPEED_IN_PER_SEC;
        virtualGoalX = goalX - (velocityX * flightTime);
        virtualGoalY = goalY - (velocityY * flightTime);

        double virtualDx = virtualGoalX - robotX;
        double virtualDy = virtualGoalY - robotY;
        effectiveDist = Math.hypot(virtualDx, virtualDy);

        double compensatedFieldAngle = Math.atan2(virtualDy, virtualDx);
        double botErrorDeg = Math.toDegrees(normalizeAngle(compensatedFieldAngle - robotHeadingRad));
        if (botErrorDeg < 0.0) {
            botErrorDeg += 360.0;
        }

        double desiredTurretDeg = (360.0 - botErrorDeg) % 360.0;
        if (desiredTurretDeg < 0.0) desiredTurretDeg += 360.0;

        boolean isReachable = (desiredTurretDeg >= SAFE_MIN_DEG) && (desiredTurretDeg <= SAFE_MAX_DEG);
        double clampedTurretDeg = Range.clip(desiredTurretDeg, SAFE_MIN_DEG, SAFE_MAX_DEG);
        double safeBotErrorDeg = 360.0 - clampedTurretDeg;

        return new MobileShoot(safeBotErrorDeg, effectiveDist, actualDist, isReachable);
    }

    public static double normalizeAngle(double angleRad) {
        while (angleRad > Math.PI) angleRad -= 2.0 * Math.PI;
        while (angleRad <= -Math.PI) angleRad += 2.0 * Math.PI;
        return angleRad;
    }
}