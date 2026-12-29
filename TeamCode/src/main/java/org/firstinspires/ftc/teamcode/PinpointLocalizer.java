package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Objects;

@Config
public final class PinpointLocalizer implements Localizer {
    public static class Params {
        public double parYTicks = -3435.3646942450127; // y position of the parallel encoder (in tick units)
        //-3428.0676367219207 new value
        public double perpXTicks = 462.66415902607383; // x position of the perpendicular encoder (in tick units)
        //498.5326254163035
    }

    public static Params PARAMS = new Params();

    public final GoBildaPinpointDriver driver;
    public final GoBildaPinpointDriver.EncoderDirection initialParDirection, initialPerpDirection;

    private Pose2d txWorldPinpoint;
    private Pose2d txPinpointRobot = new Pose2d(0, 0, 0);

    public PinpointLocalizer(HardwareMap hardwareMap, double inPerTick, Pose2d initialPose) {
        // TODO: make sure your config has a Pinpoint device with this name
        //   see https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        driver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        double mmPerTick = inPerTick * 25.4;
        driver.setEncoderResolution(1 / mmPerTick, DistanceUnit.MM);
        driver.setYawScalar(1.0006);

        //Drivetrain offsets according to the mecanum driving tuning
//        driver.setOffsets(mmPerTick * PARAMS.parYTicks, mmPerTick * PARAMS.perpXTicks, DistanceUnit.MM);
        //Drivetrain offsets according to onshape
        driver.setOffsets(156, 12, DistanceUnit.MM);

        // TODO: reverse encoder directions if needed
        initialParDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
        initialPerpDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;

        driver.setEncoderDirections(initialParDirection, initialPerpDirection);

        driver.resetPosAndIMU();

        txWorldPinpoint = initialPose;
    }

    @Override
    public void setPose(Pose2d pose) {
        txWorldPinpoint = pose.times(txPinpointRobot.inverse());
    }

    @Override
    public Pose2d getPose() {
        return txWorldPinpoint.times(txPinpointRobot);
    }

    @Override
    public PoseVelocity2d update() {
        driver.update();
        if (Objects.requireNonNull(driver.getDeviceStatus()) == GoBildaPinpointDriver.DeviceStatus.READY) {
            txPinpointRobot = new Pose2d(driver.getPosX(DistanceUnit.INCH), driver.getPosY(DistanceUnit.INCH), driver.getHeading(UnnormalizedAngleUnit.RADIANS));
            Vector2d worldVelocity = new Vector2d(driver.getVelX(DistanceUnit.INCH), driver.getVelY(DistanceUnit.INCH));
            Vector2d robotVelocity = Rotation2d.fromDouble(-txPinpointRobot.heading.log()).times(worldVelocity);

            return new PoseVelocity2d(robotVelocity, driver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
        }
        return new PoseVelocity2d(new Vector2d(0, 0), 0);
    }

    public double getX() {
        return driver.getPosition().getX(DistanceUnit.INCH);
    }

    public double getY() {
        return driver.getPosition().getY(DistanceUnit.INCH);
    }
    /*
    100 is the reference velocity (the assumed speed the ball is traveling towards the target, measured in inches per second.
    We would need to find the rpm and convert it into inches, for the vector calculations
    1.1 is the multiplier applied to the robots velocity, for example if the robot is moving at a speed of 10inch/sec in the x direction
    1.1 * 10 = 11, the calculation substracts that 11 from the robots direction calculation to compensate for the robots movement

    Remember the 100 represents the ball speed in inches per second in the air
    We can estimate it by measuirng how long the ball takes to travel a known distance
    Ball speed = Distance/Time

    For examplem if the ball travels 120 inches in 1.2 seconds : 120/1.2 = 100in/s. That gives us the initial value for the code.

    Tuning 1.1 :
    This is the multipler applied to the robot velocity, we can tune it experimentally. We can start with 1.1, shoot while the robot is stationary to establish a baseline.
    Shoot while moving at a consistent speed. Observe whether the shots consistently land ahead of or behind the target. Adjust the multipler speed accordingly.

    Robot moving to the right : Increasing 1.1 makes the calculated aim compensate farther to the left.
    Robot moving left : Increasing 1.1 makes th calcualed aim compensate farhter to the right
    Decreasing 1.1 does the opposite it reduces the compensation

    If the compensation is consistently too strong decrease 1.1, if the compensation is consistently too weak increase 1.1
    */

    public double getAngleToRadians(double targetX, double targetY, Pose2d currentPose, Telemetry telemetry){
        final double PROJECTILE_SPEED = 243.3;
        double rx = targetX - currentPose.position.x;
        double ry = targetY - currentPose.position.y;

        double vx = getVelocityX();
        double vy = getVelocityY();

        double distanceSquared = Math.pow(rx,2) + Math.pow(ry,2);
        if(distanceSquared < 1e-8){
            return 0;
        }
        double a = Math.pow(vx,2) + Math.pow(vy,2) - Math.pow(PROJECTILE_SPEED,2);
        double b = -2 * (rx*vx + ry * vy);
        double c = distanceSquared;
        double flightTime = Double.POSITIVE_INFINITY;
        if(Math.abs(a)<1e-9){
            if(Math.abs(b)>1e-9){
                double t = -c/b;
                if(t>0){
                    flightTime = t;
                }
            }
        } else {
            double discriminant = Math.pow(b,2) - 4.0 * a * c;
            if(discriminant >= 0){
                double sqrtD = Math.sqrt(discriminant);
                double t1 = (-b + sqrtD) / (2.0 * a);
                double t2 = (-b - sqrtD) / (2.0 * a);
                if(t1 > 0){
                    flightTime = t1;
                }
                if(t2 > 0 && t2 < flightTime){
                    flightTime = t2;
                }
            }
        }
        if(!Double.isFinite(flightTime)){
            telemetry.addData("Intercept valid", false);
            return Math.atan2(ry, rx);
        }
        double launchX = rx/flightTime - vx;
        double launchY = ry/flightTime - vy;
        double angle = Math.atan2(launchY, launchX);

        telemetry.addData("Intercept valid", true);
        telemetry.addData("Flight time", flightTime);
        telemetry.addData("Projectile speed", PROJECTILE_SPEED);
        telemetry.addData("Robot VX", vx);
        telemetry.addData("Robot VY", vy);
        telemetry.addData("Launch X", launchX);
        telemetry.addData("Launch Y", launchY);
        telemetry.addData("Intercept Angle", Math.toDegrees(angle));
        return angle;
    }
    /*
    public double getAngleToRadians(double targetX, double targetY, Pose2d currentPose, Telemetry telemetry) {
        double dx = targetX - currentPose.position.x;
        double dy = targetY - currentPose.position.y;
        double distance = Math.hypot(dx, dy);
        if (distance < 0.0001) {
            return 0;
        }
        double vxField = getVelocityX();
        double vyField = getVelocityY();
        double ux = dx / distance;
        double uy = dy / distance;
        double compensatedX = ux * 243.3 - 1.1 * vxField;
        double compensatedY = uy * 243.3 - 1.1 * vyField;
        telemetry.addData("Pinpoint VX", vxField);
        telemetry.addData("Pinpoint VY", vyField);
        telemetry.addData("Robot Speed", Math.hypot(vxField, vyField));
        telemetry.addData("Compensated X", compensatedX);
        telemetry.addData("Compensated Y", compensatedY);

        return Math.atan2(compensatedY, compensatedX);
    }
    */

    public double getVelocityX(){
        return driver.getVelX(DistanceUnit.INCH);
    }
    public double getVelocityY(){
        return driver.getVelY(DistanceUnit.INCH);
    }
}