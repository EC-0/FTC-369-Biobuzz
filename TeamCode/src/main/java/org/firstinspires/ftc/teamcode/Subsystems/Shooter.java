package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter{
    DcMotorEx fly1;
    private double flyPower = 0;
    private boolean useRegression = true;
    private double targetVelocity = 0;
    private long lastLoopTimeNs = 0;
    private double lastError;
    private double integral = 0.0;
    public double integralMax = 2000.0;

    private double kV = 0.0; // main feedforward for velocity
    private double kS = 0.0; //feedforward just for static friction
    private double kP = 0.005; //proportional
    private final double kI = 0.0004; //integral
    private double kD = 0.000012; //derivative
    private double verticalTranslation;


    public Shooter(HardwareMap hardwareMap){
        fly1 = hardwareMap.get(DcMotorEx.class, "fly1");
        fly1.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void setShooterMode() {
        useRegression = !useRegression;
    }
    public void setShooterPower(double distance) {
        if (useRegression) {
            regression(distance);
        } else {
            setPIDTarget(flyPower);
            fly1.setPower(shooterPID(fly1.getVelocity()));
            // fly2.setVelocity(flyPower);
        }
    }
    public void setVelocity(double velocity){
        fly1.setPower(velocity);
    }
    public void setVelocityAgain(double vel){
        fly1.setVelocity(vel);
    }
    public void setShooterPower(double distance, double increment) {
        if (useRegression) {
            regression(distance);
        } else {
            flyPower += increment;
            setPIDTarget(flyPower);
            fly1.setPower(shooterPID(fly1.getVelocity()));
            // fly2.setVelocity(flyPower);
        }
    }
    public void regression(double distanceToHive) {
        //double targetVelocity = 10.31616 * distanceToHive + 945.07026;
        //targetVelocity = 3.36048 * distanceToHive + 1300.87065 + verticalTranslation;
        targetVelocity = 3.36048 * distanceToHive + 1325.87065 + verticalTranslation;
        //targetVelocity = 3.56156 * distanceToHive + 1346.45309 + verticalTranslation;
        setPIDTarget(targetVelocity);
        fly1.setPower(shooterPID(fly1.getVelocity()));
        // fly2.setVelocity(pid.calculate(fly2.getVelocity()));
    }
    public void setPIDTarget(double targetVelocity){
        this.targetVelocity = targetVelocity;
    }

    public double shooterPID(double currentVelocity){
        long nowNs = System.nanoTime();
        double dt = (nowNs - lastLoopTimeNs) / 1e9;
        lastLoopTimeNs = nowNs;
        dt = Math.max(dt, 1e-6);
        double error = targetVelocity - currentVelocity;

        integral += error * dt;
        integral = clamp(integral, -integralMax, integralMax);

        double errorDerivative = (error - lastError) / dt;
        lastError = error;

        double feedforward = (kV * targetVelocity) + (kS * Math.signum(targetVelocity));
        double proportional = kP * error;
        double derivative = kD * errorDerivative;

        return clamp(feedforward + proportional + kI * integral +  derivative, -1, 1);
    }
    private static double clamp(double value, double min, double max) {
        if (value < min) {
            return min;
        }
        else if (value > max) {
            return max;
        }
        return value;
    }

    public void setCoefficients(double kp, double ki, double kd, double ks, double kv){
        this.kP = kp;
        this.kD = kd;
        this.kS = ks;
        this.kV = kv;
    }
    public double getFlyPower() {
        return flyPower;
    }

    public void setVerticalTranslation(double increment){
        verticalTranslation+=increment;
    }

    public double getShooterVelocity(){
        return fly1.getVelocity();
    }

    public String getShooterMode(){
        return useRegression ? "Auto" : "Manual";
    }
}
