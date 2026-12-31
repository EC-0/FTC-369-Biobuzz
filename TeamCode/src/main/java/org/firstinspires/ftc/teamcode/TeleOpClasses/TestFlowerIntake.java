package org.firstinspires.ftc.teamcode.TeleOpClasses;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Subsystems.FlowerIntake;

@TeleOp(name = "Test Flower Intake", group = "Test")
public class TestFlowerIntake extends OpMode {
    Servo flowerIntake;
    double flowerIntakePosition = 0;
    @Override
    public void init() {
        flowerIntake = hardwareMap.get(Servo.class, "flowerIntake");
    }

    @Override
    public void loop() {
        if(gamepad1.aWasPressed()){
            flowerIntake.setPosition(incrementFlowerIntake());
        }
        if (gamepad1.bWasPressed()) {
            flowerIntake.setPosition(decrementFlowerIntake());
        }

        telemetry.addData("current servo position", flowerIntake.getPosition());
        telemetry.update();
    }

    public double incrementFlowerIntake(){
        flowerIntakePosition += 0.5;
        return flowerIntakePosition;
    }

    public double decrementFlowerIntake(){
        flowerIntakePosition -= 0.5;
        return flowerIntakePosition;
    }
    public double getFlowerIntakePosition(){
        return flowerIntakePosition;
    }


}
