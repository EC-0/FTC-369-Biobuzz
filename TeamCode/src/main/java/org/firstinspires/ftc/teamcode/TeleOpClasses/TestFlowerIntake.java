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
        flowerIntake = hardwareMap.get(Servo.class, "flower Intake");
    }

    @Override
    public void loop() {
        if(gamepad1.aWasPressed()){
            flowerIntake.setPosition(flowerIntakeIncrementPosition());
        }
        if (gamepad1.bWasPressed()) {
            flowerIntake.setPosition(flowerIntakeDecrementPosition());
        }
    }

    public double flowerIntakeIncrementPosition(){
        flowerIntakePosition += 0.1;
        return flowerIntakePosition;
    }

    public double flowerIntakeDecrementPosition(){
        flowerIntakePosition -= 0.1;
        return flowerIntakePosition;
    }

}
