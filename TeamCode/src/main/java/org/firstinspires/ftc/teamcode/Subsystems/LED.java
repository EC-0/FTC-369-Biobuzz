package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class LED {
    Servo LED;
    public LED (HardwareMap hardwareMap){
        LED = hardwareMap.get(Servo.class, "led");
    }
    public void setColor(double color){
        LED.setPosition(color);
    }
}
