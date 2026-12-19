package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Formatter;
import java.util.List;
import java.util.Set;

public class Limelight {
    public Limelight3A limelight;
    double tx = 0.0;
    double ty = 0.0;

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(1);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    public void getClosest(){

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            tx = result.getTx();
            ty = result.getTy();
        }
    }

    public boolean tagVisible() {
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    public double getTy() {
        return ty;
    }

    public double getTx() {
        return tx;
    }

    public void switchPipeline(int pipeline) {
        limelight.pipelineSwitch(pipeline);
    }
}
