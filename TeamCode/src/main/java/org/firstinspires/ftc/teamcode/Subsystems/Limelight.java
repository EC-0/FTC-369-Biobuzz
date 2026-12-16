package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Formatter;
import java.util.List;
import java.util.Set;

public class Limelight {
    public Limelight3A limelighter;
    double targetHeight = 65.6, cameraHeight = 12.6718409449, cameraAngle = 45;
    double deltaHeight = targetHeight - cameraHeight;
    double pitchAngle;
    Integer bestId = null;
    Double lowestDistance = null;
    double bestTx = 0.0;

    private static final Set<Integer> PRIORITY_TAGS = Set.of(31, 32, 35, 36, 39, 40, 43, 44); //Priority tags list

    public Limelight(HardwareMap hardwareMap) {
        limelighter = hardwareMap.get(Limelight3A.class, "limelight");
        limelighter.pipelineSwitch(1);
        limelighter.setPollRateHz(100);
        limelighter.start();
    }
/*
    public void getClosest() {
        bestId = null;
        lowestDistance = null;
        bestTx = 0.0;

        LLResult result = limelighter.getLatestResult();
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> tagList = result.getFiducialResults();

            if (tagList != null && !tagList.isEmpty()) {


                for (LLResultTypes.FiducialResult tag : tagList) {

                    pitchAngle = cameraAngle + tag.getTargetYDegrees();
                    double dist = returnDistance(deltaHeight, pitchAngle);

                    if (tag.getFiducialId() == 43 || tag.getFiducialId() == 44 || tag.getFiducialId() == 39 || tag.getFiducialId() == 40 || tag.getFiducialId() == 31 || tag.getFiducialId() == 32 || tag.getFiducialId() == 35 || tag.getFiducialId() == 36) {

                            if (lowestDistance == null || dist < lowestDistance) {
                                bestId = tag.getFiducialId();
                                bestTx = tag.getTargetXDegrees();
                                lowestDistance = dist;
                            }
                    }
                    else {
                        if (lowestDistance == null) {
                            bestId = tag.getFiducialId();
                            lowestDistance = dist;
                            bestTx = tag.getTargetXDegrees();
                        } else if (dist < lowestDistance && dist < 120) {
                            bestId = tag.getFiducialId();
                            lowestDistance = dist;
                            bestTx = tag.getTargetXDegrees();
                        }
                    }
                }
            }
        }
    }
    */

    public void getClosest(){

        //Okay so these instance variables resets the frames previous data
        bestId = null;
        lowestDistance = null;
        bestTx = 0;
        boolean foundPriority = false; //Tracks if we've seen a priority tag
        //Validating camera results
        LLResult result = limelighter.getLatestResult();
        if(result == null || !result.isValid()){
            return;
        }
        List<LLResultTypes.FiducialResult> tagList = result.getFiducialResults();
        if(tagList == null || tagList.isEmpty()){
            return;
        }
        //Loops through every visible tag and calculates the distance
        for(LLResultTypes.FiducialResult tag : tagList){
            int id = tag.getFiducialId();
            double pitchAngle = cameraAngle + tag.getTargetYDegrees();
            double dist = returnDistance(deltaHeight, pitchAngle);
            //If a tag is at an awkward angle that causes division by 0, or produces a (-) distance, continue skips the tag.
            if(dist<=0 || Double.isNaN(dist) || Double.isInfinite(dist)){
                continue;
            }
            boolean isPriority = PRIORITY_TAGS.contains(id); //Checks if the tag is a middle priority tag
            if(isPriority) {
                if (!foundPriority || dist < lowestDistance) {
                    foundPriority = true;
                    bestId = id;
                    lowestDistance = dist;
                    bestTx = tag.getTargetXDegrees();
                }
            } else if(!foundPriority && dist<120){
                if(lowestDistance == null || dist < lowestDistance){
                    bestId = id;
                    lowestDistance = dist;
                    bestTx = tag.getTargetXDegrees();
                }
            }
        }
    }

    public Integer getTag() {
        return bestId;
    }

    public Double getDistance() {
        return lowestDistance;
    }

    public double getTx() {
        return bestTx;
    }

    public static double returnDistance(double dh, double angle) {
        return dh / Math.tan(Math.toRadians(angle));
    }

    public void switchPipeline(int pipeline) {
        limelighter.pipelineSwitch(pipeline);
    }



}
