package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;

public class LimelightClusterVision {

    private final Limelight3A limelight;
    private final int tagPipelineIndex;

    public LimelightClusterVision(HardwareMap hardwareMap, int tagPipelineIndex) {
        this.tagPipelineIndex =tagPipelineIndex;
        limelight = hardwareMap.get(Limelight3A .class,"limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(tagPipelineIndex);

}

    public void startVision() {
        limelight.start();
    }

    public void stopVision() {
        limelight.stop();
    }




}