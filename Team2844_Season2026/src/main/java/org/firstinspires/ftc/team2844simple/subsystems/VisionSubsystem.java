package org.firstinspires.ftc.team2844simple.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.vcs.valleylib.ftc.hardware.FtcSubsystem;

import org.firstinspires.ftc.team2844simple.helpers.Constants;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;

public class VisionSubsystem extends FtcSubsystem {
    private final Limelight3A limelight;
    private LLResult latestResult;
    private int pipeline;
    public VisionSubsystem(HardwareMap hardwareMap) {
        super(hardwareMap);
        Limelight3A found = null;
        try {
            found = hardwareMap.get(Limelight3A.class, Constants.CHLL);
        } catch (IllegalArgumentException e) {
            //no Limelight in the robot configuration, so everything returns NO_LL instead of crashing
        }
        limelight = found;
        if(limelight != null){
            limelight.start();
            latestResult = limelight.getLatestResult();
        }
    }

    /**True if a Limelight is in the robot configuration. It doesn't prove it is plugged in, valid() covers that.*/
    public boolean isConnected(){
        return limelight != null;
    }

    public void setPipeline(int pipeline){
        this.pipeline = pipeline;
        if(limelight != null){
            limelight.pipelineSwitch(pipeline);
        }
    }

    public int getPipeline(){
        return pipeline;
    }

    public double getDistance(){
        double dis = (valid())
                ? latestResult.getBotposeAvgDist()*GlobalConstants.METERS_TO_INCHES //valid result returns avg distance(doesn't use megatags)
                : GlobalConstants.NO_LL; //null returns -999 to avoid runtime errors

        return (dis != 0.0)
                ? dis
                : GlobalConstants.NO_LL;
    }

    public double getTx(){
        double tx = (valid())
                ? latestResult.getTx()
                : GlobalConstants.NO_LL; //null returns -999 to avoid runtime errors
        return (tx != 0.0)
                ? tx
                : GlobalConstants.NO_LL;
    }

    public boolean valid(){
        return limelight != null
                && latestResult != null
                && latestResult.isValid()
                && !latestResult.getFiducialResults().isEmpty()
                && latestResult.getStaleness() < 200;
    }

    @Override
    public void periodic() {
        if(getPipeline() != MatchInfo.target){
            setPipeline(MatchInfo.target);
        }
        latestResult = (limelight != null) ? limelight.getLatestResult() : null;
    }
}
