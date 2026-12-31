package org.firstinspires.ftc.team2844.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.vcs.valleylib.ftc.hardware.FtcSubsystem;

import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844global.BotMath;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;

import java.util.ArrayList;
import java.util.concurrent.TimeUnit;

//TODO Track whether the hive is up, down, or moving
//TODO Distinguish blocked versus down, maybe
public class LimelightSubsystem extends FtcSubsystem {
    private final Limelight3A limelight;
    private LLResult latestResult = null;
    private int pipeline;
    private ArrayList<Double> rawRoll = new ArrayList<>(5);
    private ArrayList<Double> rawPitch = new ArrayList<>(5);
    private ArrayList<Double> medianRoll = new ArrayList<>(5);
    private ArrayList<Double> medianPitch = new ArrayList<>(5);

    private ElapsedTime tippingTime = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    private ElapsedTime timeSinceValid = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    private double lastTimestamp = -1.0;
    private boolean lastStationary = MatchInfo.stationary;
    public LimelightSubsystem(HardwareMap hardwareMap) {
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

    public boolean newFrame(){
        if(latestResult != null) {
            double timestamp = latestResult.getTimestamp();
            boolean temp = latestResult.getTimestamp() != lastTimestamp;
            lastTimestamp = timestamp;
            return temp;
        }
        return false;
    }

    public double rawPitch(){
        if(valid()){
            ArrayList<Double> pitches = new ArrayList<>();
            for(LLResultTypes.FiducialResult tag: latestResult.getFiducialResults()){
                pitches.add(BotMath.normalizeDegrees(tag.getTargetPoseRobotSpace().getOrientation().getPitch() - Constants.PITCH_BASE));
            }
            return BotMath.getAverage(pitches);
        }
        return GlobalConstants.NO_LL;
    }

    public double rawRoll(){
        if(valid()){
            ArrayList<Double> rolls = new ArrayList<>();
            for(LLResultTypes.FiducialResult tag: latestResult.getFiducialResults()){
                rolls.add(BotMath.normalizeDegrees(tag.getTargetPoseRobotSpace().getOrientation().getRoll() - Constants.ROLL_BASE));
            }
            return BotMath.getAverage(rolls);
        }
        return GlobalConstants.NO_LL;
    }

    /** EXPECT A SHORT DELAY FROM AFTER SEEING THE TAG (getTimeSinceValid() > ~30). Returns a filtered version of the pitch from the Limelight. A high enough value means the hive is not in the fully upright position. I.E. tipping*/
    public double filteredPitch(){
        return (medianPitch.size() == Constants.MAX_MEDIAN_INDEX)
                ? BotMath.getAverage(medianPitch)
                : GlobalConstants.NO_LL;
    }
    /** EXPECT A SHORT DELAY FROM AFTER SEEING THE TAG (getTimeSinceValid() > ~30). Returns a filtered version of the roll from the Limelight. A high enough value means the hive is not in the fully upright position. I.E. tipping*/
    public double filteredRoll(){
        return (medianRoll.size() == Constants.MAX_MEDIAN_INDEX)
                ? BotMath.getAverage(medianRoll)
                : GlobalConstants.NO_LL;
    }

    public boolean valid(){
        return limelight != null
                && latestResult != null
                && latestResult.isValid()
                && !latestResult.getFiducialResults().isEmpty()
                && latestResult.getStaleness() < 200;
    }

    private static void addWithMax(ArrayList<Double> list, double addition, int max){
        list.add(0, addition);
        while(list.size() > max) list.remove(list.size()-1);
    }

    private static void addValidWithMax(ArrayList<Double> list, double addition, int max){
        if(addition != GlobalConstants.NO_LL){
            addWithMax(list, addition, max);
        }
    }

    private void clearArrays(){
        rawPitch.clear();
        rawRoll.clear();
        medianPitch.clear();
        medianRoll.clear();
    }

    public void tippingTimer(){
        if(MatchInfo.stationary){
            tippingTime.reset();
        }

        if(tippingTime.time(TimeUnit.MILLISECONDS) > 5000){
            MatchInfo.stationary = true;
        }
    }

    /**Returns the time since the limelight has gotten a valid result from a tag in milliseconds*/
    public double getTimeSinceValid(){
        return timeSinceValid.time(TimeUnit.MILLISECONDS);
    }

    @Override
    public void periodic() {
        if(limelight != null) {
            if (getPipeline() != MatchInfo.target) {
                setPipeline(MatchInfo.target);
                clearArrays();
                //?new side, the old answer is about the other side of the hive
                MatchInfo.activeSide = GlobalConstants.NO_TARGET;
            }
            latestResult = limelight.getLatestResult();
            if(valid()){
                timeSinceValid.reset();
            }

            //When there is a new frame and the apriltag is currently valid,
            // get the median of the raw values to get rid of outliers,
            // then average those results to get a steady number.
            // If it has been a while since the tags have been seen, then the data is useless.
            if(valid() && newFrame()){
                //?Add the latest results
                addValidWithMax(rawPitch, rawPitch(), Constants.MAX_RAW_INDEX);
                addValidWithMax(rawRoll, rawRoll(), Constants.MAX_RAW_INDEX);


                //?add the medians to the arraylist
                if(rawPitch.size() == Constants.MAX_RAW_INDEX){
                    addWithMax(medianPitch,BotMath.getMedian(rawPitch), Constants.MAX_MEDIAN_INDEX);
                }
                if(rawRoll.size() == Constants.MAX_RAW_INDEX){
                    addWithMax(medianRoll,BotMath.getMedian(rawRoll), Constants.MAX_MEDIAN_INDEX);
                }

            } else if(timeSinceValid.time(TimeUnit.MILLISECONDS) > 500){
                //?Clear everything if it hasn't seen the hive in a while
                clearArrays();
                MatchInfo.activeSide = GlobalConstants.NO_TARGET;
            }

            tippingTimer();
            if(valid() && medianPitch.size() == Constants.MAX_MEDIAN_INDEX && medianRoll.size() == Constants.MAX_MEDIAN_INDEX){
                //comparing the most recent pitches and rolls to the oldest stored values
                //If they have changed significantly, then you know it is tipping, otherwise, it probably is stationary
                MatchInfo.stationary =
                        !(Math.abs(BotMath.normalizeDegrees(medianPitch.get(0) - medianPitch.get(medianPitch.size() - 1)))
                        + Math.abs(BotMath.normalizeDegrees(medianRoll.get(0)  - medianRoll.get(medianRoll.size() - 1))) > Constants.TIP_THRESHOLD);

                //?Active hive side for the hot zones: the tag of the side we are aiming at (MatchInfo.side) is
                //? in view and the hive has settled, so that side is the tipped up one. While it is tipping, keep the last answer.
                //TODO The Limelight can't tell which end is up on its own yet ("no directions"), it only confirms MatchInfo.side.
                //TODO  Once it can, set activeSide from that instead
                if(MatchInfo.stationary){
                    MatchInfo.activeSide = MatchInfo.side;
                }
            }


            //!Set the estimated side in the auto routine, after shooting, not in here.
        }
    }
}
