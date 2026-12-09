package org.firstinspires.ftc.team2844simple.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.vcs.valleylib.ftc.hardware.FtcSubsystem;

import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.vision.Ball;
import org.firstinspires.ftc.team2844global.vision.Camera;
import org.firstinspires.ftc.team2844global.vision.CameraBuilder;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import java.util.stream.Collectors;

public class DetectionSubsystem extends FtcSubsystem {

    /**How far a ball can move between two camera frames and still count as the same ball, in inches.
     * Too small loses fast balls, too big mixes up balls that are close together.*/
    private final double MAX_MATCH_DISTANCE = 5.0; //TODO tune
    private final int MEDIAN_CAPACITY = 5;
    private final CameraBuilder frontBuilder, commonBuilder;
    public final Camera frontCamera;
    List<Ball> allBalls;
    List<List<Ball>> cachedAveBalls = new ArrayList<>();
    List<List<Ball>> cachedBalls = new ArrayList<>();
    HashMap<Integer, List<Pose>> mappedBalls;
    Supplier<Pose> currentPose = ()->new Pose(0,0,0);
    int maxCache = 0;
    int newFrameCount = 0;
    boolean cacheOn = false;

    public DetectionSubsystem(HardwareMap hardwareMap, boolean testing){
        super(hardwareMap);
        commonBuilder = new CameraBuilder("")
                .resolution(640,360)
                .tilt(15.0)
                .fov(42.4, 69.2);

        frontBuilder = commonBuilder.copy()
                .name("frontCamera")
                .heightOnRobot(7.5)
                .offset(7.0, 0.25)
                .direction(0.0)
                .testing(testing);

        frontCamera = frontBuilder.build(hardwareMap);

        allBalls = new ArrayList<>();
    }

    public DetectionSubsystem(HardwareMap hardwareMap){
        this(hardwareMap, false);
    }

    public void startCamera(){
        frontCamera.resumeCamera();
    }

    public void stopCamera(){
        frontCamera.stopCamera();
    }

    public boolean active(){
        return frontCamera.isAlive();
    }

    /**One possible match between an old ball and a new ball, used by setTrackIDs.*/
    private static class TrackMatch {
        final int oldIndex;
        final int newIndex;
        final double distance;

        TrackMatch(int oldIndex, int newIndex, double distance){
            this.oldIndex = oldIndex;
            this.newIndex = newIndex;
            this.distance = distance;
        }
    }

    /**Gives each new ball (newBall) the track ID of the old ball (oldBall) it matches.
     * Only balls of the same color closer than MAX_MATCH_DISTANCE can match. The closest pairs
     * go first, and each old ball and each new ball can only be used once
     * New balls with no match keep their own ID.*/
    public void setTrackIDs(List<Ball> newBall, List<Ball> oldBall){
        //every possible match
        List<TrackMatch> matches = new ArrayList<>();
        for (int k = 0; k < oldBall.size(); k++) {
            for (int j = 0; j < newBall.size(); j++) {
                double distance = oldBall.get(k).distance(newBall.get(j));
                if (distance < MAX_MATCH_DISTANCE/*(newBall.get(j).distance(currentPose)/(MAX_SIGHT_DISTANCE/2.0))*/ && oldBall.get(k).getColorID() == newBall.get(j).getColorID()) {
                    matches.add(new TrackMatch(k, j, distance));
                }
            }
        }

        //closest first
        matches.sort(Comparator.comparingDouble(m -> m.distance));

        boolean[] oldUsed = new boolean[oldBall.size()];
        boolean[] newUsed = new boolean[newBall.size()];
        for (TrackMatch m : matches) {
            if (!oldUsed[m.oldIndex] && !newUsed[m.newIndex]) {
                newBall.get(m.newIndex).setTrackID(oldBall.get(m.oldIndex).getTrackID());
                oldUsed[m.oldIndex] = true;
                newUsed[m.newIndex] = true;
            }
        }
    }
    public void filterForTracks(List<Ball> balls){
        Set<Integer> seenIds = new HashSet<>();

        // Removes any object whose 'id' has already been added to the set
        balls.removeIf(obj -> !seenIds.add(obj.getTrackID()));
    }

    /**This sets the balls in the modified list with a newPose (and the blob it came from) based on the ball in the modifier list with a matching trackID.*/
    public void setPoseWithTrack(List<Ball> modified, List<Ball> modifier){
        for (int i = 0; i < modified.size(); i++){
            for (int h = 0; h < modifier.size(); h++){
                if(modified.get(i).getTrackID() == modifier.get(h).getTrackID()){
                    modified.get(i).setPose(modifier.get(h).getPose());
                    modified.get(i).setBlob(modifier.get(h).getBlob());
                }
            }
        }
    }

    public List<Ball> getTrackedBalls(int alliance, Pose currentPose){
        List<Ball> balls = new ArrayList<>();
        if(frontCamera.isAlive()){
            balls.addAll(frontCamera.getAllBalls(currentPose, alliance));
        }

        List<Ball> currentTracked = track(balls);
        return sortClosest(currentPose, currentTracked);
    }

    /** MUST TOGGLE THE CACHE OTHERWISE IT WILL RETURN NULL*/
    public List<Ball> getVisibleBalls(){
        if(maxCache == 0){
            return null;
        }

        //TODO finish
        return null;
    }

    /**Set CacheSize to zero to turn off cache, a larger cache will give more accurate data,
     *  but take more processing power/time.
     *  Give the camera a little time after activating the cache to get the results*/
    public void turnOnCache(int cacheSize, Supplier<Pose> drivePose){
        currentPose = drivePose;
        maxCache = cacheSize;
        cacheOn = maxCache != 0;
        cachedBalls = new ArrayList<>(MEDIAN_CAPACITY);
        cachedAveBalls = new ArrayList<>(maxCache);
    }

    private List<Ball> track(List<Ball> balls){
        //find the matching balls
        setTrackIDs(balls, allBalls);
        //update all the old balls
        setPoseWithTrack(allBalls, balls);
        //add all the new balls
        allBalls.addAll(balls.stream()
                .filter(c -> allBalls.stream().noneMatch(p -> p.getTrackID() == c.getTrackID()))
                .collect(Collectors.toList()));

        //return a list of all the balls that are currently visible, while keeping all of them in allBalls
        List<Ball> returnList = List.copyOf(allBalls);
        returnList = returnList.stream()
                .filter(p -> balls.stream().anyMatch(c -> p.getTrackID() == c.getTrackID()))
                .collect(Collectors.toList());
        return returnList;
    }


    public List<Ball> sortClosest(Pose currentPose, List<Ball> balls){
        balls.sort(Comparator.comparingDouble(b->currentPose.distance(b.getPose())));
        return balls;
    }

    @Override
    public void periodic() {
        //remove stale balls
        allBalls.removeIf(b -> b.getSinceSeen() > 2000);
        frontCamera.periodic();

        /*if(cacheOn && frontCamera.isNewBlobs()){

            mapWithIds(mappedBalls, getTrackedBalls(MatchInfo.alliance, currentPose.get()));

            mappedBalls.forEach(k -> {
                if(mappedBalls.get(k).size() > 5) {
                    mappedBalls.get(k).removeIf();
                }
            });
            newFrameCount++;
        }

        if(newFrameCount > MEDIAN_CAPACITY){
            newFrameCount = 1;
        }

        HashMap<Integer, Pose> cachedMedianBalls;
        if(newFrameCount == MEDIAN_CAPACITY){
           //TODO implement
            //cachedMedianBalls = getMedianBalls(cachedBalls);
        }
         */
    }

    public void mapWithIds(HashMap<Integer, List<Pose>> hash, List<Ball> cache){
        cache.forEach(b -> hash.computeIfAbsent(b.getTrackID(), p->new ArrayList<>()).add(b.getPose()));
    }

    /* =====================================================================================
     * PHYSICS (turned off): end pose prediction. The HuskyLens is not accurate enough to measure a ball's speed.
     * To turn it back on, uncomment this and follow the steps at the bottom of Ball.java.
     * ===================================================================================== */

    //public List<Pose> getEndPoses(Pose currentPose){
    //    List<Pose> endPoses = new ArrayList<>();
    //    //get ball poses
    //    //track which ones are which and set their new poses
    //    //get the predicted end poses
    //    ElapsedTime timer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    //    while (timer.time(TimeUnit.MILLISECONDS) < 500){
    //        getVisibleBalls(MatchInfo.alliance, currentPose);
    //    }
    //    //predict all the end poses and return
    //    endPoses = getPredictedList(allBalls);
    //
    //    return endPoses;
    //}
    //
    //public List<Pose> getPredictedList(List<Ball> balls){
    //    List<Pose> poses = new ArrayList<>();
    //    for (int i = 0; i < balls.size(); i++){
    //        Pose endPose = balls.get(i).predictEndPose();
    //        //null means it bounces off a corner and can't be predicted. A later snapshot will see it once it stops.
    //        if(endPose != null){
    //            poses.add(endPose);
    //        }
    //    }
    //    return poses;
    //}
    //
    ////old line in setPoseWithTrack, which also measured the velocity:
    //modified.get(i).updatePose(modifier.get(h), modifier.get(h).distance(currentPose)/(MAX_SIGHT_DISTANCE/2.0));
}
