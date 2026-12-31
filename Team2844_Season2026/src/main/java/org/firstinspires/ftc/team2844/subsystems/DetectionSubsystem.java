package org.firstinspires.ftc.team2844.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.vcs.valleylib.ftc.hardware.FtcSubsystem;

import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.collision.CollisionCircle;
import org.firstinspires.ftc.team2844global.vision.Ball;
import org.firstinspires.ftc.team2844global.vision.Camera;
import org.firstinspires.ftc.team2844global.vision.CameraBuilder;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import java.util.stream.Collectors;

//TODO Investigate flower problems (sees pollen in flower)
public class DetectionSubsystem extends FtcSubsystem {

    /**How far a ball can move between two camera frames and still count as the same ball, in inches.
     * Too small loses fast balls, too big mixes up balls that are close together.*/
    private final double MAX_MATCH_DISTANCE = 5.0; //TODO tune
    private final CameraBuilder frontBuilder, rightBuilder, leftBuilder, commonBuilder;
    private final Camera frontCamera, rightCamera, leftCamera;
    List<Ball> allBalls;

    public DetectionSubsystem(HardwareMap hardwareMap, boolean testing){
        super(hardwareMap);
        // Mount numbers measured from the robot CAD (lens position and lens axis of each C920),
        // in inches from the robot centre (centre of the body, flower ramp up); height is from the floor.
        commonBuilder = new CameraBuilder("")
                .resolution(640,360)
                .fov(42.4, 69.2);

        frontBuilder = commonBuilder.copy()
                .name("frontCamera")
                .tilt(15.0)
                .heightOnRobot(7.61)
                .offset(6.47, 0.0)
                .direction(0.0)
                .testing(testing);

        rightBuilder = commonBuilder.copy()
                .name("rightCamera")
                .tilt(18.9)
                .heightOnRobot(9.45)
                .offset(5.23, 5.60)
                .direction(-90.0);

        leftBuilder = commonBuilder.copy()
                .name("leftCamera")
                .tilt(18.9)
                .heightOnRobot(9.46)
                .offset(5.29, -5.59)
                .direction(90.0);

        frontCamera = frontBuilder.build(hardwareMap);
        rightCamera = rightBuilder.build(hardwareMap);
        leftCamera = leftBuilder.build(hardwareMap);

        allBalls = new ArrayList<>();
    }

    public DetectionSubsystem(HardwareMap hardwareMap){
        this(hardwareMap, false);
    }

    public void startCamera(Camera camera, int maxCache, Supplier<Pose> drivePose){
        camera.turnOnCache(maxCache, drivePose);
        camera.resumeCamera();
    }

    public void startCamera(int maxCache, Supplier<Pose> drivePose){
        startCamera(frontCamera, maxCache, drivePose);
    }

    public void startCamera(Supplier<Pose> drivePose){
        startCamera(10, drivePose);
    }

    public void resumeCamera(Camera camera){
        camera.resumeCamera();
    }

    public void stopCamera(Camera camera){
        camera.stopCamera();
    }

    public boolean active(Camera camera){
        return camera.isAlive();
    }

    public List<Ball> getFilteredBalls(Camera camera){
        return camera.getFilteredBalls();
    }

    /**Returns the filtered balls from all active cameras, MUST TURN ON THE CACHE BEFORE USING. An empty array will be returned if no balls are alive*/
    public List<Ball> getAllFilteredBalls(Pose currentPose){
        List<Ball> balls = new ArrayList<>();
        if(frontCamera.isAlive()){
            balls.addAll(frontCamera.getFilteredBalls());
        }
        if(rightCamera.isAlive()){
            balls.addAll(rightCamera.getFilteredBalls());
        }
        if(leftCamera.isAlive()){
            balls.addAll(leftCamera.getFilteredBalls());
        }

        List<Ball> currentTracked = track(balls, currentPose);
        return sortClosest(currentPose, currentTracked);
    }

    public void startAllCameras(int maxCache, Supplier<Pose> drivePose){
        startCamera(getFrontCamera(), maxCache, drivePose);
        startCamera(getRightCamera(), maxCache, drivePose);
        startCamera(getLeftCamera(), maxCache, drivePose);
    }

    public void stopCameras(){
        frontCamera.stopCamera();
        rightCamera.stopCamera();
        leftCamera.stopCamera();
    }

    public void startFrontCamera(){
        frontCamera.resumeCamera();
    }

    public void stopFrontCamera(){
        frontCamera.stopCamera();
    }

    public void startSideCameras(){
        rightCamera.resumeCamera();
        leftCamera.resumeCamera();
    }

    public void stopSideCameras(){
        rightCamera.stopCamera();
        leftCamera.stopCamera();
    }

    public boolean allActive(){
        return frontCamera.isAlive()
                && rightCamera.isAlive()
                && leftCamera.isAlive();
    }

    public Camera getFrontCamera(){
        return frontCamera;
    }

    public Camera getRightCamera(){
        return rightCamera;
    }

    public Camera getLeftCamera(){
        return leftCamera;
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
    public void setTrackIDs(List<Ball> newBall, List<Ball> oldBall, Pose currentPose){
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

    /**This sets the balls in the modified list with a newPose based on the ball in the modifier list with a matching trackID.*/
    public void setPoseWithTrack(List<Ball> modified, List<Ball> modifier, Pose currentPose){
        for (int i = 0; i < modified.size(); i++){
            for (int h = 0; h < modifier.size(); h++){
                if(modified.get(i).getTrackID() == modifier.get(h).getTrackID()){
                    modified.get(i).setPose(modifier.get(h).getPose());
                }
            }
        }
    }

    /**Returns the UNFILTERED balls from all three cameras(if alive) sorts them by the closest to the robot.*/
    public List<Ball> getVisibleBalls(int alliance, Pose currentPose){
        List<Ball> balls = new ArrayList<>();
        if(frontCamera.isAlive()){
            balls.addAll(frontCamera.getAllBalls(currentPose, alliance));
        }
        if(rightCamera.isAlive()){
            balls.addAll(rightCamera.getAllBalls(currentPose, alliance));
        }
        if(leftCamera.isAlive()){
            balls.addAll(leftCamera.getAllBalls(currentPose, alliance));
        }

        List<Ball> currentTracked = track(balls, currentPose);
        return sortClosest(currentPose, currentTracked);
    }

    private List<Ball> track(List<Ball> balls, Pose currentPose){
        //find the matching balls
        setTrackIDs(balls, allBalls, currentPose);
        //update all the old balls
        setPoseWithTrack(allBalls, balls, currentPose);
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

    public int getDesireScore(Ball ball, Pose currentPose, List<Ball> currentBalls){
        //TODO add points for being away from the wall.
        int desireScore = 0;
        //?Add a 100 point boost for being in active hot Zone
        if(MatchInfo.getActiveHotZone() != null &&
                MatchInfo.getActiveHotZone().collides(new CollisionCircle(ball.getPose(), ball.getBallRadius()))){
            desireScore += 100;
        }

        if(ball.getColorID() != GlobalConstants.POLLEN){
            desireScore += 50;
        }

        //? Add points for closeness, subtract if too far away
        double inchesToBall = currentPose.distance(ball.getPose());
        desireScore += 5*(75 - (int)inchesToBall);

        //? Add points for being close to other balls, don't subtract
        //? More points if the balls are also closer to the robot, less if they are further
        for(int i = 0; i < currentBalls.size(); i++) {
            Pose ballPose = currentBalls.get(i).getPose();
            if(ball.getTrackID() != currentBalls.get(i).getTrackID())
                // Add a division of 10 up to 80 based on the rounded value of balls distance to the focused ball and the robot.
                // if the ball is not within 8 inches, it does not add anything
                desireScore += 10*Math.max(0, 8 - (int) ((ball.getPose().distance(ballPose)*(currentPose.distance(ballPose)/inchesToBall))+0.5));
        }

        return desireScore;
    }



    @Override
    public void periodic() {
        //remove stale balls
        allBalls.removeIf(b -> b.getSinceSeen() > 10000);
        frontCamera.periodic();
        rightCamera.periodic();
        leftCamera.periodic();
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
