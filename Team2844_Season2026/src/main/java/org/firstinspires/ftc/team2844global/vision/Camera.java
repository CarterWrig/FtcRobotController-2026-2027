package org.firstinspires.ftc.team2844global.vision;

import android.util.Size;

import com.bylazar.camerastream.PanelsCameraStream;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.TimeUnit;
import java.util.function.Supplier;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

public class Camera {
    //all of these come from the CameraBuilder
    private final int CAMERA_WIDTH;
    private final int CAMERA_HALF_WIDTH;
    private final int CAMERA_HEIGHT;
    private final int CAMERA_HALF_HEIGHT;
    private final double CAMERA_TILT;
    private final double HEIGHT_ON_ROBOT;
    private final double DIRECTION;

    private final double vFOV;
    private final double hFOV;
    private final double FORWARD_OFFSET;
    private final double RIGHT_OFFSET;
    private final long EXPOSURE_MS;
    private final int GAIN;
    boolean enabled;
    private boolean liveView;
    private boolean newBlobs = false;
    private boolean controlsSet = false;
    VisionPortal camera;
    List<ColorBlobLocatorProcessor.Blob> lastBlobs = new ArrayList<>();
    List<ColorBlobLocatorProcessor.Blob> pollenBlobs = new ArrayList<>();
    List<ColorBlobLocatorProcessor.Blob> nectarBlobs = new ArrayList<>();
    List<ColorBlobLocatorProcessor.Blob> blobs = new ArrayList<>();
    ElapsedTime timer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    List<Ball> frozenPollen = new ArrayList<>();
    List<Ball> frozenNectar = new ArrayList<>();
    List<ColorBlobLocatorProcessor.Blob> oldPollenBlobs = new ArrayList<>();
    List<ColorBlobLocatorProcessor.Blob> oldNectarBlobs = new ArrayList<>();



    /**How far a ball can move between two camera frames and still count as the same ball, in inches.
     * Too small loses fast balls, too big mixes up balls that are close together.*/
    private final double MAX_MATCH_DISTANCE = 5.0; //TODO tune
    private final int MEDIAN_CAPACITY = 5;
    private final int CACHE_CAP = 100;

    List<List<Ball>> cachedAveBalls = new ArrayList<>();
    List<List<Ball>> cachedBalls = new ArrayList<>();
    HashMap<Integer, List<Pose>> rawPosesMap = new HashMap<>();
    HashMap<Integer, List<Pose>> medianPosesMap = new HashMap<>();
    Supplier<Pose> currentPose = ()->new Pose(0,0,0);
    int maxAverageCache = 0;
    boolean cacheOn = false;

    List<Ball> allBalls;

    private final ColorBlobLocatorProcessor pollenProcessor, blueProcessor, redProcessor;
    public Camera(CameraBuilder b, HardwareMap hardwareMap){
        CAMERA_WIDTH = b.CAMERA_WIDTH;
        CAMERA_HALF_WIDTH = CAMERA_WIDTH/2;
        CAMERA_HEIGHT = b.CAMERA_HEIGHT;
        CAMERA_HALF_HEIGHT = CAMERA_HEIGHT/2;
        CAMERA_TILT = b.CAMERA_TILT;
        HEIGHT_ON_ROBOT = b.HEIGHT_ON_ROBOT;
        DIRECTION = b.DIRECTION;

        vFOV = b.vFOV;
        hFOV = b.hFOV;
        FORWARD_OFFSET = b.FORWARD_OFFSET;
        RIGHT_OFFSET = b.RIGHT_OFFSET;
        EXPOSURE_MS = b.EXPOSURE_MS;
        GAIN = b.GAIN;

        liveView = b.testing;

        ProcessorFactory factory = new ProcessorFactory(b.testing);
        pollenProcessor = factory.getYellowProcessor();
        blueProcessor = factory.getBlueProcessor();
        redProcessor = factory.getRedProcessor();

        camera = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, b.name))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))   // android.util.Size
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)              // MJPEG to save USB bandwidth, the cable can't handle the other type ;(
                .addProcessors(pollenProcessor, (MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE) ? blueProcessor: redProcessor)
                .enableLiveView(b.testing)          // preview on the screen; off in matches
                .setAutoStartStreamOnBuild(false)
                .build();
        camera.setProcessorEnabled(pollenProcessor, true);
        camera.setProcessorEnabled((MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE) ? blueProcessor: redProcessor, false);
        if(b.testing){
            camera.resumeLiveView();
            PanelsCameraStream.INSTANCE.startStream(camera, 30);
        }
        enabled = false;


        allBalls = new ArrayList<>();
    }

    public double getForwardInches(ColorBlobLocatorProcessor.Blob blob, int id){
        double radius = (id == GlobalConstants.POLLEN)? 1.4: 1.8;
        double fromCenter = (blob.getCircle().getY() - CAMERA_HALF_HEIGHT)/(double)CAMERA_HALF_HEIGHT;
        double downAngle = Math.toRadians(CAMERA_TILT) + Math.atan(fromCenter * Math.tan(Math.toRadians(vFOV)/2.0));
        double slope = Math.tan(downAngle);
        return (HEIGHT_ON_ROBOT - radius)/slope;
    }

    public double getForwardInches(double y){
        double fromCenter = (y - CAMERA_HALF_HEIGHT)/(double)CAMERA_HALF_HEIGHT;
        double downAngle = Math.toRadians(CAMERA_TILT) + Math.atan(fromCenter * Math.tan(Math.toRadians(vFOV)/2.0));
        double slope = Math.tan(downAngle);
        return HEIGHT_ON_ROBOT/slope;
    }

    public double getHorizontalInches(ColorBlobLocatorProcessor.Blob blob, int id){
        return getHorizontalInches(blob, getForwardInches(blob, id), id);
    }
    public double getHorizontalInches(ColorBlobLocatorProcessor.Blob blob, double forwardInches, int id){
        double fromCenter = (blob.getCircle().getX() - CAMERA_HALF_WIDTH)/(double) CAMERA_HALF_WIDTH;
        double radius = (id == GlobalConstants.POLLEN)? 1.4: 1.8;
        double depthWithTilt = forwardInches*Math.cos(Math.toRadians(CAMERA_TILT)) + (HEIGHT_ON_ROBOT - radius)*Math.sin(Math.toRadians(CAMERA_TILT));
        double slope = fromCenter*Math.tan(Math.toRadians(hFOV)/2.0);
        return slope*depthWithTilt;
    }

    public List<Ball> getBalls(Pose currentPose, int id) {
        List<Ball> balls = new ArrayList<>();
        List<ColorBlobLocatorProcessor.Blob> blobs = (id == GlobalConstants.POLLEN)? pollenBlobs: nectarBlobs;
        List<ColorBlobLocatorProcessor.Blob> oldBlobs = (id == GlobalConstants.POLLEN)? oldPollenBlobs: oldNectarBlobs;

        if(blobs != oldBlobs) {
            if(id == GlobalConstants.POLLEN){
                oldPollenBlobs = blobs;
            } else {
                oldNectarBlobs = blobs;
            }
            for (int j = 0; j < blobs.size(); j++) {
                double blobForward = getForwardInches(blobs.get(j), id); //inches forward
                double blobRight = getHorizontalInches(blobs.get(j), blobForward, id); //inches to the side (Left is negative)

                double heading = currentPose.heading();
                double headingOffset = heading + Math.toRadians(DIRECTION);

                double x = currentPose.x()
                        + (blobForward * Math.cos(headingOffset)) + (blobRight * Math.sin(headingOffset))
                        + (FORWARD_OFFSET * Math.cos(heading) + RIGHT_OFFSET * Math.sin(heading));
                double y = currentPose.y()
                        + (blobForward * Math.sin(headingOffset)) - (blobRight * Math.cos(headingOffset))
                        + (FORWARD_OFFSET * Math.sin(heading) - RIGHT_OFFSET * Math.cos(heading));
                Ball ball = new Ball(new Pose(x, y), id);
                ball.setBlob(blobs.get(j));
                balls.add(ball);
            }
            postFilter(balls);
            if(id == GlobalConstants.POLLEN){
                frozenPollen = balls;
            } else {
                frozenNectar = balls;
            }
        } else {
            balls = (id == GlobalConstants.POLLEN)? frozenPollen: frozenNectar;
        }

        return balls;
    }

    public List<Ball> getAllBalls(Pose currentPose, int alliance){
        List<Ball> balls = new ArrayList<>();
        balls.addAll(getBalls(currentPose, GlobalConstants.POLLEN));
        balls.addAll(getBalls(currentPose,
                (alliance == GlobalConstants.BLUE_ALLIANCE) ? GlobalConstants.BLUE_NECTAR: GlobalConstants.RED_NECTAR));
        return balls;
    }

    private ColorBlobLocatorProcessor getProcessor(int id){
        switch (id){
            case GlobalConstants.POLLEN:
                return pollenProcessor;
            case GlobalConstants.BLUE_NECTAR:
                return blueProcessor;
            case GlobalConstants.RED_NECTAR:
                return redProcessor;
            default:
                return null;
        }
    }

    private void postFilter(List<Ball> balls){
        for(int i = balls.size() - 1; i >= 0; i--){
            Ball b = balls.get(i);
            //remove it if it is outside the field
            if((b.getPose().x() > GlobalConstants.FIELD_SIZE || b.getPose().y() > GlobalConstants.FIELD_SIZE) || (b.getPose().x() < 0.0 || b.getPose().y() < 0.0)){
                balls.remove(i);
            }
        }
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
        if(this.isAlive()){
            balls.addAll(this.getAllBalls(currentPose, alliance));
        }

        List<Ball> currentTracked = track(balls);
        return sortClosest(currentPose, currentTracked);
    }

    /** MUST TOGGLE THE CACHE */
    public List<Ball> getFilteredBalls(){
        if(maxAverageCache == 0){
            return new ArrayList<>();
        }

        List<Ball> avgBalls = new ArrayList<>();
        medianPosesMap.forEach((k, l) -> {
            double avgX = 0.0;
            double avgY = 0.0;
            for (int i = 0; i < Math.min(maxAverageCache, l.size()); i++){
                avgX += l.get(i).x();
                avgY += l.get(i).y();
            }
            avgX = avgX/(double)Math.min(maxAverageCache, l.size());
            avgY = avgY/(double)Math.min(maxAverageCache, l.size());

            int matchingBallIndex = IntStream.range(0, allBalls.size())
                    .filter(i -> allBalls.get(i).getTrackID() == k)
                    .findFirst()
                    .orElse(-1);
            int colorID = allBalls.get(matchingBallIndex).getColorID();

            avgBalls.add(0, new Ball(new Pose(avgX, avgY), colorID));
            avgBalls.get(0).setTrackID(k);
            avgBalls.get(0).setBlob(allBalls.get(matchingBallIndex).getBlob());
        });
        sortClosest(currentPose.get(), avgBalls);
        return avgBalls;
    }

    /**Set maxAverage to zero to turn off cache, a larger cache will give more accurate data for still balls and worse for moving,
     *  but take more processing power/time.
     *  Set the maxAverage to one to just return the median of the balls position. (recommended while moving)
     *  The maxAverage is capped at 100 caches, which would average about 3 seconds of data. (~30ms per frame, 100 frames)
     *  Give the camera a little time after activating the cache to get the results*/
    public void turnOnCache(int maxAverage, Supplier<Pose> drivePose){
        currentPose = drivePose;
        maxAverageCache = maxAverage;
        cacheOn = maxAverageCache != 0;
        cachedBalls = new ArrayList<>(MEDIAN_CAPACITY);
        cachedAveBalls = new ArrayList<>(maxAverageCache);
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

    public void stopCamera(){
        enabled = false;
    }

    public void resumeCamera(){
        enabled = true;
    }

    public boolean isAlive(){
        return enabled && camera.getCameraState() == VisionPortal.CameraState.STREAMING && timer.milliseconds() < 500;
    }

    //---------- simple getters (mostly for telemetry) ----------
    public boolean isEnabled(){
        return enabled;
    }

    public VisionPortal.CameraState getCameraState(){
        return camera.getCameraState();
    }

    public float getFps(){
        return camera.getFps();
    }

    public boolean areControlsSet(){
        return controlsSet;
    }

    /**How long since the pollen processor gave a new list (a new frame), in milliseconds.*/
    public double getMsSinceNewFrame(){
        return timer.milliseconds();
    }

    /**The pollen blobs from the newest frame (null before the first periodic). Don't change this list, it belongs to the processor.*/
    public List<ColorBlobLocatorProcessor.Blob> getPollenBlobs(){
        return pollenBlobs;
    }

    /**The alliance nectar blobs from the newest frame (null before the first periodic). Don't change this list, it belongs to the processor.*/
    public List<ColorBlobLocatorProcessor.Blob> getNectarBlobs(){
        return nectarBlobs;
    }

    public double whiteBalance(){
        WhiteBalanceControl whiteBalance = camera.getCameraControl(WhiteBalanceControl.class);
        return whiteBalance.getWhiteBalanceTemperature();
    }

    private void setControls(){
        if(!controlsSet && camera.getCameraState() == VisionPortal.CameraState.STREAMING){
            ExposureControl exposure = camera.getCameraControl(ExposureControl.class);
            if(exposure.getMode() != ExposureControl.Mode.Manual){
                exposure.setMode(ExposureControl.Mode.Manual);   // gain only works in Manual
            }
            FocusControl focus = camera.getCameraControl(FocusControl.class);
            if(focus.getMode() != FocusControl.Mode.Fixed){
                focus.setMode(FocusControl.Mode.Fixed);
            }
            WhiteBalanceControl whiteBalance = camera.getCameraControl(WhiteBalanceControl.class);
            if(whiteBalance.getMode() != WhiteBalanceControl.Mode.MANUAL){
                whiteBalance.setMode(WhiteBalanceControl.Mode.MANUAL);
            }
            controlsSet = exposure.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS)
                    && camera.getCameraControl(GainControl.class).setGain(GAIN)
                    && focus.setFocusLength(15.0)
                    && whiteBalance.setWhiteBalanceTemperature(2988);
        }
    }

    private void processBlobs(){
        if(camera.getCameraState() == VisionPortal.CameraState.STREAMING) {

            pollenBlobs = pollenProcessor.getBlobs();
            nectarBlobs = ((MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE) ? blueProcessor : redProcessor).getBlobs();
            blobs = new ArrayList<>(pollenBlobs);
            blobs.addAll(nectarBlobs);
            if (pollenBlobs != lastBlobs) {
                lastBlobs = pollenBlobs;
                newBlobs = true;
                timer.reset();
            } else {
                newBlobs = false;
            }
        } else {
            newBlobs = false;
        }
    }

    private void openOrClosed(){
        if(enabled){
            if(camera.getCameraState() == VisionPortal.CameraState.CAMERA_DEVICE_READY || camera.getCameraState() == VisionPortal.CameraState.STOPPING_STREAM) {
                if(liveView){
                    camera.resumeLiveView();
                }
                camera.resumeStreaming();
            }
        } else {
            if(camera.getCameraState() == VisionPortal.CameraState.STREAMING || camera.getCameraState() == VisionPortal.CameraState.STARTING_STREAM) {
                if(liveView){
                    camera.stopLiveView();
                }
                camera.stopStreaming();
            }
        }
    }

    private void getMedians(){
        //if the cache is on and there is a new frame, then add the newest blob data and remove old data,
        // then take the median of the x and ys and put them in the medianPosesMap
        if(cacheOn && newBlobs) {
            //Add the seen balls to the hashmap
            mapWithIds(rawPosesMap, getTrackedBalls(MatchInfo.alliance, currentPose.get()));
            rawPosesMap.forEach((k, l) -> l.removeIf(p -> l.indexOf(p) >= MEDIAN_CAPACITY));
            //get the median of the balls x and y and put it into a new map of poses
            rawPosesMap.forEach(
                    (k, l) -> {
                        if (l.size() > 2) {
                            List<Pose> poseList = new ArrayList<>(l);
                            poseList.sort(Comparator.comparingDouble(Pose::x));
                            double x = poseList.get(poseList.size() / 2).x();
                            poseList.sort(Comparator.comparingDouble(Pose::y));
                            double y = poseList.get(poseList.size() / 2).y();
                            medianPosesMap.computeIfAbsent(k, i -> new ArrayList<>()).add(0, new Pose(x, y));
                        }
                    }
            );
            //remove old medianPosesMap data
            medianPosesMap.forEach((k, l) -> l.removeIf(p -> l.indexOf(p) >= CACHE_CAP));
        }
    }

    private void cleanUp(){
        //remove stale balls
        allBalls.removeIf(b -> b.getSinceSeen() > 2000);

        //remove any old data
        rawPosesMap.keySet().removeIf(k ->allBalls.stream().noneMatch(b -> b.getTrackID() == k));
        //remove any old data
        medianPosesMap.keySet().removeIf(k ->allBalls.stream().noneMatch(b -> b.getTrackID() == k));
    }

    public boolean isNewBlobs(){
        return newBlobs;
    }

    public void periodic(){
        cleanUp();
        openOrClosed();
        setControls();
        processBlobs();
        getMedians();
    }

    /**Adds the poses of the balls from the given cache into the given hashMap with the track Id's as the key*/
    private void mapWithIds(HashMap<Integer, List<Pose>> hash, List<Ball> cache){
        //goes through each ball in the cache and if it's trackID isn't in the map already, it adds a new ArrayList. Then it adds the pose to that list.
        cache.forEach(b -> hash.computeIfAbsent(b.getTrackID(), p->new ArrayList<>()).add(0, b.getPose()));
    }
}