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
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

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
                .setAutoStartStreamOnBuild(true)
                .build();
        camera.setProcessorEnabled(pollenProcessor, true);
        camera.setProcessorEnabled((MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE) ? blueProcessor: redProcessor, true);
        if(b.testing){
            camera.resumeLiveView();
            PanelsCameraStream.INSTANCE.startStream(camera, 30);
        }
        enabled = true;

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

    public boolean isNewBlobs(){
        return newBlobs;
    }

    public void periodic(){
        openOrClosed();
        setControls();
        processBlobs();
    }
}