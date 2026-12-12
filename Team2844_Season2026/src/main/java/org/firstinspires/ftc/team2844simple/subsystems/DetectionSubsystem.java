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
import java.util.stream.IntStream;

public class DetectionSubsystem extends FtcSubsystem {
    private final CameraBuilder frontBuilder, commonBuilder;
    public final Camera frontCamera;

    public DetectionSubsystem(HardwareMap hardwareMap, boolean testing){
        super(hardwareMap);
        commonBuilder = new CameraBuilder("")
                .resolution(640,360)
                .tilt(15.0)
                .fov(42.4, 69.2);

        frontBuilder = commonBuilder.copy()
                .name("frontCamera")
                .heightOnRobot(9.5)
                .offset(8.5, -0.25)
                .direction(0.0)
                .testing(testing);

        frontCamera = frontBuilder.build(hardwareMap);
    }

    public DetectionSubsystem(HardwareMap hardwareMap){
        this(hardwareMap, false);
    }

    public void startCamera(int maxCache, Supplier<Pose> drivePose){
        frontCamera.turnOnCache(maxCache, drivePose);
        frontCamera.resumeCamera();
    }

    public void startCamera(Supplier<Pose> drivePose){
        startCamera(10, drivePose);
    }

    public void resumeCamera(){
        frontCamera.resumeCamera();
    }

    public void stopCamera(){
        frontCamera.stopCamera();
    }

    public boolean active(){
        return frontCamera.isAlive();
    }

    public List<Ball> getFilteredBalls(){
        return frontCamera.getFilteredBalls();
    }

    @Override
    public void periodic() {
        frontCamera.periodic();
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
