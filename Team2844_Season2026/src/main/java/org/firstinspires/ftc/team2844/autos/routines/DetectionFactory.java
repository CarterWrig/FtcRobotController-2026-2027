package org.firstinspires.ftc.team2844.autos.routines;

import com.pedropathing.math.Pose;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.command.InstantCommand;
import com.vcs.valleylib.core.command.decorators.SequentialCommandGroup;
import com.vcs.valleylib.core.fsm.StateMachine;
import com.vcs.valleylib.core.scheduler.CommandScheduler;

import org.firstinspires.ftc.team2844.autos.AutoPaths;
import org.firstinspires.ftc.team2844.commands.drive.GoToCmd;
import org.firstinspires.ftc.team2844.commands.drive.TrackCmd;
import org.firstinspires.ftc.team2844.commands.drive.TurnToCmd;
import org.firstinspires.ftc.team2844.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.Ball;
import org.firstinspires.ftc.team2844global.GlobalConstants;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;

public class DetectionFactory {
    public enum Cycle{SEARCH, INTAKE, FULL}
    Subsystems subsystems;
    int alliance;
    private List<Pose> endPoses = null;
    private List<Ball> currentBalls;

    private Set<Pose> usedBackups;
    private final Pose[] redBackupPoses = new Pose[]{
            new Pose(18.0,18.0, Math.PI),
            new Pose(60.0, 18.0, Math.PI),
            new Pose(18.0, 126.0, -Math.PI),
            new Pose(60.0, 126.0, -Math.PI)
    };
    private final Pose[] blueBackupPoses = new Pose[]{
            new Pose(126.0,126.0, Math.PI),
            new Pose(84.0, 126.0, Math.PI),
            new Pose(126.0, 18.0, -Math.PI),
            new Pose(84.0, 18.0, -Math.PI)
    };


    public DetectionFactory(Subsystems subsystems, int alliance){
        this.subsystems = subsystems;
        this.alliance = alliance;
        endPoses = null;
        currentBalls = new ArrayList<>();
        usedBackups = new HashSet<>();
    }

    public StateMachine<Cycle> getStateMachine(){
        return new StateMachine<>(Cycle.SEARCH)
                .onEnter(Cycle.SEARCH, ()->CommandScheduler.getInstance().schedule(updateEndPoses()))
                .state(Cycle.SEARCH, new SequentialCommandGroup(
                        new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(nextClosestBackup())),
                        ()->CommandScheduler.getInstance().schedule(updateEndPoses())
                ))

                .onEnter(Cycle.INTAKE, ()->{
                    subsystems.intake.intake();
                    usedBackups.clear();
                })
                .state(Cycle.INTAKE, new TrackCmd(subsystems.drive, ()->subsystems.drive.autoRoute(this::ballPose)))
                .onExit(Cycle.INTAKE, ()->subsystems.intake.stopIntake());
    }

    private Pose getEmptySpace(){
        if(alliance == GlobalConstants.BLUE_ALLIANCE){
            if(subsystems.drive.getPose().x() < 96.0){
                return new Pose(84.0,72.0);
            } else {
                return new Pose(120.0, 72.0);
            }
        } else {
            if(subsystems.drive.getPose().x() < 48.0){
                return new Pose(24.0,72.0);
            } else {
                return new Pose(60.0, 72.0);
            }
        }
    }

    private Command updateEndPoses(){
        if(endPoses == null || endPoses.isEmpty()){
            return new TurnToCmd(subsystems.drive, subsystems.drive.getFaceRadians(getEmptySpace()))
                    .andThen(()->{
                subsystems.drive.stop();
                endPoses = subsystems.husky.getEndPoses(subsystems.drive.getPose());
                filterForSide(endPoses);
            });
        } else {
            return new InstantCommand(()->{});
        }
    }

    private void filterForSide(List<Pose> poses){
        for (int i = poses.size()-1; i >= 0; i--) {
            if(alliance == GlobalConstants.BLUE_ALLIANCE){
                //get rid of it if it is close to the midline
                if(poses.get(i).x() < 81.0){
                    poses.remove(i);
                }
            } else {
                //get rid of it if it is close to the midline
                if(poses.get(i).x() > 63.0){
                    poses.remove(i);
                }
            }
        }
    }

    private Pose ballPose(){
        currentBalls.addAll(subsystems.husky.getVisibleBalls(alliance, subsystems.drive.getPose()).stream()
                .filter(b -> currentBalls.stream().noneMatch(existing -> existing.getTrackID() == b.getTrackID()))
                .collect(Collectors.toList()));
        if(currentBalls.isEmpty()){
            return endPoses.get(0);
        } else {
            return currentBalls.get(0).getPose();
        }
    }

    private Pose nextClosestBackup(){
        if (alliance == GlobalConstants.BLUE_ALLIANCE){
            //TODO make this the next closest backup pose that hasn't been checked this state
            return closestUnused(new ArrayList<>(Arrays.asList(blueBackupPoses)), usedBackups);
        } else {
            return closestUnused(new ArrayList<>(Arrays.asList(redBackupPoses)), usedBackups);
        }
    }

    private Pose closestUnused(List<Pose> poseList, Set<Pose> usedPoses){
        Pose drivePose = subsystems.drive.getPose();
        poseList.removeIf(usedPoses::contains);
        poseList.sort(Comparator.comparingDouble(b -> b.distance(drivePose)));
        if(!poseList.isEmpty()) {
            usedPoses.add(poseList.get(0));
            return poseList.get(0);
        }
        return AutoPaths.park(AutoPaths.getField());
    }
}
