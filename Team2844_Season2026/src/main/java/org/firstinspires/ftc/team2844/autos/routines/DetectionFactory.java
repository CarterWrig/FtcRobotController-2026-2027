package org.firstinspires.ftc.team2844.autos.routines;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.command.InstantCommand;
import com.vcs.valleylib.core.command.decorators.ConditionalCommand;
import com.vcs.valleylib.core.command.decorators.SequentialCommandGroup;
import com.vcs.valleylib.core.fsm.StateMachine;
import com.vcs.valleylib.core.scheduler.CommandScheduler;

import org.firstinspires.ftc.team2844.autos.AutoPaths;
import org.firstinspires.ftc.team2844.commands.drive.GoToCmd;
import org.firstinspires.ftc.team2844.commands.drive.TrackCmd;
import org.firstinspires.ftc.team2844.commands.drive.TurnToCmd;
import org.firstinspires.ftc.team2844.commands.shoot.ShootCmd;
import org.firstinspires.ftc.team2844.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.vision.Ball;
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
    private List<Ball> currentBalls;

    private Set<Pose> usedBackups;

    private PoseFactory field;
    private final Pose[] backupPoses;


    public DetectionFactory(Subsystems subsystems, PoseFactory field, int alliance){
        this.subsystems = subsystems;
        this.field = field;
        this.alliance = alliance;
        currentBalls = new ArrayList<>();
        usedBackups = new HashSet<>();

        backupPoses = new Pose[]{
                field.of(126.0, 126.0, Math.PI),
                field.of(84.0, 126.0, Math.PI),
                field.of(126.0, 18.0, -Math.PI),
                field.of(84.0, 18.0, -Math.PI)
        };
    }

    public StateMachine<Cycle> getStateMachine(){
        return new StateMachine<>(Cycle.SEARCH)
                .onEnter(Cycle.SEARCH, ()->CommandScheduler.getInstance().schedule(updateBalls()))
                .state(Cycle.SEARCH, new SequentialCommandGroup(
                        new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(nextClosestBackup())),
                        ()->CommandScheduler.getInstance().schedule(updateBalls())
                ))

                .onEnter(Cycle.INTAKE, ()->{
                    subsystems.intake.intake();
                    usedBackups.clear();
                })
                .state(Cycle.INTAKE, new TrackCmd(subsystems.drive, ()->subsystems.drive.autoRoute(this::ballPose)))
                .onExit(Cycle.INTAKE, ()->subsystems.intake.stopIntake())


                .onEnter(Cycle.FULL, ()-> CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                        new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(closestShoot())),
                        new ConditionalCommand(
                                subsystems.vision::valid,
                                new InstantCommand(()->{}),
                                new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(farShoot()))
                        ))
                ))
                .state(Cycle.FULL, new ShootCmd(subsystems.intake, subsystems.nectar, subsystems.pollen, subsystems.transfer));
//                .state()
//                .onExit()
//
//                //search to intake
//                .transition()
//                //intake to shoot
//                .transition()
//                //shoot to search
//                .transition();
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

    private Command updateBalls(){
        if(currentBalls == null || currentBalls.isEmpty()){
            return new TurnToCmd(subsystems.drive, subsystems.drive.getFaceRadians(getEmptySpace()))
                    .andThen(()->{
                subsystems.drive.stop();
                currentBalls = subsystems.detection.getVisibleBalls(alliance,subsystems.drive.getPose());
                filterForSide(currentBalls);
            });
        } else {
            return new InstantCommand(()->{});
        }
    }

    private void filterForSide(List<Ball> balls){
        for (int i = balls.size()-1; i >= 0; i--) {
            if(alliance == GlobalConstants.BLUE_ALLIANCE){
                //get rid of it if it is close to the midline
                if(balls.get(i).getPose().x() < 81.0){
                    balls.remove(i);
                }
            } else {
                //get rid of it if it is close to the midline
                if(balls.get(i).getPose().x() > 63.0){
                    balls.remove(i);
                }
            }
        }
    }

    private Pose ballPose(){
        Pose currentPose = subsystems.drive.getPose();
        List<Ball> visibleBalls = subsystems.detection.getVisibleBalls(alliance, currentPose);

        //remove the duplicates
        Set<Integer> visibleIDs = visibleBalls.stream()
                .map(Ball::getTrackID)
                .collect(Collectors.toSet());
        currentBalls.removeIf(b -> visibleIDs.contains(b.getTrackID()));
        //while the array is full of only old balls, remove the ones that have not been seen in a while
        currentBalls.removeIf(b -> b.getLastSeen() > 1000);
        //get all the visible balls, add the new ones and replace the old balls with the new ones
        currentBalls.addAll(visibleBalls);
        //get rid of any that the robot has already intook
        currentBalls.removeIf(b -> b.distance(currentPose) < 6.0);
        //sort by the closest
        currentBalls.sort(Comparator.comparingDouble(b -> b.distance(currentPose)));

        return currentBalls.get(0).getPose();
    }

    private Pose nextClosestBackup(){
        return closestUnused(new ArrayList<>(Arrays.asList(backupPoses)), usedBackups);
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

    private Pose closestShoot(){
        Pose drivePose = subsystems.drive.getPose();
        if(drivePose.distance(AutoPaths.downShoot(field)) < drivePose.distance(AutoPaths.upShoot(field))){
            return AutoPaths.downShoot(field);
        } else {
            return AutoPaths.upShoot(field);
        }
    }

    private Pose farShoot(){
        Pose drivePose = subsystems.drive.getPose();
        if(drivePose.distance(AutoPaths.downShoot(field)) > drivePose.distance(AutoPaths.upShoot(field))){
            return AutoPaths.downShoot(field);
        } else {
            return AutoPaths.upShoot(field);
        }
    }
}
