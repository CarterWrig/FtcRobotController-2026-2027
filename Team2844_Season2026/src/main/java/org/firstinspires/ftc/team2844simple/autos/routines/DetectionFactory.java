package org.firstinspires.ftc.team2844simple.autos.routines;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.command.Commands;
import com.vcs.valleylib.core.command.InstantCommand;
import com.vcs.valleylib.core.command.decorators.ConditionalCommand;
import com.vcs.valleylib.core.command.decorators.SequentialCommandGroup;
import com.vcs.valleylib.core.fsm.StateMachine;

import org.firstinspires.ftc.team2844simple.autos.AutoPaths;
import org.firstinspires.ftc.team2844simple.commands.drive.GoToCmd;
import org.firstinspires.ftc.team2844simple.commands.drive.TrackCmd;
import org.firstinspires.ftc.team2844simple.commands.drive.TurnToCmd;
import org.firstinspires.ftc.team2844simple.commands.shoot.ShootCmd;
import org.firstinspires.ftc.team2844simple.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.vision.Ball;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**The front camera has to be started before this is used (AutoBase does that in init).*/
public class DetectionFactory {
    public enum Cycle{SEARCH, INTAKE, FULL}
    Subsystems subsystems;
    int alliance;
    private List<Ball> currentBalls;
    /**Track IDs of the balls the robot already drove over. The camera keeps a ball in the filtered list for 2 seconds
     * after it last saw it, so without this the robot would turn around and go back for it.*/
    private Set<Integer> intookIDs;

    private Set<Pose> usedBackups;

    private PoseFactory field;
    private final Pose[] backupPoses;


    public DetectionFactory(Subsystems subsystems, PoseFactory field, int alliance){
        this.subsystems = subsystems;
        this.field = field;
        this.alliance = alliance;
        currentBalls = new ArrayList<>();
        intookIDs = new HashSet<>();
        usedBackups = new HashSet<>();

        backupPoses = new Pose[]{
                field.of(126.0, 126.0, 180.0),
                field.of(84.0, 126.0, 180.0),
                field.of(126.0, 18.0, -180.0),
                field.of(84.0, 18.0, -180.0)
        };
    }

    /**Every drive step is inside a state. Scheduling one separately would cancel the auto that is running this.*/
    public StateMachine<Cycle> getStateMachine(){
        return new StateMachine<>(Cycle.SEARCH)
                .state(Cycle.SEARCH, new SequentialCommandGroup(
                        updateBalls(),
                        new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(nextClosestBackup())),
                        updateBalls()
                ))

                .onEnter(Cycle.INTAKE, ()->{
                    subsystems.intake.intake();
                    usedBackups.clear();
                })
                .state(Cycle.INTAKE, new TrackCmd(subsystems.drive, this::ballRoute))
                .onExit(Cycle.INTAKE, ()->subsystems.intake.stopIntake())


                .state(Cycle.FULL, new SequentialCommandGroup(
                        goToShoot(this::closestShoot),
                        new ConditionalCommand(
                                subsystems.vision::valid,
                                new InstantCommand(()->{}),
                                goToShoot(this::farShoot)
                        ),
                        new ShootCmd(subsystems.intake, subsystems.pollen, subsystems.transfer, 4000)
                ));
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

    /**Turns, then waits until the robot is facing that way. TurnToCmd on its own finishes as soon as the turn starts.*/
    private Command turnAndWait(DoubleSupplier heading){
        return new TurnToCmd(subsystems.drive, heading)
                .andThen(Commands.waitUntil(()->Math.abs(Angle.normalizeSigned(
                        heading.getAsDouble() - subsystems.drive.getHeadingRadians())) < Math.toRadians(3.0)).withTimeout(1.5));
    }

    /**Turns to face the open space, then looks for balls. Does nothing if there are already balls to go to.*/
    private Command updateBalls(){
        return turnAndWait(()->subsystems.drive.getFaceRadians(getEmptySpace()))
                //a ball has to be in a few camera frames before the filter shows it
                .andThen(Commands.waitUntil(()->!getGoodBalls().isEmpty()).withTimeout(0.3))
                .andThen(()->{
                    subsystems.drive.stop();
                    currentBalls = getGoodBalls();
                    //balls right next to the hive or a flower have no route
                    currentBalls.removeIf(b -> subsystems.drive.autoRoute(b.getPose()) == null);
                })
                .unless(()->!currentBalls.isEmpty());
    }

    /**The filtered balls, closest first, without the ones near the midline and the ones the robot has already intook.*/
    private List<Ball> getGoodBalls(){
        Pose currentPose = subsystems.drive.getPose();
        List<Ball> balls = subsystems.detection.getFilteredBalls();
        filterForSide(balls);
        for (Ball b : balls) {
            if(b.distance(currentPose) < 6.0) intookIDs.add(b.getTrackID());
        }
        balls.removeIf(b -> intookIDs.contains(b.getTrackID()));
        return balls;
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

    /**The route to the closest ball that has one, or null if there are none left.*/
    private Path ballRoute(){
        //the camera already tracks the balls, averages them, and forgets the ones it hasn't seen in a while
        currentBalls = getGoodBalls();
        for (Ball b : currentBalls) {
            Path route = subsystems.drive.autoRoute(b.getPose());
            if(route != null) return route;
        }
        currentBalls.clear();
        return null;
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

    /**Drives to a shooting spot, then turns the whole robot to face the target there, because it has no turret.*/
    private Command goToShoot(Supplier<Pose> spot){
        return new SequentialCommandGroup(
                //aim at the end of the hive that the spot is on (this also changes the limelight pipeline)
                new InstantCommand(()->MatchInfo.changeSide(
                        (spot.get().y() < 72.0)? GlobalConstants.AUDIENCE_SIDE: GlobalConstants.BACK_SIDE)),
                new GoToCmd(subsystems.drive, ()->subsystems.drive.autoRoute(spot.get())),
                turnAndWait(subsystems.drive::getTargetHeadingRadians)
        );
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
