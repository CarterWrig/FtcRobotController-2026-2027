package org.firstinspires.ftc.team2844simple.commands.drive;

import com.pedropathing.paths.Path;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.subsystem.Subsystem;
import com.vcs.valleylib.ftc.pedro.PedroSubsystem;

import java.util.Collections;
import java.util.Set;
import java.util.function.Supplier;

/**Like GoToCmd, but it asks for the path every loop and switches to the new one when the end of the path moves.
 * If there is no path anymore (null), it finishes the one it is on.*/
public class TrackCmd implements Command {
    /**How far the end of the path has to move before the robot switches to the new path, in inches.*/
    private static final double MIN_MOVE = 1.0;

    private final PedroSubsystem drive;
    private final Supplier<Path> path;
    private Path previousPath;
    private boolean noPath;
    private final double maxSpeed;

    public TrackCmd(PedroSubsystem drive, Supplier<Path> path, double maxSpeed){
        this.drive = drive;
        this.path = path;
        this.maxSpeed = maxSpeed;
    }

    public TrackCmd(PedroSubsystem drive, Supplier<Path> path){
        this(drive, path, 1.0);
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(drive);
    }

    @Override
    public void initialize() {
        previousPath = null;
        update();
    }

    @Override
    public void execute() {
        update();
    }

    private void update(){
        Path p = path.get();
        noPath = (p == null);
        //every path is a new object, so compare where they end
        if(!noPath && (previousPath == null || p.endPose().distance(previousPath.endPose()) > MIN_MOVE)){
            drive.getFollower().follow(drive.withSpeedLimit(p, maxSpeed));
            previousPath = p;
        }
    }

    @Override
    public boolean isFinished() {
        //a path that ends at a wall never finishes, so when there is nothing new it also stops once the robot isn't moving
        return drive.isIdle() || (noPath && drive.getFollower().velocity().linSpeed() < 1.0);
    }

    @Override
    public void end(boolean interrupted) {
        if(interrupted || noPath) drive.stop();
    }
}
