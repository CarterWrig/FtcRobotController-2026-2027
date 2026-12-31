package org.firstinspires.ftc.team2844.subsystems;

import static org.firstinspires.ftc.team2844global.BotMath.normalizeDegrees;
import static org.firstinspires.ftc.team2844global.BotMath.normalizeRadians;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.vcs.valleylib.ftc.pedro.PedroSubsystem;

import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844.helpers.ShootWhileMoving;
import org.firstinspires.ftc.team2844global.BotMath;
import org.firstinspires.ftc.team2844global.collision.CollisionBox;
import org.firstinspires.ftc.team2844.pedro.PedroConstants;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;

public class DriveSubsystem extends PedroSubsystem {

    private double speedMultiplier = 1.0;

    public DriveSubsystem(HardwareMap hardwareMap, Pose startingPose) {
        super(hardwareMap, PedroConstants.createFollower(hardwareMap));
        follower.setPose(startingPose);
    }




    /* -------------------- Teleop drive -------------------- */

    /**
     * Puts the follower into manual mode with zero output, ready for driver input.
     *
     * <p>Pedro 3 has no explicit "start teleop" call -- the first {@code manual()}
     * switches mode -- but doing it once at start means the robot is not sitting
     * in a hold from whatever auto left behind.
     */
    public void startTeleOp() {
        follower.manual(0.0, 0.0, 0.0);
    }

    /**
     * Field-centric drive. Automatically corrects for red and blue by reversing the drivers controls
     *
     * @param forward +1 drives away from the driver station wall along +x
     * @param strafe  +1 drives to the left
     * @param turn    +1 turns counter-clockwise
     */
    public void driveFieldCentric(double forward, double strafe, double turn) {
        double offsetHeading = MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE? Math.PI: 0.0;
        follower.manual(ManualDrive.fieldCentric(
                scale(forward),
                scale(strafe),
                scale(turn),
                follower.pose().heading(),
                offsetHeading));
    }

    /** Same as {@link #driveFieldCentric} but relative to the robot's own nose. */
    public void driveRobotCentric(double forward, double strafe, double turn) {
        follower.manual(scale(forward), scale(strafe), scale(turn));
    }

    private double scale(double value) {
        double deadBanded = Math.abs(value) < Constants.STICK_DEADBAND ? 0.0 : value;
        return deadBanded * speedMultiplier;
    }


    /**
     * Calculates the 2d distance from the bot to the spot below the cell of the alliance's color.
     * Assumes MatchInfo.changeTarget() has been updated recently and odometry tracking is accurate
     * */
    public double getDistance(){
        return getDistance(new Pose(MatchInfo.targetX, MatchInfo.targetY));
    }

    /**
     * Calculates the 2d distance from the bot to any point on the field.
     * @param target the point to measure to (only x and y are used)
     * */
    public double getDistance(Pose target){
        Pose pose = follower.pose();
        return Math.hypot(pose.x() - target.x(), pose.y() - target.y());
    }

    /**
     * Shoot while moving: where to aim so a ball shot right now still lands in the real target.
     * <p>The ball keeps the robot's ground velocity, so over its flight it drifts by (velocity * time).
     * Aiming at (target - velocity * time) cancels that drift out.
     * <p>Returns the real target when the robot is basically still (under Constants.SOTM_MIN_SPEED)
     * or the time of flight is invalid.
     * @param target the real target (usually MatchInfo.targetX/targetY)
     * @param timeOfFlight seconds the ball is in the air, from ShooterSubsystem.getTimeOfFlight(...)
     * */
    public Pose getVirtualTarget(Pose target, double timeOfFlight){
        //?the math lives in ShootWhileMoving so it can be unit tested. NO_TIME is -1, so it counts as invalid there
        return ShootWhileMoving.virtualTarget(target, getXVelocity(), getYVelocity(), timeOfFlight,
                Constants.SOTM_VELOCITY_SCALE, Constants.SOTM_MIN_SPEED);
    }

    /**Robot ground speed in inches per second (field frame, from the Pinpoint).*/
    public double getSpeed(){
        return Math.hypot(getXVelocity(), getYVelocity());
    }


    /* ---------- Automatic Pathing ---------- */

    /**The most beautifully disgusting code you will ever read. Automatically makes a path between two points with the type of heading given.
     * It avoids all collisions in the GlobalConstants.COLLISIONS array, does not care about walls, also endPose cannot be inside a collision.
     * Returns null if the route is impossible for the code.
     * CANNOT USE LINEAR OR PIECEWISE AS THE ROUTE IS CHECKED IN PIECES, AND THOSE CHANGE HEADING BASED ON WHERE IN THE PATH IT IS.*/
    public Path autoRoute(Pose startPose, Pose endPose, Interpolator interpolator) throws NullPointerException{
        //TODO Allow risky end poses for auto detection

        //?move away from the box you are currently hitting
        Pose backAwayPose = getBackAwayPose(startPose);

        //?check for collision in straight path
        //if collides, find path to spot that won't collide then;
        List<Pose> route = routeAroundCollision(backAwayPose, endPose, interpolator, GlobalConstants.DEFAULT_DEPTH, new HashSet<>());
        if(route == null){
            return null;
        }

        //? if the path still collides with something after routeAroundCollision has run,
        // that means the end pose is in a wall. Ignores the back away because that will have a collision at the start
        Path autoPath = pathify(route, interpolator);
        if(collisionInPath(autoPath, interpolator, GlobalConstants.ALL_COLLISIONS) >=0){
            return null;
        }
        return Paths.path(Paths.line(startPose, backAwayPose).constant(startPose), autoPath);
    }

    /**Returns a pose that is six inches away from where the robot started,
     * opposite to the direction of the collision that the robot is currently in.
     * Only moves six inches currently cause that is all that is realistically needed,
     * and I don't feel like making it variable rn*/
    public Pose getBackAwayPose(Pose startPose){
        //?Find collision
        int collisionID = -1;
        CollisionBox currentCollision = getRobotCollision(startPose);
        for(int i = 0; i < GlobalConstants.COLLISIONS.length; i++){
            if(GlobalConstants.COLLISIONS[i].collides(currentCollision)){
                collisionID = i;
            }
        }

        if(collisionID < 0) {
            return startPose;
        }

        //?find the edges
        Pose[] corners = GlobalConstants.COLLISIONS[collisionID].getCorners();
        int[] edgeIDs = BotMath.getClosestEdge(collisionID, startPose);

        //?find the closest point on edge and offset from that
        Pose closestPose = CollisionBox.closestPointOnEdge(startPose, corners[edgeIDs[0]], corners[edgeIDs[1]]);
        //?find the opposite direction
        double degrees = BotMath.normalizeDegrees(BotMath.directionFrom(startPose, closestPose) + 180);
        return BotMath.movePoseInDirection(startPose, 6.0, degrees);
    }

    private List<Pose> routeAroundCollision(Pose startPose, Pose endPose, Interpolator interpolator, int depth, Set<Pose> visited){
        if(depth <= 0)
            return null;
        //check for collision from start point to endpoint
        List<Pose> poses = new ArrayList<Pose>();

        Path p = Paths.line(startPose, endPose).heading(interpolator);
        int collision = collisionInPath(p, interpolator);

        if(collision < 0){
            //if no collision, return poses
            poses.add(startPose);
            poses.add(endPose);
            return poses;
        }

        //if so, look for paths around collision
        List<Pose> posCorners = possibleCorners(collision, startPose, interpolator);
        if(posCorners == null)
            return null;
        posCorners.removeIf(visited::contains);

        //check every path by starting with the new corners
        List<List<Pose>> fullPaths = new ArrayList<>();
        for (int i = 0; i < posCorners.size(); i++){
            visited.add(startPose);
            visited.add(posCorners.get(i));
            List<Pose> path = routeAroundCollision(posCorners.get(i), endPose, interpolator, depth-1, visited);
            visited.remove(startPose);
            visited.remove(posCorners.get(i));
            if(path != null) {
                fullPaths.add(path);
            }
        }

        if(!fullPaths.isEmpty()) {
            int minSize = fullPaths.stream()
                    .mapToInt(List::size)
                    .min()
                    .orElseThrow();
            fullPaths.removeIf(l ->l.size() != minSize);
            fullPaths.sort(Comparator.comparingDouble(this::getDistanceOfPoses));
            poses.add(startPose);
            poses.addAll(fullPaths.get(0));
            return poses;
        } else {
            return null;
        }
    }

    /**Returns the ID of the CollisionBox that the robot hits along the given path. Returns -1  if it does not collide with anything*/
    private int collisionInPath(Path p, Interpolator interpolator){
        return collisionInPath(p, interpolator, GlobalConstants.COLLISIONS);
    }

    private int collisionInPath(Path p, Interpolator interpolator, CollisionBox[] collisions){
        p = p.heading(interpolator);
        double maxLength = p.curve.length();
        for(int i = 1; i <= (int) Math.ceil(maxLength); i++){
            double t = Math.min(Math.max(i/maxLength, 0), 1);
            for(int j = 0; j < collisions.length; j++){
                if(collisions[j].collides(getRobotCollision(p.get(t)))){
                    return j;
                }
            }
        }
        return -1;
    }

    /**returns a CollisionBox of the robot with a safety margin given the current pose*/
    public CollisionBox getRobotCollision(Pose pose){
        double h = pose.heading();
        double x = pose.x();
        double y = pose.y();

        double halfLength = (Constants.ROBOT_LENGTH/2.0)+Constants.SAFETY_MARGIN;
        double halfWidth = (Constants.ROBOT_WIDTH/2.0)+Constants.SAFETY_MARGIN;

        double fx = Math.cos(h)*halfLength;
        double fy = Math.sin(h)*halfLength;
        double lx = -Math.sin(h)*halfWidth;
        double ly = Math.cos(h)*halfWidth;
        return new CollisionBox(
                new Pose(x - fx - lx, y - fy - ly),
                new Pose(x + fx - lx, y + fy - ly),
                new Pose(x + fx + lx, y + fy + ly),
                new Pose(x - fx + lx, y - fy + ly)
        );
    }

    /**Returns a list of corners that the robot can safely drive to. Sorted by proximity to robot.
     * Corners refer to the corners of collision boxes that are moved a safe distance away*/
    private List<Pose> possibleCorners(int j, Pose startPose, Interpolator interpolator){
        if(j < 0){
            return null;
        }

        Pose[] corners = Constants.SAFE_COLLISIONS[j].getCorners();

        List<Pose> poses = new ArrayList<>();
        //? find all corners on this collision that the robot can safely drive to and that the robot is not on
        for(int i = 0; i < corners.length; i++){
            if(!corners[i].equals(startPose) && (collisionInPath(Paths.line(startPose, corners[i]).heading(interpolator), interpolator) < 0)){
                poses.add(corners[i]);
            }
        }
        poses.sort(Comparator.comparingDouble(p -> p.distance(startPose)));
        return poses;
    }

    private double lineLength(Pose startPose, Pose middlePose, Pose endPose){
        double startLength = Math.hypot(startPose.x() - middlePose.x(), startPose.y() - middlePose.y());
        double endLength = Math.hypot(middlePose.x() - endPose.x(), middlePose.y() - endPose.y());
        return startLength + endLength;
    }

    private Path pathify(List<Pose> poses, Interpolator interpolator){
        List<Path> curveList = new ArrayList<Path>();
        for(int i = 1; i < poses.size()-1; i++){
            Pose[] curves = makeCurvy(poses.get(i-1), poses.get(i), poses.get(i+1));
            curveList.add(Paths.curve(curves[0], curves[1], curves[2]));
        }

        List<Path> pathList = new ArrayList<Path>();
        Pose start = poses.get(0);
        for(int k = 0; k < curveList.size(); k++){
            pathList.add(Paths.line(start, curveList.get(k).curve.startPoint().toPose()).heading(interpolator));
            pathList.add(curveList.get(k));
            start = curveList.get(k).curve.endPoint().toPose();
        }
        pathList.add(Paths.line(start, poses.get(poses.size()-1)).heading(interpolator));

        return combinePaths(pathList, interpolator);
    }

    private Path combinePaths(List<Path> paths, Interpolator interpolator){
        return Paths.path(paths.toArray(new Path[0])).heading(interpolator);
    }

    /**Returns the total distance in inches between each point in a non-null list of poses with a size greater than 1.*/
    private double getDistanceOfPoses(List<Pose> poses){
        double sum = 0.0;
        for(int i = 0; i < poses.size()-1; i++){
            sum += poses.get(i).distance(poses.get(i+1));
        }

        return sum;
    }

    private Pose[] makeCurvy(Pose previous, Pose mid, Pose next){
        double inX = mid.x() - previous.x();
        double inY = mid.y() - previous.y();
        double outX = next.x() - mid.x();
        double outY = next.y() - mid.y();
        double inLength = Math.hypot(inX, inY);
        double outLength = Math.hypot(outX, outY);

        double inDirX = inX/inLength;
        double inDirY = inY/inLength;
        double outDirX = outX/outLength;
        double outDirY = outY/outLength;

        double roundDistance = Math.min(Constants.MAX_CURVE_DIS, Math.min(0.4 * inLength, 0.4 * outLength));

        return new Pose[]{
                new Pose(mid.x()-inDirX*roundDistance, mid.y() - inDirY*roundDistance),
                mid,
                new Pose(mid.x()+outDirX*roundDistance, mid.y() + outDirY*roundDistance)
        };
    }


    /* ---------- Pose and heading ---------- */

    /** getPose() comes from PedroSubsystem and returns follower.pose(). */
    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    /**Returns a value 0 to 2PI*/
    public double getHeadingRadians() {
        return follower.pose().heading();
    }

    /**Returns a value 0 to 360*/
    public double getHeadingDegrees() {
        return Math.toDegrees(getHeadingRadians());
    }

    /**Returns a value -180 to 180*/
    public double getNormalHeadingDegrees(){
        return normalizeDegrees(Math.toDegrees(getHeadingRadians()));
    }

    /**Returns a value -PI to PI*/
    public double getNormalHeadingRadians(){
        return normalizeRadians(getHeadingRadians());
    }

    /**Field Relative velocity*/
    public double getXVelocity(){
        return follower.velocity().vx;
    }

    /**Field Relative velocity*/
    public double getYVelocity(){
        return follower.velocity().vy;
    }

    /**Angular Velocity*/
    public double getAngularVelocity(){
        return follower.velocity().omega;
    }

    /**
     * Zeroes the heading in place, keeping the current x/y.
     */
    public void resetHeading() {
        follower.setHeading((MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE)
                ? Math.PI
                : 0.0
        );
    }

    /* ---------- TURNING ---------- */
    /**
     * Starts an in-place turn to an absolute field heading.
     *
     * <p>Pedro 3 has no {@code turnTo}: a turn is a hold of the current position
     * with a different heading.
     */
    public void turnTo(double headingRadians) {
        Pose current = follower.pose();
        follower.hold(new Pose(current.x(), current.y(), Angle.normalize(headingRadians)));
    }

    public void faceTowards(Pose p){
        turnTo(getFaceRadians(p));
    }

    public double getFaceRadians(Pose p){
        double opposite = p.x() - getPose().x();
        double adjacent = p.y() - getPose().y();

        return Math.atan2(adjacent, opposite);
    }
    /** Starts an in-place turn of {@code deltaRadians} from where the robot is now. */
    public void turnBy(double deltaRadians) {
        turnTo(getHeadingRadians() + deltaRadians);
    }

    /** True while a commanded turn or end-of-path hold has not yet settled. */
    public boolean isTurning() {
        return follower.holding() && follower.isBusy();
    }


    /* ---------- Overloads ---------- */
    //?AutoRoute overloads
    public Path autoRoute(Pose p) throws NullPointerException{
        return autoRoute(getPose(), p);
    }
    public Path autoRoute(Pose p, Interpolator interpolator) throws NullPointerException{
        return autoRoute(getPose(), p, interpolator);
    }
    public Path autoRoute(Supplier<Pose> p) throws NullPointerException{
        return autoRoute(getPose(), p.get());
    }
    public Path autoRoute(Supplier<Pose> p, Interpolator interpolator) throws NullPointerException{
        return autoRoute(getPose(), p.get(), interpolator);
    }
    public Path autoRoute(Pose startPose, Pose endPose){
        return autoRoute(startPose, endPose, Interpolator.tangent);
    }

    //other overloads


    /* ---------- DEAD? CODE ---------- */
    /**DO NOT USE, OLD CODE, MAYBE USEFUL IF CHANGED*/
    private Pose findCorner(int j, Pose startPose, Pose endPose, Interpolator interpolator) {
        List<Pose> poses = possibleCorners(j, startPose, interpolator);

        if(poses == null || poses.isEmpty())
            return null;

        //?find any routes that don't collide again and return the shortest one
        List<Pose> noCollisions = new ArrayList<>();
        for (int k = 0; k < poses.size(); k++){
            if(collisionInPath(Paths.line(poses.get(k), endPose), interpolator) < 0){
                noCollisions.add(poses.get(k));
            }
        }
        noCollisions.sort(Comparator.comparingDouble(p -> lineLength(startPose, p, endPose)));
        if(!noCollisions.isEmpty()) {
            return noCollisions.get(0);
        }
        //?

        return null;
    }
}
