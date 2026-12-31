package org.firstinspires.ftc.team2844.helpers;

import com.pedropathing.math.Pose;

import java.util.function.DoubleUnaryOperator;

/**
 * The shoot while moving math with no hardware in it, so it can be unit tested on a laptop
 * (see src/test/.../ShootWhileMovingTest). Subsystems and DriveSubsystem call these with the real numbers.
 * <p>Units: inches, inches per second, seconds. Velocities must be FIELD frame (Pedro's follower.velocity() is).
 * <p>!Everything is passed in on purpose (no Constants or GlobalConstants) so the tests don't need the robot classes.
 */
public final class ShootWhileMoving {
    private ShootWhileMoving(){}

    /**
     * Where to aim so a ball shot right now still lands in the real target.
     * <p>The ball keeps the robot's ground velocity, so over its flight it drifts by (velocity * time).
     * Aiming at (target - velocity * time * scale) cancels that drift out.
     * @param target the real target
     * @param vx field x velocity of the robot (in/s)
     * @param vy field y velocity of the robot (in/s)
     * @param timeOfFlight seconds the ball is in the air. 0 or less (like GlobalConstants.NO_TIME) means no offset
     * @param scale Constants.SOTM_VELOCITY_SCALE
     * @param minSpeed below this speed (in/s) the robot counts as still and the real target is returned
     * @return the virtual target, or the real target if still or the time is invalid
     * */
    public static Pose virtualTarget(Pose target, double vx, double vy, double timeOfFlight, double scale, double minSpeed){
        if(timeOfFlight <= 0.0)
            return target;
        if(Math.hypot(vx, vy) < minSpeed)
            return target;

        double lead = timeOfFlight*scale;
        return new Pose(target.x() - vx*lead, target.y() - vy*lead);
    }

    /**
     * Solves for the virtual target. Time of flight depends on distance, and distance depends on where we aim,
     * so it loops: each pass gets the time of flight for the distance to the last answer.
     * <p>If the time of flight is ever invalid (0 or less), it stops and keeps the best answer so far
     * (the real target if it failed on the first pass).
     * @param robot where the robot is (only x and y are used)
     * @param target the real target
     * @param timeOfFlight takes a 2d distance in inches, gives seconds (ShooterSubsystem.getTimeOfFlight(...))
     * @param iterations Constants.SOTM_ITERATIONS
     * */
    public static Pose solve(Pose robot, Pose target, double vx, double vy, DoubleUnaryOperator timeOfFlight,
                             int iterations, double scale, double minSpeed){
        Pose aim = target;
        for(int i = 0; i < iterations; i++){
            double time = timeOfFlight.applyAsDouble(distance(robot, aim));
            //?no valid shot from here, keep the best answer so far
            if(time <= 0.0)
                break;
            aim = virtualTarget(target, vx, vy, time, scale, minSpeed);
        }
        return aim;
    }

    /**2d distance in inches between two points (heading is ignored).*/
    public static double distance(Pose a, Pose b){
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }
}
