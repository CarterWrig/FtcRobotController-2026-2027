package org.firstinspires.ftc.team2844.helpers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;

import com.pedropathing.math.Pose;

import org.junit.Test;

/**Desk checks for the shoot while moving math (issue #21). Run with: gradlew :Team2844_Season2026:testDebugUnitTest*/
public class ShootWhileMovingTest {
    private static final double EPS = 1e-9;
    private static final Pose TARGET = new Pose(130.0, 130.0);
    private static final Pose ROBOT = new Pose(70.0, 70.0);

    @Test
    public void standingStillAimsAtRealTarget(){
        //?odometry noise under minSpeed should not move the aim
        assertSame(TARGET, ShootWhileMoving.virtualTarget(TARGET, 1.0, -1.0, 0.5, 1.0, 2.0));
    }

    @Test
    public void invalidTimeAimsAtRealTarget(){
        assertSame(TARGET, ShootWhileMoving.virtualTarget(TARGET, 40.0, 0.0, -1.0, 1.0, 2.0)); //NO_TIME
        assertSame(TARGET, ShootWhileMoving.virtualTarget(TARGET, 40.0, 0.0, 0.0, 1.0, 2.0));
    }

    @Test
    public void offsetIsOppositeToVelocity(){
        //?driving +x at 40 in/s with a 0.5 s flight drifts the ball 20 in toward +x, so aim 20 in toward -x
        Pose aim = ShootWhileMoving.virtualTarget(TARGET, 40.0, -10.0, 0.5, 1.0, 2.0);
        assertEquals(110.0, aim.x(), EPS);
        assertEquals(135.0, aim.y(), EPS);
    }

    @Test
    public void scaleMultipliesTheOffset(){
        Pose aim = ShootWhileMoving.virtualTarget(TARGET, 40.0, 0.0, 0.5, 0.5, 2.0);
        assertEquals(120.0, aim.x(), EPS);
        assertEquals(130.0, aim.y(), EPS);
    }

    @Test
    public void ballDriftLandsInRealTarget(){
        //?the whole point: shooting at the virtual target from a moving robot puts the ball in the real target.
        //?Ball ground position after t = robot + (aim - robot) + v*t (it covers the virtual distance in t, plus the drift)
        double vx = 25.0, vy = 35.0, t = 1.1;
        Pose aim = ShootWhileMoving.virtualTarget(TARGET, vx, vy, t, 1.0, 2.0);
        assertEquals(TARGET.x(), aim.x() + vx*t, EPS);
        assertEquals(TARGET.y(), aim.y() + vy*t, EPS);
    }

    @Test
    public void constantTimeSolveMatchesOnePass(){
        Pose aim = ShootWhileMoving.solve(ROBOT, TARGET, 30.0, 0.0, d -> 0.5, 3, 1.0, 2.0);
        assertEquals(115.0, aim.x(), EPS);
        assertEquals(130.0, aim.y(), EPS);
    }

    @Test
    public void solveConvergesWhenTimeDependsOnDistance(){
        //?time of flight = distance / 60 in/s. The answer must agree with its own distance
        double speed = 60.0, vx = -20.0, vy = 15.0;
        Pose aim = ShootWhileMoving.solve(ROBOT, TARGET, vx, vy, d -> d/speed, 20, 1.0, 2.0);
        double t = ShootWhileMoving.distance(ROBOT, aim)/speed;
        assertEquals(TARGET.x() - vx*t, aim.x(), 1e-6);
        assertEquals(TARGET.y() - vy*t, aim.y(), 1e-6);
    }

    @Test
    public void solveKeepsLastGoodAnswerWhenShotBecomesImpossible(){
        //?first pass works (0.5 s), the virtual target is then out of range (NO_TIME), so keep the first answer
        Pose aim = ShootWhileMoving.solve(ROBOT, TARGET, 30.0, 0.0,
                d -> (d == ShootWhileMoving.distance(ROBOT, TARGET)) ? 0.5 : -1.0, 3, 1.0, 2.0);
        assertEquals(115.0, aim.x(), EPS);
        assertEquals(130.0, aim.y(), EPS);
    }

    @Test
    public void solveReturnsRealTargetWhenNoShot(){
        assertSame(TARGET, ShootWhileMoving.solve(ROBOT, TARGET, 30.0, 0.0, d -> -1.0, 3, 1.0, 2.0));
    }
}
