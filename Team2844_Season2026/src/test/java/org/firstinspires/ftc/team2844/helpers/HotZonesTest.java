package org.firstinspires.ftc.team2844.helpers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.collision.CollisionBox;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**Desktop tests for HotZones: buffers, active zones, and the red side swap. No hardware needed.*/
public class HotZonesTest {
    private static final double EPS = 1e-9;
    private double savedBuffer;
    private boolean savedFallback;

    @Before
    public void setUp(){
        savedBuffer = Constants.HOT_ZONE_BUFFER;
        savedFallback = Constants.HOT_ZONES_ALL_ACTIVE_WITHOUT_LIMELIGHT;
        MatchInfo.reset();
    }

    @After
    public void tearDown(){
        Constants.HOT_ZONE_BUFFER = savedBuffer;
        Constants.HOT_ZONES_ALL_ACTIVE_WITHOUT_LIMELIGHT = savedFallback;
        MatchInfo.reset();
    }

    private static CollisionBox square(boolean counterclockwise){
        Pose[] ccw = {new Pose(0, 0), new Pose(10, 0), new Pose(10, 10), new Pose(0, 10)};
        Pose[] cw = {new Pose(0, 0), new Pose(0, 10), new Pose(10, 10), new Pose(10, 0)};
        return new CollisionBox(counterclockwise? ccw: cw);
    }

    private static void assertCorner(Pose p, double x, double y){
        assertEquals(x, p.x(), EPS);
        assertEquals(y, p.y(), EPS);
    }

    @Test
    public void bufferGrowsSquareBothWindings(){
        Constants.HOT_ZONE_BUFFER = 2.0;
        for(boolean ccw : new boolean[]{true, false}){
            CollisionBox[] buffers = HotZones.buffersFor(new CollisionBox[]{square(ccw)});
            assertEquals(1, buffers.length);
            Pose[] c = buffers[0].getCorners();
            assertEquals(4, c.length);
            //same order as the input, each corner pushed 2 out in x and y
            assertCorner(c[0], -2, -2);
            assertCorner(c[2], 12, 12);
            if(ccw){
                assertCorner(c[1], 12, -2);
                assertCorner(c[3], -2, 12);
            } else {
                assertCorner(c[1], -2, 12);
                assertCorner(c[3], 12, -2);
            }
            assertTrue(buffers[0].contains(new Pose(-1.9, 5)));
            assertFalse(buffers[0].contains(new Pose(-2.1, 5)));
        }
    }

    @Test
    public void bufferKeepsEdgeDistanceOnSlantedZone(){
        Constants.HOT_ZONE_BUFFER = 3.0;
        CollisionBox lane = new CollisionBox(Constants.LANE_HOT_ZONE);
        CollisionBox buffer = HotZones.buffersFor(new CollisionBox[]{lane})[0];
        Pose[] z = lane.getCorners();
        Pose[] b = buffer.getCorners();
        //every buffer edge is exactly HOT_ZONE_BUFFER away from the matching zone corners
        for(int i = 0; i < b.length; i++){
            Pose a = b[i];
            Pose c = b[(i + 1) % b.length];
            double len = Math.hypot(c.x() - a.x(), c.y() - a.y());
            for(Pose corner : new Pose[]{z[i], z[(i + 1) % z.length]}){
                double dist = Math.abs((c.x() - a.x()) * (corner.y() - a.y()) - (c.y() - a.y()) * (corner.x() - a.x())) / len;
                assertEquals(3.0, dist, 1e-6);
            }
        }
        //the zone sits inside its buffer
        for(Pose corner : z){
            assertTrue(buffer.contains(corner));
        }
    }

    @Test
    public void zeroBufferIsSameShape(){
        Constants.HOT_ZONE_BUFFER = 0.0;
        Pose[] c = HotZones.buffersFor(new CollisionBox[]{square(true)})[0].getCorners();
        assertCorner(c[0], 0, 0);
        assertCorner(c[2], 10, 10);
    }

    @Test
    public void redSwapsSides(){
        assertEquals(GlobalConstants.BACK_SIDE, HotZones.sideFor(0, GlobalConstants.BLUE_ALLIANCE));
        assertEquals(GlobalConstants.AUDIENCE_SIDE, HotZones.sideFor(0, GlobalConstants.RED_ALLIANCE));
        //and the red zone really is on the audience half of the field
        CollisionBox red = HotZones.forAlliance(GlobalConstants.RED_ALLIANCE)[0];
        for(Pose corner : red.getCorners()){
            assertTrue(corner.y() < 72.0);
        }
    }

    @Test
    public void inActiveZoneFollowsLimelight(){
        MatchInfo.changeAlliance(GlobalConstants.BLUE_ALLIANCE);
        CollisionBox[] zones = HotZones.forAlliance(GlobalConstants.BLUE_ALLIANCE);
        Pose inLane = new Pose(86, 110);
        Pose outside = new Pose(86, 60);

        //Limelight doesn't know: the fallback flag decides
        Constants.HOT_ZONES_ALL_ACTIVE_WITHOUT_LIMELIGHT = true;
        assertTrue(HotZones.inActiveZone(zones, inLane));
        assertEquals(1, HotZones.activeZones(zones).length);
        Constants.HOT_ZONES_ALL_ACTIVE_WITHOUT_LIMELIGHT = false;
        assertFalse(HotZones.inActiveZone(zones, inLane));
        assertEquals(0, HotZones.activeZones(zones).length);

        //back side up: the back lane is active
        MatchInfo.activeSide = GlobalConstants.BACK_SIDE;
        assertTrue(HotZones.inActiveZone(zones, inLane));
        assertFalse(HotZones.inActiveZone(zones, outside));

        //audience side up: the back lane is off
        MatchInfo.activeSide = GlobalConstants.AUDIENCE_SIDE;
        assertFalse(HotZones.inActiveZone(zones, inLane));
        assertEquals(0, HotZones.activeZones(zones).length);

        //red: the same zone faces the audience side
        MatchInfo.changeAlliance(GlobalConstants.RED_ALLIANCE);
        CollisionBox[] redZones = HotZones.forAlliance(GlobalConstants.RED_ALLIANCE);
        assertTrue(HotZones.inActiveZone(redZones, new Pose(144 - 86, 144 - 110)));
    }
}
