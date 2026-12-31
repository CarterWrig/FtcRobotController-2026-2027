package org.firstinspires.ftc.team2844.helpers;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.team2844.autos.AutoPaths;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.collision.CollisionBox;

import java.util.ArrayList;

/**
 * Hot Zones are areas of the field where the teleop shoots on its own.
 * <p>The corners live in GlobalConstants.HOT_ZONES and are written in BLUE coordinates only.
 * This class turns them into CollisionBoxes for whichever alliance we are, mirroring red
 * through AutoPaths.getField(alliance) so it always matches how the autos mirror.
 * <p>Build the zones ONCE (after MatchInfo.changeAlliance) and keep the array,
 * don't rebuild them every loop.
 * <p>Only the zone in front of the tipped up side of the hive is ACTIVE (isActive). The side comes from
 * MatchInfo.activeSide, which LimelightSubsystem sets. When the Limelight doesn't know,
 * Constants.HOT_ZONES_ALL_ACTIVE_WITHOUT_LIMELIGHT decides. This class never touches hardware.
 * <p>Each zone also has a BUFFER (buffersFor) around it, where the turret starts tracking but the robot doesn't shoot.
 */
public final class HotZones {
    private HotZones(){}

    /**
     * Builds every hot zone for the given alliance.
     * @param alliance GlobalConstants.BLUE_ALLIANCE or GlobalConstants.RED_ALLIANCE
     * @return one CollisionBox per zone in GlobalConstants.HOT_ZONES,
     * !reversed and points are mirrored for red so forAlliance(...)[GlobalConstants.BACK_SIDE] works
     */
    public static CollisionBox[] forAlliance(int alliance){
        PoseFactory f = AutoPaths.getField(alliance);
        CollisionBox[] zones = new CollisionBox[GlobalConstants.HOT_ZONES.length];

        for(int i = 0; i < GlobalConstants.HOT_ZONES.length; i++){
            Pose[] blueCorners = GlobalConstants.HOT_ZONES[i];
            Pose[] corners = new Pose[blueCorners.length];
            for(int j = 0; j < blueCorners.length; j++){
                //?heading doesn't matter for a zone, the factory just needs one
                corners[j] = f.of(blueCorners[j].x(), blueCorners[j].y(), 0.0);
            }
            zones[i] = new CollisionBox(corners);
        }
        if(alliance == GlobalConstants.RED_ALLIANCE){
            CollisionBox[] reversed = new CollisionBox[zones.length];
            for(int i = zones.length-1; i >= 0; i--){
                reversed[zones.length-1-i] = zones[i];
            }
            zones = reversed;
        }
        return zones;
    }

    /**
     * @param zones zones from forAlliance(...)
     * @param pose the robot pose (only x and y are used, the robot center)
     * @return the index of the first zone the robot is in, or -1 if it isn't in one
     */
    public static int zoneAt(CollisionBox[] zones, Pose pose){
        for(int i = 0; i < zones.length; i++){
            if(zones[i].contains(pose)){
                return i;
            }
        }
        return -1;
    }

    /**True if the robot center is inside any of the zones (touching the edge counts).*/
    public static boolean inHotZone(CollisionBox[] zones, Pose pose){
        return zoneAt(zones, pose) >= 0;
    }

    /**
     * Builds the buffer zone around each hot zone: the same shape pushed out by Constants.HOT_ZONE_BUFFER on every side.
     * <p>Each edge is moved straight out by the buffer and the new corners are where the moved edges meet,
     * so the result is still convex with its corners in the same order. A buffer of 0 gives the same shape back.
     * @param zones zones from forAlliance(...)
     * @return one buffer per zone, same indices as zones. The hot zone itself is inside its buffer.
     */
    public static CollisionBox[] buffersFor(CollisionBox[] zones){
        CollisionBox[] buffers = new CollisionBox[zones.length];
        for(int i = 0; i < zones.length; i++){
            buffers[i] = grow(zones[i], Constants.HOT_ZONE_BUFFER);
        }
        return buffers;
    }

    /**Pushes every edge of a convex shape out by distance (inches). Works for clockwise and counterclockwise corners.*/
    static CollisionBox grow(CollisionBox zone, double distance){
        Pose[] c = zone.getCorners();
        int n = c.length;

        //?signed area: positive = counterclockwise, so "out" is to the right of each edge, otherwise to the left
        double area = 0.0;
        for(int i = 0; i < n; i++){
            Pose a = c[i];
            Pose b = c[(i + 1) % n];
            area += a.x() * b.y() - b.x() * a.y();
        }
        double outSign = (area >= 0.0)? 1.0: -1.0;

        //?outward unit normal of edge i (from corner i to corner i+1)
        double[] nx = new double[n];
        double[] ny = new double[n];
        for(int i = 0; i < n; i++){
            Pose a = c[i];
            Pose b = c[(i + 1) % n];
            double len = Math.hypot(b.x() - a.x(), b.y() - a.y());
            nx[i] = outSign * (b.y() - a.y()) / len;
            ny[i] = outSign * -(b.x() - a.x()) / len;
        }

        //?corner i sits between edge i-1 and edge i. Moving both edges out by distance moves the corner
        //? along the sum of the two normals, scaled so it lands on both moved edges: distance * (n1 + n2) / (1 + n1 . n2)
        Pose[] grown = new Pose[n];
        for(int i = 0; i < n; i++){
            int prev = (i - 1 + n) % n;
            double sumX = nx[prev] + nx[i];
            double sumY = ny[prev] + ny[i];
            double scale = distance / (1.0 + nx[prev] * nx[i] + ny[prev] * ny[i]);
            grown[i] = new Pose(c[i].x() + sumX * scale, c[i].y() + sumY * scale);
        }
        return new CollisionBox(grown);
    }

    /**
     * Which hive side zone zoneIndex faces.
     * <p>Same for both alliances: forAlliance() already reverses the zones for red, so index AUDIENCE_SIDE is always
     * the audience side zone and index BACK_SIDE is always the back side zone. !Don't swap for red here too.
     * @return GlobalConstants.AUDIENCE_SIDE, BACK_SIDE, or NO_TARGET if the zone doesn't face a hive
     */
    public static int sideFor(int zoneIndex){
        return GlobalConstants.HOT_ZONE_SIDES[zoneIndex];
    }

    /**
     * True if zone zoneIndex (an index into the array from forAlliance) is active right now.
     * <p>Active = it faces the tipped up side of the hive (MatchInfo.activeSide, from the Limelight).
     * If the Limelight doesn't know (activeSide is NO_TARGET), Constants.HOT_ZONES_ALL_ACTIVE_WITHOUT_LIMELIGHT decides.
     * Zones that don't face a hive are always active.
     */
    public static boolean isActive(int zoneIndex){
        int side = sideFor(zoneIndex);
        if(side == GlobalConstants.NO_TARGET){
            return true;
        }
        if(MatchInfo.activeSide == GlobalConstants.NO_TARGET){
            return Constants.HOT_ZONES_ALL_ACTIVE_WITHOUT_LIMELIGHT;
        }
        return side == MatchInfo.activeSide;
    }

    /**
     * True if the robot center is inside an ACTIVE zone (touching the edge counts).
     * <p>Also works with the buffers from buffersFor(...), since they keep the same indices.
     * @param zones zones from forAlliance(...) or buffersFor(...)
     */
    public static boolean inActiveZone(CollisionBox[] zones, Pose pose){
        for(int i = 0; i < zones.length; i++){
            if(isActive(i) && zones[i].contains(pose)){
                return true;
            }
        }
        return false;
    }

    /**
     * Only the zones that are active right now. Re-check it every time, it changes when the hive tips.
     * <p>For auto ball picking: balls in an active zone are worth more.
     * !The indices DON'T match GlobalConstants.HOT_ZONES, so don't pass the result to isActive/inActiveZone.
     * @param zones zones from forAlliance(...)
     */
    public static CollisionBox[] activeZones(CollisionBox[] zones){
        ArrayList<CollisionBox> active = new ArrayList<>();
        for(int i = 0; i < zones.length; i++){
            if(isActive(i)){
                active.add(zones[i]);
            }
        }
        return active.toArray(new CollisionBox[0]);
    }
}
