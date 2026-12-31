package org.firstinspires.ftc.team2844global;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.team2844global.collision.CollisionBox;

//TODO Split math into separate classes to simplify sharing between bots
@Config
@Configurable
public class GlobalConstants {
    /* ---------- No ---------- */
    public static final double NO_TIME = -1.0;

    /* ---------- MATH CONSTANTS ---------- */
    /** Multiply to turn radians per second into rotations per minute, divide to get the opposite*/
    public static final double RAD_PS_TO_RPM = 30.0 / Math.PI;
    /** Multiply to turn meters to inches, and divide to get inches to meters*/
    public static final double METERS_TO_INCHES = 39.3701;


    /* ---------- FIELD CONSTANTS ----------- */
    public static final double CELL_HEIGHT = 53.5;

    public static double BLUE_AUDIENCE_X = 88.75;
    public static double BLUE_AUDIENCE_Y = 53.0;
    public static double BLUE_BACK_X = 84.75;
    public static double BLUE_BACK_Y = 91.0;
    public static double RED_AUDIENCE_X = 55.25;
    public static double RED_AUDIENCE_Y = 53.0;
    public static double RED_BACK_X = 59.25;
    public static double RED_BACK_Y = 91.0;


    /* ---------- ID CONSTANTS ---------- */
    public static final int BLUE_AUDIENCE = 0;
    public static final int BLUE_BACK = 1;
    public static final int RED_AUDIENCE = 2;
    public static final int RED_BACK = 3;

    //? Object IDs
    public static final int POLLEN = 1;
    public static final int BLUE_NECTAR = 2;
    public static final int RED_NECTAR = 3;

    public static final int BLUE_ALLIANCE = 0;
    public static final int RED_ALLIANCE = 2;

    public static final int AUDIENCE_SIDE = 0;
    public static final int BACK_SIDE = 1;

    /* ---------- MISSING INFO ---------- */
    public static final double NO_HEADING = -999;
    public static final double NO_POS = -999;
    public static final double NO_DIS = -999;
    public static final double NO_LL = -999;
    public static final int NO_TARGET = -1;
    public static final int NO_ALLIANCE = -1;
    public static final double TOO_SLOW = -999;
    public static final double TOO_FAST = 999;

    /* ---------- COLLISIONS ---------- */

    public static final int DEFAULT_DEPTH = 8;

    // Corners go counterclockwise.
    public static final CollisionBox BLUE_HIVE_COLLISION = new CollisionBox(
            new Pose(94.73, 52.525),
            new Pose(96.73, 52.525),
            new Pose(96.73, 91.475),
            new Pose(94.73, 91.475)
    );

    public static final CollisionBox RED_HIVE_COLLISION = new CollisionBox(
            new Pose(47.27, 52.525),
            new Pose(49.27, 52.525),
            new Pose(49.27, 91.475),
            new Pose(47.27, 91.475)
    );

    //blue y flower: blue alliance wall, centered at y = 96
    public static final CollisionBox BLUE_YFLOWER_COLLISION = new CollisionBox(
            new Pose(139.0, 93.0),
            new Pose(144.0, 93.0),
            new Pose(144.0, 99.0),
            new Pose(139.0, 99.0)
    );

    //blue x flower: audience wall, centered at x = 96
    public static final CollisionBox BLUE_XFLOWER_COLLISION = new CollisionBox(
            new Pose(93.0, 0.0),
            new Pose(99.0, 0.0),
            new Pose(99.0, 5.0),
            new Pose(93.0, 5.0)
    );

    //red y flower: red alliance wall, centered at y = 48
    public static final CollisionBox RED_YFLOWER_COLLISION = new CollisionBox(
            new Pose(0.0, 45.0),
            new Pose(5.0, 45.0),
            new Pose(5.0, 51.0),
            new Pose(0.0, 51.0)
    );

    //red x flower: back wall, centered at x = 48
    public static final CollisionBox RED_XFLOWER_COLLISION = new CollisionBox(
            new Pose(45.0, 139.0),
            new Pose(51.0, 139.0),
            new Pose(51.0, 144.0),
            new Pose(45.0, 144.0)
    );

    public static final CollisionBox[] COLLISIONS = new CollisionBox[]{
            BLUE_HIVE_COLLISION,
            BLUE_XFLOWER_COLLISION,
            BLUE_YFLOWER_COLLISION,
            RED_HIVE_COLLISION,
            RED_XFLOWER_COLLISION,
            RED_YFLOWER_COLLISION
    };

    public static final double FIELD_SIZE = 144.0;
    /**How thick each wall collision box is. The boxes sit just outside the field, from 0 outwards.*/
    public static final double WALL_THICKNESS = 2.0;

    //audience wall: along the bottom, y = 0
    public static final CollisionBox AUDIENCE_WALL_COLLISION = new CollisionBox(
            new Pose(-WALL_THICKNESS, -WALL_THICKNESS),
            new Pose(FIELD_SIZE + WALL_THICKNESS, -WALL_THICKNESS),
            new Pose(FIELD_SIZE + WALL_THICKNESS, 0.0),
            new Pose(-WALL_THICKNESS, 0.0)
    );

    //blue alliance wall: along the right, x = 144
    public static final CollisionBox BLUE_WALL_COLLISION = new CollisionBox(
            new Pose(FIELD_SIZE, -WALL_THICKNESS),
            new Pose(FIELD_SIZE + WALL_THICKNESS, -WALL_THICKNESS),
            new Pose(FIELD_SIZE + WALL_THICKNESS, FIELD_SIZE + WALL_THICKNESS),
            new Pose(FIELD_SIZE, FIELD_SIZE + WALL_THICKNESS)
    );

    //back wall: along the top, y = 144
    public static final CollisionBox BACK_WALL_COLLISION = new CollisionBox(
            new Pose(-WALL_THICKNESS, FIELD_SIZE),
            new Pose(FIELD_SIZE + WALL_THICKNESS, FIELD_SIZE),
            new Pose(FIELD_SIZE + WALL_THICKNESS, FIELD_SIZE + WALL_THICKNESS),
            new Pose(-WALL_THICKNESS, FIELD_SIZE + WALL_THICKNESS)
    );

    //red alliance wall: along the left, x = 0
    public static final CollisionBox RED_WALL_COLLISION = new CollisionBox(
            new Pose(-WALL_THICKNESS, -WALL_THICKNESS),
            new Pose(0.0, -WALL_THICKNESS),
            new Pose(0.0, FIELD_SIZE + WALL_THICKNESS),
            new Pose(-WALL_THICKNESS, FIELD_SIZE + WALL_THICKNESS)
    );

    public static final CollisionBox[] WALL_COLLISIONS = new CollisionBox[]{
            AUDIENCE_WALL_COLLISION,
            BLUE_WALL_COLLISION,
            BACK_WALL_COLLISION,
            RED_WALL_COLLISION
    };

    /**Every obstacle and every wall: COLLISIONS first, then WALL_COLLISIONS.*/
    public static final CollisionBox[] ALL_COLLISIONS = combine(COLLISIONS, WALL_COLLISIONS);

    private static CollisionBox[] combine(CollisionBox[] first, CollisionBox[] second){
        CollisionBox[] all = new CollisionBox[first.length + second.length];
        System.arraycopy(first, 0, all, 0, first.length);
        System.arraycopy(second, 0, all, first.length, second.length);
        return all;
    }

    /* ---------- HOT ZONES ---------- */
    //? Places on the field where the teleop automatically shoots (like the shoot button is held).
    //? HOW TO CHANGE THEM:
    //?  - Write every corner in BLUE field coordinates (Pedro, 0-144). Red is mirrored automatically
    //?    with AutoPaths.RED, the same mirror the autos use, so never write red coords by hand.
    //?  - Corners go in order around the shape (clockwise or counterclockwise, not criss-crossed).
    //?  - Shapes must be convex (no dents), because CollisionBox.contains() only works for convex shapes.
    //?  - Any number of corners works.
    //?  - The check uses the robot CENTER (the Pedro pose), not the whole robot box.
    //?  - Turn on the Panels field to see them drawn in yellow while you drive.
    //?  - Every zone also needs its hive side in HOT_ZONE_SIDES (same index), so only the
    //?    tipped up hive's zone is active (see HotZones.isActive).
    //!    DO NOT ADD HOT ZONES
    /**Blue's back-side lane in front of the blue hive's back face, opening toward the back wall.
     * Mirrors to red's audience-side lane in front of the red hive.
     * <p>What is grounded and what isn't:
     * <br>- y of the hive end = the back face of BLUE_HIVE_COLLISION (91.475),
     *   so the zone starts right where the hive stops (was 91.5 off the map).
     * <br>- y of the far end = the back wall, FIELD_SIZE (144).
     * <br>- the 4 x values (76, 96, 126, 25) are still ROUGH numbers from the annotated map.
     *   Nothing in GlobalConstants describes the lane edges (the hive box is only 2 in wide), so they can't be derived.*/
    //TODO Define hot zones: measure the lane edges (the 4 x values) on the real field and set them
    public static final Pose[] BACK_HOT_ZONE = new Pose[]{
            new Pose(76.0, 91.475),   //hive end, field center side
            new Pose(96.0, 91.475),   //hive end, alliance wall side
            new Pose(126.0, FIELD_SIZE), //back wall, alliance wall side
            new Pose(25.0, FIELD_SIZE)   //back wall, far side
    };
    /**Blue's audience-side lane in front of the blue hive's audience face, opening toward the audience wall.
     * Mirrors to red's back-side lane in front of the red hive.
     * <p>The hive end is the audience face of BLUE_HIVE_COLLISION (52.525) and the far end is the audience wall (0).
     * The 4 x values are the same ROUGH numbers as BACK_HOT_ZONE.*/
    public static final Pose[] FRONT_HOT_ZONE = new Pose[]{
            new Pose(76.0, 52.525),   //hive end, field center side
            new Pose(96.0, 52.525),   //hive end, alliance wall side
            new Pose(126.0, 0.0), //audience wall, alliance wall side
            new Pose(25.0, 0.0)   //audience wall, far side
    };
    /**Every hot zone, in BLUE coordinates. Ordered for blue sides (AUDIENCE_SIDE = 0, BACK_SIDE = 1), reverse for red.*/
    public static final Pose[][] HOT_ZONES = new Pose[][]{
            FRONT_HOT_ZONE,
            BACK_HOT_ZONE
    };
    /**Which hive side each zone in HOT_ZONES faces (AUDIENCE_SIDE or BACK_SIDE).
     * Same index as HOT_ZONES. A zone is only active while that side of the hive is the tipped up one.
     * <p>Works for both alliances, because HotZones.forAlliance() reverses the zones for red.
     * <p>Use NO_TARGET for a zone that doesn't face a hive (always active).*/
    public static final int[] HOT_ZONE_SIDES = new int[]{
            AUDIENCE_SIDE, //FRONT_HOT_ZONE
            BACK_SIDE //BACK_HOT_ZONE
    };

    /* COLORS */
    public static final double OFF = 0.00;
    public static final double RED = 0.28;
    public static final double ORANGE = 0.33;
    public static final double YELLOW = 0.39;
    public static final double SAGE = 0.44;
    public static final double GREEN = 0.50;
    public static final double AZURE = 0.56;
    public static final double BLUE = 0.61;
    public static final double INDIGO = 0.67;
    public static final double VIOLET = 0.72;
    public static final double WHITE = 1.00;

    /* ---------- VISION ---------- */
    //?BLUE
    public static double MIN_BLUE_Y = 16;
    public static  double MIN_BLUE_Cr = 0;
    public static  double MIN_BLUE_Cb = 155;
    public static  double MAX_BLUE_Y = 255;
    public static  double MAX_BLUE_Cr = 127;
    public static  double MAX_BLUE_Cb = 255;


    //!RED
    public static double MIN_RED_Y = 32;
    public static double MIN_RED_Cr = 176;
    public static double MIN_RED_Cb = 0;
    public static double MAX_RED_Y = 255;
    public static double MAX_RED_Cr = 255;
    public static double MAX_RED_Cb = 132;


    //-YELLOW
    public static double MIN_YELLOW_Y = 32;
    public static double MIN_YELLOW_Cr = 128;
    public static double MIN_YELLOW_Cb = 0;
    public static double MAX_YELLOW_Y = 255;
    public static double MAX_YELLOW_Cr = 170;
    public static double MAX_YELLOW_Cb = 120;
}
