package org.firstinspires.ftc.team2844.helpers;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.team2844global.collision.CollisionBox;
import org.firstinspires.ftc.team2844global.PIDF;
import org.firstinspires.ftc.team2844global.GlobalConstants;

@Config
@Configurable
public class Constants {

    /* ---------- VELOCITY PIDS ---------- */
    //TODO PUT REAL PIDS IN
    public static final double NP = 11.3;
    public static final double NI = 0.0;
    public static final double ND = 0.0;
    public static final double NS = 0.0;
    public static final double NV = 1.5;
    public static final PIDF NECTAR_PIDF = new PIDF(NP, NI, ND, NS, NV);


    public static final double PP = 11.3;
    public static final double PI = 0.0;
    public static final double PD = 0.0;
    public static final double PS = 0.0;
    public static final double PV = 1.5;
    public static final PIDF POLLEN_PIDF = new PIDF(PP, PI, PD, PS, PV);


    /* ---------- TURRET CONSTANTS ---------- */
    public static final double MAX_ROTATION = 152.96337;
    public static final double MIN_ROTATION = -180.0;
    public static final double MAX_SERVO_RANGE = 350.0;
    public static double TURRET_THRESHOLD_DEGREES = 1.0;
    public static final double MIN_ENCODER = 0.18;
    public static final double MAX_ENCODER = 3.0;

    private static final double SERVO_TO_GEAR = 2.0;
    private static final double GEAR_TO_TURRET = 176.0/90.0;
    private static final double TOTAL_RATIO = GEAR_TO_TURRET/SERVO_TO_GEAR;
    /**Divide the servo degrees by this number to get the turret degrees.
     * Or multiply turret degrees by this number to get the servo degrees
     */
    //public static final double TURRET_DEGREES_TO_SERVO_DEGREES = TOTAL_RATIO;

    /**Divide the turret degrees by this number to get the encoder degrees.
     * Or multiply encoder degrees by this number to get turret degrees
     */
    //public static final double TURRET_TO_ENCODER = 40.0/176.0;

    /* ---------- SHOOTER CONSTANTS ---------- */
    /**MEASURED IN RPM, MUST BE CONVERTED TO TICKS PER SECOND FOR THE SHOOTER CMD*/
    public static double SHOOTER_IDLE = 800;
    public static double SHOOT_RPM = 4000;
    public static double HOOD_DEFAULT = 0.0625;
    public static final double SHOOTER_RADIUS = 36.0/25.4;


    /* ---------- LIMELIGHT ---------- */
    public static int MAX_RAW_INDEX = 5;
    public static int MAX_MEDIAN_INDEX = 5;
    public static double PITCH_BASE = 0.0; //TODO CHECK THE REAL BASELINE OF THE PITCH (what it returns for rawPitch when looking straight at the tag)
    public static double ROLL_BASE = 0.0;//TODO CHECK THE REAL BASELINE OF THE ROLL (what it returns for rawRoll when looking straight at the tag)
    public static double TIP_THRESHOLD = 5.0;

    /* ---------- IRL ROBOT SIZES ---------- */
    // From the robot CAD, flower ramp up (the start position). With the ramp down the front
    // reaches 11.78 in ahead of the robot centre instead of ROBOT_LENGTH/2 = 8.52 in.
    public static final double ROBOT_WIDTH = 12.83;
    public static final double ROBOT_LENGTH = 17.04;
    public static final double ROBOT_HEIGHT = 17.65;
    public static final double LL_HEIGHT = 17.35; // Limelight window centre above the floor, from the robot CAD


    /* ---------- Set Speeds and Deadbands ---------- */

    // ?----- intake and transfer -----
    public static double INTAKE_SPEED = 1.0;
    public static double OUTTAKE_SPEED = -0.6;
    public static double TRANSFER_SPEED = 0.6;
    public static double FAST_TRANSFER = 1.0;

    public static  double OPEN_GATE = 0.13;
    public static  double CLOSED_GATE = 0.0;
    //TODO, REAL EMPTY TIME
    public static final long EMPTY_TIME = 500;

    public static final double FLOWER_DOWN = 0.0;
    public static final double FLOWER_UP = 0.84;

    // ?----- controller -----
    public static double STICK_DEADBAND = 0.05;

    // ?----- shooter and hood -----
    public static double VEL_RPM_THRESHOLD = 200;
    public static double MAX_HOOD = 0.15;
    public static double MIN_HOOD = 0.0;
    public static double MAX_HOOD_DEGREE = 90.0;
    public static double MIN_HOOD_DEGREE = 60.0;
    public static double EFFICIENCY = 0.85;

    // ?----- driving -----
    public static double TURN_THRESHOLD = Math.toRadians(0.5);
    public static double ANGLE_VEL_THRESHOLD = Math.toRadians(2);
    public static double AUTO_PICKUP_SPEED = 0.5;
    public static double REPATH_THRESHOLD = 1.5;


    /* ---------- SHOOTING WHILE MOVING ---------- */
    //? The ball keeps the robot's ground velocity after it leaves the shooter, so while driving it drifts
    //? by (velocity * time of flight). We aim at a "virtual target" moved the opposite way to cancel it.
    //? See Subsystems.solveVirtualTarget() for the math.
    /**Turns the velocity offset on/off. Off = aim straight at the real target like before.*/
    public static boolean SHOOT_WHILE_MOVING = true;
    /**How many times the virtual target solver loops. Each loop gets closer, 3 is plenty.*/
    public static int SOTM_ITERATIONS = 3;
    /**Multiplier on the velocity offset. 1.0 = straight physics. Lower it if shots lead too far, raise it if they trail.*/
    //TODO tune on the field
    public static double SOTM_VELOCITY_SCALE = 1.0;
    /**Robot speed (in/s) below this counts as standing still, so odometry noise doesn't jitter the turret.*/
    public static double SOTM_MIN_SPEED = 2.0;
    /**true = time of flight comes from the trajectory math in ShooterSubsystem (needs EFFICIENCY to be real).
     * false = use the measured SOTM_TIME_OF_FLIGHT below.
     * <p>!Left false on purpose until EFFICIENCY is measured. Since the underhand change (ball speed halved),
     * the math thinks the ball leaves at ~21 ft/s and picks a 65-83 degree lob, which works out to ~1.0-1.1 s
     * of flight from 3 to 9 ft, and no shot past ~9.5 ft (the lob would need less than MIN_HOOD_DEGREE).*/
    public static boolean SOTM_USE_MODEL_TOF = false;
    /**Measured time of flight in seconds. Film a shot (slow-mo) and count from leaving the shooter to the cell.
     * In measured mode only SOTM_TIME_OF_FLIGHT * SOTM_VELOCITY_SCALE matters, so measure this first, then tune the scale.*/
    //TODO MEASURE THIS, 0.5 is a placeholder (the model above guesses ~1.1 s)
    public static double SOTM_TIME_OF_FLIGHT = 0.5;
    /**Cap on the model's time of flight so a bad model can't throw the aim across the field.
     * Has to be above the real flight time (~1.1 s with the underhand shooter) or it flattens the model.*/
    public static double SOTM_MAX_TIME_OF_FLIGHT = 1.5;


    /* ---------- HOT ZONES ---------- */
    //? Places on the field where the teleop automatically shoots (like the shoot button is held).
    //? HOW TO CHANGE THEM:
    //?  - Write every corner in BLUE field coordinates (Pedro, 0-144). Red is mirrored automatically
    //?    with AutoPaths.RED, the same mirror the autos use, so never write red coords by hand.
    //?  - Corners go in order around the shape (clockwise or counterclockwise, not criss-crossed).
    //?  - Shapes must be convex (no dents), because CollisionBox.contains() only works for convex shapes.
    //?  - Any number of corners works, and you can add more zones to HOT_ZONES.
    //?  - The check uses the robot CENTER (the Pedro pose), not the whole robot box.
    //?  - Turn on the Panels field to see them drawn in yellow while you drive.
    //?  - Every zone also needs its hive side in HOT_ZONE_SIDES (same index), so only the
    //?    tipped up hive's zone is active (see HotZones.isActive).
    /**Blue's back-side lane in front of the blue hive's back face, opening toward the back wall.
     * Mirrors to red's audience-side lane in front of the red hive.
     * <p>What is grounded and what isn't:
     * <br>- y of the hive end = the back face of GlobalConstants.BLUE_HIVE_COLLISION (91.475),
     *   so the zone starts right where the hive stops (was 91.5 off the map).
     * <br>- y of the far end = the back wall, GlobalConstants.FIELD_SIZE (144).
     * <br>- the 4 x values (76, 96, 126, 25) are still ROUGH numbers from the annotated map.
     *   Nothing in GlobalConstants describes the lane edges (the hive box is only 2 in wide), so they can't be derived.*/
    //TODO Define hot zones: measure the lane edges (the 4 x values) on the real field and set them
    public static final Pose[] LANE_HOT_ZONE = new Pose[]{
            new Pose(76.0, 91.475),   //hive end, field center side
            new Pose(96.0, 91.475),   //hive end, alliance wall side
            new Pose(126.0, GlobalConstants.FIELD_SIZE), //back wall, alliance wall side
            new Pose(25.0, GlobalConstants.FIELD_SIZE)   //back wall, far side
    };
    /**Every hot zone, in BLUE coordinates. Add new Pose[] zones here.*/
    public static final Pose[][] HOT_ZONES = new Pose[][]{
            LANE_HOT_ZONE
    };
    /**Which hive side each zone in HOT_ZONES faces, written for BLUE (GlobalConstants.BACK_SIDE or AUDIENCE_SIDE).
     * Same index as HOT_ZONES. A zone is only active while that side of the hive is the tipped up one.
     * <p>!Red is NOT the same side: the AutoPaths.RED mirror flips y, so blue's back-side lane becomes red's
     * audience-side lane. HotZones.sideFor() does that swap, so always write the BLUE side here.
     * <p>Use GlobalConstants.NO_TARGET for a zone that doesn't face a hive (always active).*/
    public static final int[] HOT_ZONE_SIDES = new int[]{
            GlobalConstants.BACK_SIDE //LANE_HOT_ZONE
    };
    /**How far (inches) the buffer zone sticks out past each hot zone. In the buffer the turret starts
     * tracking the target but the robot doesn't shoot yet, so it is already aimed when it enters the zone.*/
    //TODO tune on the field
    public static double HOT_ZONE_BUFFER = 12.0;
    /**What to do when the Limelight hasn't said which hive side is up (not plugged in, tag not seen, just switched sides).
     * true = every zone is active (how it worked before hot zones knew about the hive), false = no zone is active.*/
    public static boolean HOT_ZONES_ALL_ACTIVE_WITHOUT_LIMELIGHT = true;
    /**If auto shooting starts on (operator dpad up toggles it during the match).*/
    public static boolean AUTO_SHOOT_DEFAULT = true;
    /**How close (degrees) the turret has to be to the target before an AUTO shot feeds balls.
     * Bigger than TURRET_THRESHOLD_DEGREES because the turret is always chasing a little while driving.*/
    //TODO tune on the field
    public static double AUTO_SHOOT_AIM_TOLERANCE = 3.0;



    /* ---------- PEDRO PATHING ---------- */
    //TODO Run the Pinpoint and Foresight tuners on the new bot for the real pod offsets, pod directions, and follower gains
    public static final double XPOD_OFFSET = -1.87;
    public static final double YPOD_OFFSET = -7.0;

    /* ---------- AUTO DRIVING ---------- */
    //TODO About 20% of ball spots on our half have no route because they are inside a safety margin. Re-test after the auto route fixes
    public static final double SAFETY_MARGIN = 1.5;
    public static final double MAX_CURVE_DIS = 18.0;
    /**Extra room added to the safe corners so lines between them don't count as touching.*/
    public static final double WAYPOINT_EPSILON = 0.5;
    /**How far the safe corners are pushed out from each obstacle: the reach of the robot box
     * (with safety margin) from its center at any heading, plus WAYPOINT_EPSILON.*/
    public static final double SAFE_OFFSET = Math.hypot(
            ROBOT_LENGTH / 2.0 + SAFETY_MARGIN,
            ROBOT_WIDTH / 2.0 + SAFETY_MARGIN) + WAYPOINT_EPSILON;

    /**
     * Waypoints for driving around each obstacle. SAFE_COLLISIONS[j] goes with GlobalConstants.COLLISIONS[j].
     * <p>Each corner is pushed SAFE_OFFSET out in both x and y. Corners the robot can't reach
     * (closer than SAFE_OFFSET to a wall) are left out, so a flower against a wall only has 2.
     * <p>Only use these as places to aim for. Collision checks should still use GlobalConstants.COLLISIONS.
     */
    public static final CollisionBox[] SAFE_COLLISIONS = makeSafeCollisions(GlobalConstants.COLLISIONS);

    /**Builds SAFE_COLLISIONS. Only works for axis-aligned boxes.*/
    private static CollisionBox[] makeSafeCollisions(CollisionBox[] boxes){
        CollisionBox[] safe = new CollisionBox[boxes.length];
        for(int j = 0; j < boxes.length; j++){
            Pose[] corners = boxes[j].getCorners();

            //center of the box, used to tell which way is "out" for each corner
            double centerX = 0.0;
            double centerY = 0.0;
            for(Pose c : corners){
                centerX += c.x();
                centerY += c.y();
            }
            centerX /= corners.length;
            centerY /= corners.length;

            java.util.List<Pose> safeCorners = new java.util.ArrayList<>();
            for(Pose c : corners){
                double x = c.x() + SAFE_OFFSET * Math.signum(c.x() - centerX);
                double y = c.y() + SAFE_OFFSET * Math.signum(c.y() - centerY);
                boolean reachable = x >= SAFE_OFFSET && x <= GlobalConstants.FIELD_SIZE - SAFE_OFFSET
                        && y >= SAFE_OFFSET && y <= GlobalConstants.FIELD_SIZE - SAFE_OFFSET;
                if(reachable){
                    safeCorners.add(new Pose(x, y));
                }
            }
            safe[j] = new CollisionBox(safeCorners.toArray(new Pose[0]));
        }
        return safe;
    }

    /* ---------- OTHER ---------- */
    //TODO Tune CURRENT_THRESHOLD for the turret bot's intake, 1100 mA was tuned on the simple bot
    public static double CURRENT_THRESHOLD = 1100; //Milliamps


    /* ---------- Hardware Map Names ---------- */
    //Control Hub
    public static final String CHM0 = "leftFront";
    public static final String CHM1 = "leftBack";
    public static final String CHM2 = "rightBack";
    public static final String CHM3 = "rightFront";


    public static final String CHS0 = "nectarHood";
    public static final String CHS1 = "pollenHood";
//    public static final String CHS2 = "gate";
    public static final String CHS2 = "nectarGate";
    public static final String CHS3 = "pollenGate";
    public static final String CHS4 = "axon1";
    public static final String CHS5 = "axon2";

    public static final String CHI2C0 = "";
    public static final String CHI2C1 = "pinpoint";
    public static final String CHI2C2 = "";
    public static final String CHI2C3 = "";

    public static final String CHAI0 = "";
    public static final String CHAI1 = "";
    public static final String CHAI2 = "";
    public static final String CHAI3 = "";

    public static final String CHDD0 = "";
    public static final String CHDD1 = "";
    public static final String CHDD2 = "";
    public static final String CHDD3 = "";
    public static final String CHDD4 = "";
    public static final String CHDD5 = "";
    public static final String CHDD6 = "";
    public static final String CHDD7 = "";


    public static final String CHLL = "limelight";

    // Expansion Hub
    public static final String EHM0 = "intake";
    public static final String EHM1 = "transfer";
    public static final String EHM2 = "nectarShooter";
    public static final String EHM3 = "pollenShooter";


    public static final String EHS0 = "flowerRamp";
    public static final String EHS1 = "";
    public static final String EHS2 = "";
    public static final String EHS3 = "light0";
    public static final String EHS4 = "light1";
    public static final String EHS5 = "light2";

    public static final String EHI2C0 = "";
    public static final String EHI2C1 = "";
    public static final String EHI2C2 = "";
    public static final String EHI2C3 = "";

    public static final String EHAI0 = "encoder1";
    public static final String EHAI1 = "encoder2";
    public static final String EHAI2 = "absolute";
    public static final String EHAI3 = "";

    public static final String EHDD0 = "inBreak";
    public static final String EHDD1 = "";
    public static final String EHDD2 = "nectarBB";
    public static final String EHDD3 = "";
    public static final String EHDD4 = "pollenBB";
    public static final String EHDD5 = "";
    public static final String EHDD6 = "";
    public static final String EHDD7 = "";


    //CLOCKWISE rotation is negative heading (approaching -180)
    //COUNTERCLOCKWISE rotation is positive heading (approaching 180)
}
