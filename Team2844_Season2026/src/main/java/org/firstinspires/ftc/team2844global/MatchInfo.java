package org.firstinspires.ftc.team2844global;


import org.firstinspires.ftc.team2844.helpers.HotZones;
import org.firstinspires.ftc.team2844global.collision.CollisionBox;

public class MatchInfo {
    /* ---------- BOT DATA ---------- */
    public static int ballCount = 4;

    /* ---------- TARGET DATA ---------- */
    public static double targetX = GlobalConstants.NO_POS;
    public static double targetY = GlobalConstants.NO_POS;
    public static int    target = GlobalConstants.NO_TARGET;

    // ?----- alliance tracker -----
    public static int alliance = GlobalConstants.NO_ALLIANCE;

    public static void changeAlliance(int team){
        alliance = team;
    }
    // ?----- side ids -----
    public static int side = GlobalConstants.NO_TARGET;
    public static int estimatedSide = GlobalConstants.NO_TARGET;

    /* --------- HIVE DATA --------- */
    public static boolean stationary = true;
    /**Which side of OUR hive the Limelight says is tipped up (GlobalConstants.AUDIENCE_SIDE or BACK_SIDE).
     * NO_TARGET = the Limelight doesn't know right now. Set by LimelightSubsystem, read by HotZones.isActive.*/
    public static int activeSide = GlobalConstants.NO_TARGET;

    public static void changeSide(int newSide){
        side = newSide;
        setTarget();
    }

    public static void setTarget(){
        changeTarget(side+alliance);
    }

    /**
     * This method changes the values for the goal's field coordinates depending on case given
     * The field coordinates are rough estimates of where the cell is above when tipped up.
     * @param t 0- Blue Audience 1- Blue Back 2- Red Audience 3- Red Back
     *
     */
    public static void changeTarget(int t) {
        target = t;
        switch(target) {
            case(GlobalConstants.BLUE_AUDIENCE): //Blue Audience
                targetX = GlobalConstants.BLUE_AUDIENCE_X;
                targetY = GlobalConstants.BLUE_AUDIENCE_Y;
                break;
            case(GlobalConstants.BLUE_BACK): //Blue Back
                targetX = GlobalConstants.BLUE_BACK_X;
                targetY = GlobalConstants.BLUE_BACK_Y;
                break;
            case(GlobalConstants.RED_AUDIENCE): //Red Audience
                targetX = GlobalConstants.RED_AUDIENCE_X;
                targetY = GlobalConstants.RED_AUDIENCE_Y;
                break;
            case(GlobalConstants.RED_BACK): //Red Back
                targetX = GlobalConstants.RED_BACK_X;
                targetY = GlobalConstants.RED_BACK_Y;
                break;
            default:
                System.out.println("Target Failed to Change");
                break;
        }
    }

    public static CollisionBox getActiveHotZone(){
        int index = (alliance == GlobalConstants.RED_ALLIANCE)
                ? oppositeSide(side)
                : side;
        return HotZones.forAlliance(alliance)[index];
    }

    public static int oppositeSide(int side){
        return side == GlobalConstants.BACK_SIDE
                ? GlobalConstants.AUDIENCE_SIDE
                : GlobalConstants.BACK_SIDE;
    }

    public static void reset(){
        ballCount = 4;
        targetX = GlobalConstants.NO_POS;
        targetY = GlobalConstants.NO_POS;
        target = GlobalConstants.NO_TARGET;
        side = GlobalConstants.NO_TARGET;
        estimatedSide = GlobalConstants.NO_TARGET;
        alliance = GlobalConstants.NO_ALLIANCE;
        stationary = true;
        activeSide = GlobalConstants.NO_TARGET;
    }
}
