package org.firstinspires.ftc.team2844.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;

public final class AutoPaths {
    private AutoPaths(){}




    /* ----- PoseFactories ----- */
    public static final PoseFactory BLUE =PoseFactory.degrees();
    public static final PoseFactory RED = PoseFactory.degrees().mirrorX(72.0).mirrorY(72.0);

    public static PoseFactory getField(){
        return getField(MatchInfo.alliance);
    }
    public static PoseFactory getField(int alliance){
        return (alliance == GlobalConstants.BLUE_ALLIANCE)? BLUE: RED;
    }




    /* ----- Pose ----- */
    //TODO Check that the robot can actually reach this park spot (130.5, 37.5 with the current robot size)
    public static Pose park(PoseFactory f){return f.of( 144 - (3.0*Constants.ROBOT_LENGTH/4.0), 48 - (3.0*Constants.ROBOT_WIDTH/4.0), 180.0);}
    public static Pose downShoot(PoseFactory f){
        return f.of( 108, 24, 135);
    }
    public static Pose upShoot(PoseFactory f){
        return f.of( 108, 120, -135);
    }

    public static Pose audienceShoot(int alliance){
        return (alliance == GlobalConstants.BLUE_ALLIANCE)
                ? new Pose(108, 24, Math.toRadians(135))
                : new Pose(36, 24, Math.toRadians(45));
    }
    public static Pose backShoot(int alliance){
        return (alliance == GlobalConstants.BLUE_ALLIANCE)
                ? new Pose(108, 120, Math.toRadians(-135))
                : new Pose(36, 120, Math.toRadians(-45));
    }
    /** Gap from the wall at the flower pickups: with the flower ramp down the front reaches 3.26 in past ROBOT_LENGTH/2 (CAD). */
    public static final double FLOWER_WALL_GAP = 3.5;
    public static Pose xFlower(PoseFactory f){return f.of(96.0, (Constants.ROBOT_LENGTH/2.0) + FLOWER_WALL_GAP, -90.0);}
    public static Pose yFlower(PoseFactory f){return f.of(144-(Constants.ROBOT_LENGTH/2.0) - FLOWER_WALL_GAP, 96.0, 0.0);}

    /* ----- Path ----- */
    public static Path curveLinearHeading(Pose start, Pose end){
        return Paths.curve(start, end)
                .linear(start, end);
    }

    private static boolean inMiddle(Pose pose, double alliance){
        return (pose.x() < 96.0 && alliance == GlobalConstants.BLUE_ALLIANCE) || (pose.x() > 48.0 && alliance == GlobalConstants.RED_ALLIANCE);
    }

    public static Path lineLinearHeading(Pose start, Pose end){
        return Paths.line(start, end)
                .linear(start, end);
    }
}
