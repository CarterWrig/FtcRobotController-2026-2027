package org.firstinspires.ftc.team2844global;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.team2844global.collision.CollisionBox;

import java.util.ArrayList;
import java.util.Comparator;

public class BotMath {
    /**Converts 0 to 360 into -180 to 180*/
    public static double normalizeDegrees(double degrees){
        double temp = degrees;
        while (temp>180) temp-=360;
        while (temp<-180) temp+=360;
        return temp;
    }

    /**Converts 0 to 2PI into -PI to PI*/
    public static double normalizeRadians(double radians){
        double temp = radians;
        while (temp>Math.PI) temp-= 2*Math.PI;
        while (temp<-Math.PI) temp+= 2*Math.PI;
        return temp;
    }

    public static double fullDegrees(double degrees){
        double temp = degrees;
        while (temp>360) temp-=360;
        while (temp<0) temp+=360;
        return temp;
    }

    public static double fullRadians(double radians){
        return fullDegrees(Math.toDegrees(radians));
    }

    public static double getMedian(ArrayList<Double> list){
        ArrayList<Double> returnList = new ArrayList<>(list);
        returnList.sort(Comparator.comparingDouble(Double::doubleValue));
        return returnList.get(list.size()/2);
    }

    public static double getAverage(ArrayList<Double> list){
        ArrayList<Double> returnList = new ArrayList<>(list);
        double sum = 0.0;
        for (int i =0; i < returnList.size(); i++){
            sum += returnList.get(i);
        }
        return sum/(double)returnList.size();
    }

    /**Moves a pose an amount of inches in the given direction measured in degrees.
     * @param startingPose the starting position
     * @param distance the amount you want to move the pose in inches, greater than 0
     * @param degrees the direction you want to move the pose in 180 to -180. Uses field degrees, 0 is the blue wall, clockwise is more negative.
     * @return a new Pose object that has moved from the starting pose*/
    public static Pose movePoseInDirection(Pose startingPose, double distance, double degrees){
        double heading = Math.toRadians(degrees);
        double yDistance = distance*Math.sin(heading);
        double xDistance = distance*Math.cos(heading);
        return new Pose(startingPose.x()+xDistance, startingPose.y()+yDistance, startingPose.heading());
    }

    /**Moves a pose an amount of inches in the given direction measured in degrees.
     * @param startingPose the starting position
     * @param xDistance the amount you want to move the pose in inches, in the x direction
     * @param yDistance the amount you want to move the pose in inches, in the y direction
     * @param degrees the direction you want to move the pose in 180 to -180. Uses field degrees, 0 is the blue wall, clockwise is more negative.
     * @return a new Pose object that has moved from the starting pose*/
    public static Pose offsetPoseInDirection(Pose startingPose, double xDistance, double yDistance, double degrees){
        double heading = Math.toRadians(degrees);
        double yDis = yDistance*Math.sin(heading);
        double xDis = xDistance*Math.cos(heading);
        return new Pose(startingPose.x()+xDis, startingPose.y()+yDis, startingPose.heading());
    }

    /**What direction in degrees is the second pose from the starting pose*/
    public static double directionFrom(Pose startPose, Pose comparePose){
        double opposite = comparePose.y() - startPose.y();
        double adjacent = comparePose.x() - startPose.x();
        return Math.toDegrees(Math.atan2(opposite, adjacent));
    }

    public static int[] getClosestEdge(int collisionID, Pose point){
        Pose[] corners = GlobalConstants.COLLISIONS[collisionID].getCorners();
        double minDis = Double.POSITIVE_INFINITY;
        int[] edgeIDs = new int[2];
        for(int k = 0; k < corners.length-1; k++) {
            double edgeDis = CollisionBox.distanceToEdge(point, corners[k], corners[k + 1]);
            if (edgeDis < minDis) {
                edgeIDs[0] = k;
                edgeIDs[1] = k + 1;
                minDis = edgeDis;
            }
        }
        return edgeIDs;
    }

    /**Takes a degree from 180 to -180 and rounds it to the closest cardinal direction, [0, 90, 180, -90]
     * Never returns -180.*/
    public static double roundToCardinal(double degrees){
        //?puts from 0-360
        double fullDegrees = fullDegrees(degrees);
        //?divide by 90 to put it in a range from 0-4, then round to the nearest whole number.
        double rounded = (int)(fullDegrees/90.0 + 0.5);

        return normalizeDegrees(rounded*90.0);
    }
}
