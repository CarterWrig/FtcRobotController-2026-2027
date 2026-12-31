package org.firstinspires.ftc.team2844.helpers;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.team2844.subsystems.DriveSubsystem;
import org.firstinspires.ftc.team2844.subsystems.DetectionSubsystem;
import org.firstinspires.ftc.team2844.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.team2844.subsystems.LightSubsystem;
import org.firstinspires.ftc.team2844.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.team2844.subsystems.TransferSubsystem;
import org.firstinspires.ftc.team2844.subsystems.TurretSubsystem;
import org.firstinspires.ftc.team2844.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.ShooterConfig;

import java.util.List;

//TODO Clean up old code
//TODO Make backups in case things break (tag the code that worked at each competition with git)
//TODO Code freeze and a pre-match checklist before each competition
public class Subsystems {

    public final DriveSubsystem drive;
    public final IntakeSubsystem intake;
    public final LightSubsystem light;
    public final ShooterSubsystem nectar;
    public final ShooterSubsystem pollen;
    public final TransferSubsystem transfer;
    public final TurretSubsystem turret;
    public final LimelightSubsystem vision;
    public final DetectionSubsystem detection;
    public List<LynxModule> allHubs;
    private VoltageSensor voltageSensor;

    ShooterConfig nectarConfig, pollenConfig;

    /**The point the robot is actually aiming at this loop (real target + shoot while moving offset).*/
    private Pose virtualTarget = new Pose(GlobalConstants.NO_POS, GlobalConstants.NO_POS);

    public Subsystems(HardwareMap hardwareMap, Pose startingPose, int pipeline, boolean testing){

        allHubs = hardwareMap.getAll(LynxModule.class);
        for(LynxModule hubs : allHubs){
            hubs.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        nectarConfig = new ShooterConfig(
                Constants.EHM2,
                "",
                Constants.CHS0,
                Constants.EHDD2,
                Constants.NECTAR_PIDF
        );
        pollenConfig = new ShooterConfig(
                Constants.EHM3,
                "",
                Constants.CHS1,
                Constants.EHDD4,
                Constants.POLLEN_PIDF
        );

        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");

        drive = new DriveSubsystem(hardwareMap, startingPose);
        intake = new IntakeSubsystem(hardwareMap);
        light = new LightSubsystem(hardwareMap);
        nectar = new ShooterSubsystem(hardwareMap, nectarConfig);
        pollen = new ShooterSubsystem(hardwareMap, pollenConfig);
        transfer = new TransferSubsystem(hardwareMap);
        turret = new TurretSubsystem(hardwareMap);
        vision = new LimelightSubsystem(hardwareMap);
        detection = new DetectionSubsystem(hardwareMap, testing);

        vision.setPipeline(pipeline);
    }

    public Subsystems(HardwareMap hardwareMap, Pose startingPose, int pipeline) {
        this(hardwareMap, startingPose, pipeline, false);
    }

    public double distance(){
        return drive.getDistance();
    }

    public double getVoltage(){
        return voltageSensor.getVoltage();
    }

    public void update(){
        //?Shoot while moving: find where to aim so the robot's ground velocity doesn't push the ball off
        virtualTarget = solveVirtualTarget();

        //?Feed the (virtual) distance to the shooters so the hood angle matches the moving shot
        double distance = drive.getDistance(virtualTarget);
        nectar.setDistance(distance);
        pollen.setDistance(distance);

        //?Give the turret what it needs for the math and limelight integration
        turret.setPose(drive.getPose().x(), drive.getPose().y(), drive.getNormalHeadingDegrees());
        turret.setTarget(virtualTarget.x(), virtualTarget.y());
        turret.setVelocities(drive.getXVelocity(), drive.getYVelocity(), drive.getAngularVelocity());


        //?Control the Match lights
        light.turnOnNectar(intake.full());
        light.turnOnPollen(intake.full());
    }

    /**
     * Shoot while moving solver. Finds the virtual target: the real target moved backwards by
     * (robot velocity * time of flight), so the ball's drift carries it into the real target.
     * <p>The catch: time of flight depends on distance, and distance depends on where we aim.
     * So it loops Constants.SOTM_ITERATIONS times, each pass using the last answer's distance.
     * It settles fast because the offset is small compared to the distance.
     * <p>Returns the real target if Constants.SHOOT_WHILE_MOVING is off, the robot is still, or the shot isn't possible.
     * <p>Uses pollen for the time of flight. Both shooters use the same RPM and radius, so either works.
     * */
    private Pose solveVirtualTarget(){
        //TODO Implement shoot while moving: the code is in, test it and tune it with real numbers (see the SOTM constants)
        Pose target = new Pose(MatchInfo.targetX, MatchInfo.targetY);
        if(!Constants.SHOOT_WHILE_MOVING)
            return target;

        //?the math lives in ShootWhileMoving so it can be unit tested. NO_TIME (-1) stops the loop there
        return ShootWhileMoving.solve(drive.getPose(), target,
                drive.getXVelocity(), drive.getYVelocity(),
                pollen::getTimeOfFlight,
                Constants.SOTM_ITERATIONS, Constants.SOTM_VELOCITY_SCALE, Constants.SOTM_MIN_SPEED);
    }

    /**@return the point being aimed at this loop. Same as the real target when standing still.*/
    public Pose getVirtualTarget(){
        return virtualTarget;
    }

    /**@return how far (inches) the virtual target is from the real target this loop. 0 when still or SOTM is off.*/
    public double getSotmOffset(){
        return ShootWhileMoving.distance(virtualTarget, new Pose(MatchInfo.targetX, MatchInfo.targetY));
    }

    /**@return the time of flight (seconds) used for the shot distance this loop, or GlobalConstants.NO_TIME.*/
    public double getSotmTimeOfFlight(){
        return pollen.getTimeOfFlight(pollen.getDistance());
    }
}
