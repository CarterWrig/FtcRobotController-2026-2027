package org.firstinspires.ftc.team2844.helpers;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.team2844.subsystems.DriveSubsystem;
import org.firstinspires.ftc.team2844.subsystems.DetectionSubsystem;
import org.firstinspires.ftc.team2844.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.team2844.subsystems.LightSubsystem;
import org.firstinspires.ftc.team2844.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.team2844.subsystems.TransferSubsystem;
import org.firstinspires.ftc.team2844.subsystems.TurretSubsystem;
import org.firstinspires.ftc.team2844.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.team2844global.ShooterConfig;

import java.util.List;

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

    ShooterConfig nectarConfig, pollenConfig;

    public Subsystems(HardwareMap hardwareMap, Pose startingPose, int pipeline, boolean testing){

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for(LynxModule hubs : allHubs){
            hubs.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        nectarConfig = new ShooterConfig(
                Constants.EHM2,
                Constants.CHS0,
                Constants.NECTAR_PIDF
        );
        pollenConfig = new ShooterConfig(
                Constants.EHM3,
                Constants.CHS1,
                Constants.POLLEN_PIDF
        );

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

    public void update(){
        //?Feed the distance to the shooters
        nectar.setDistance(drive.getDistance());
        pollen.setDistance(drive.getDistance());
//        nectar.setDistance(drive.getVirtualDistance());
//        pollen.setDistance(drive.getVirtualDistance());

        //?Give the turret what it needs for the math and limelight integration
        turret.setPose(drive.getPose().x(), drive.getPose().y(), drive.getNormalHeadingDegrees());
        turret.setTx(vision.getTx());
        turret.setVelocities(drive.getXVelocity(), drive.getYVelocity(), drive.getAngularVelocity());

        //? Let the transfer know how many balls are counted
        transfer.setBallCount(intake.ballCount());

        //?Control the Match lights
        light.turnOnNectar(intake.full());
        light.turnOnPollen(intake.full());
    }

}
