package org.firstinspires.ftc.team2844simple.helpers;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.team2844global.ShooterConfig;
import org.firstinspires.ftc.team2844simple.subsystems.DetectionSubsystem;
import org.firstinspires.ftc.team2844simple.subsystems.DriveSubsystem;
import org.firstinspires.ftc.team2844simple.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.team2844simple.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.team2844simple.subsystems.TransferSubsystem;
import org.firstinspires.ftc.team2844simple.subsystems.VisionSubsystem;

import java.util.List;

public class Subsystems {

    public final DriveSubsystem drive;
    public final IntakeSubsystem intake;
    public final ShooterSubsystem pollen;
    public final TransferSubsystem transfer;
    public final VisionSubsystem vision;
    public final DetectionSubsystem detection;
    public List<LynxModule> allHubs;
    private VoltageSensor voltageSensor;

    ShooterConfig pollenConfig;

    public Subsystems(HardwareMap hardwareMap, Pose startingPose, int pipeline, boolean testing){

        allHubs = hardwareMap.getAll(LynxModule.class);
        for(LynxModule hubs : allHubs){
            hubs.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        pollenConfig = new ShooterConfig(
                Constants.EHM3,
                Constants.EHM2,
                "",
                Constants.POLLEN_PIDF
        );

        voltageSensor = hardwareMap.get(VoltageSensor.class, "Expansion Hub");

        drive = new DriveSubsystem(hardwareMap, startingPose);
        intake = new IntakeSubsystem(hardwareMap);
        pollen = new ShooterSubsystem(hardwareMap, pollenConfig);
        transfer = new TransferSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        detection = new DetectionSubsystem(hardwareMap, testing);

        vision.setPipeline(pipeline);
    }

    public Subsystems(HardwareMap hardwareMap, Pose startingPose, int pipeline) {
        this(hardwareMap, startingPose, pipeline, false);
    }

    public double distance(){
        return drive.getDistance();
    }

    public void update(){
        //?Feed the distance to the shooters
        pollen.setDistance(drive.getDistance());
    }

    public double getVoltage(){
        return voltageSensor.getVoltage();
    }

}
