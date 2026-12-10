package org.firstinspires.ftc.team2844simple.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.vcs.valleylib.ftc.hardware.FtcSubsystem;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.team2844simple.helpers.Constants;

import java.util.ArrayList;
import java.util.concurrent.TimeUnit;

public class IntakeSubsystem extends FtcSubsystem {
    private final DcMotor intakeMotor;
    private ArrayList<Double> currentCache;
    public IntakeSubsystem(HardwareMap hardwareMap) {
        super(hardwareMap);
        intakeMotor = hardwareMap.get(DcMotor.class, Constants.EHM0);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        currentCache = new ArrayList<>(10);
    }

    /**
     * Run the Intake
     * */
    public void intake(){
        intakeMotor.setPower(Constants.INTAKE_SPEED);
    }
    public void intake(double speed){intakeMotor.setPower(speed);}

    /**
     * Stop the intake
     * */
    public void stopIntake(){
        intakeMotor.setPower(0.0);
    }

    /**
     * Run the intake backwards
     * */
    public void outtake(){
        intakeMotor.setPower(Constants.OUTTAKE_SPEED);
    }

    /** Returns the current of the motor in milliamps for this loop*/
    public double getCurrent(){
        return currentCache.get(0);
    }

    /** Returns the average of the last 9 currents before this loop*/
    public double getAverageCurrent(){
        double sum = 0.0;
        for (int i = 1; i < currentCache.size(); i++){
            if(currentCache.get(i) != null)
                sum += currentCache.get(i);
        }
        return sum/(double)(currentCache.size()-1);
    }
    @Override
    public void periodic() {
        currentCache.add(0, ((DcMotorEx)intakeMotor).getCurrent(CurrentUnit.MILLIAMPS));
        if(currentCache.size()>10)currentCache.remove(currentCache.size()-1);
    }
}
