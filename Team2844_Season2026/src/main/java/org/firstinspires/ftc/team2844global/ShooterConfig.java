package org.firstinspires.ftc.team2844global;

/**
 * This is a Config class for the turrets so that all the values can be stored in one parameter.
 * */
public  class ShooterConfig{
    public final double kP, kI, kD, kS, kV;
    public final String motor1Name;
    public final String motor2Name;
    public final String servoName;
    public ShooterConfig(String motorName, String motor2Name, String servoName, double kP, double kI, double kD, double kS, double kV){
        this.motor1Name = motorName;
        this.motor2Name = motor2Name;
        this.servoName = servoName;
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kS = kS;
        this.kV = kV;
    }

    public ShooterConfig(String motor1Name, String motor2Name, String servoName, PIDF pidf){
        this(motor1Name, motor2Name, servoName,pidf.kP,pidf.kI, pidf.kD, pidf.kS, pidf.kV);
    }

    public ShooterConfig(String motorName, String servoName, PIDF pidf){
        this(motorName, "", servoName, pidf);
    }
}
