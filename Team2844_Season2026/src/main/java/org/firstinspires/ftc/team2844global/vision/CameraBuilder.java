package org.firstinspires.ftc.team2844global.vision;

import com.qualcomm.robotcore.hardware.HardwareMap;

public class CameraBuilder {
    //required
    String name;

    //optional, these are the defaults (package-private so Camera can read them like b.name)
    int CAMERA_WIDTH = 320;             //pixels
    int CAMERA_HEIGHT = 240;            //pixels
    double CAMERA_TILT = 15;            //degrees down from level
    double HEIGHT_ON_ROBOT = 18.0;      //inches, floor to lens
    double DIRECTION = 0.0;

    double vFOV = 40.0;                 //degrees
    double hFOV = 50.0;                 //degrees
    double FORWARD_OFFSET = 0.0;        //inches forward of robot center //TODO measure
    double RIGHT_OFFSET = 0.0;          //inches right of robot center //TODO measure

    long EXPOSURE_MS = 6;               //only used once the camera is STREAMING
    int GAIN = 250;                     //only used once the camera is STREAMING

    boolean testing = false;


    public CameraBuilder(String name){
        this.name = name;
    }

    public CameraBuilder name(String name){this.name = name; return this;}
    public CameraBuilder resolution(int width, int height){CAMERA_HEIGHT = height; CAMERA_WIDTH = width; return this;}
    public CameraBuilder tilt(double degrees){CAMERA_TILT = degrees; return this;}
    public CameraBuilder heightOnRobot(double inches){HEIGHT_ON_ROBOT = inches; return this;}
    public CameraBuilder direction(double degrees){DIRECTION = degrees; return this;}
    public CameraBuilder fov(double vertical, double horizontal){vFOV = vertical; hFOV = horizontal; return this;}
    public CameraBuilder offset(double forward, double right){FORWARD_OFFSET = forward; RIGHT_OFFSET = right; return this;}
    public CameraBuilder exposure(long ms){EXPOSURE_MS = ms; return this;}
    public CameraBuilder gain(int gain){GAIN = gain; return this;}
    public CameraBuilder testing(boolean testing){this.testing = testing; return this;}
    public CameraBuilder copy(){
        CameraBuilder c = new CameraBuilder(name);
         c.CAMERA_WIDTH = CAMERA_WIDTH; c.CAMERA_HEIGHT = CAMERA_HEIGHT;
        c.CAMERA_TILT = CAMERA_TILT; c.HEIGHT_ON_ROBOT = HEIGHT_ON_ROBOT; c.DIRECTION = DIRECTION;
        c.vFOV = vFOV; c.hFOV = hFOV; c.FORWARD_OFFSET = FORWARD_OFFSET; c.RIGHT_OFFSET = RIGHT_OFFSET;
        c.EXPOSURE_MS = EXPOSURE_MS; c.GAIN = GAIN; c.testing = testing;
        return c;
    }

    /**Checks every setting, then makes the Camera. Throws at INIT if something is wrong.*/
    public Camera build(HardwareMap hardwareMap){
        if(name == null || name.isEmpty()) throw new IllegalArgumentException("Camera needs a name");
        if(CAMERA_WIDTH <= 0 || CAMERA_HEIGHT <= 0) throw new IllegalArgumentException(name + ": resolution must be positive");
        if(vFOV <= 0 || vFOV >= 180 || hFOV <= 0 || hFOV >= 180) throw new IllegalArgumentException(name + ": FOV must be between 0 and 180 degrees");
        if(HEIGHT_ON_ROBOT <= 0) throw new IllegalArgumentException(name + ": height on robot must be positive");
        if(EXPOSURE_MS <= 0) throw new IllegalArgumentException(name + ": exposure must be positive");
        if(GAIN < 0) throw new IllegalArgumentException(name + ": gain can't be negative");

        return new Camera(this, hardwareMap);
    }
}