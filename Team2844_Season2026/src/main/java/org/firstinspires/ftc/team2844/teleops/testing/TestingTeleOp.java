package org.firstinspires.ftc.team2844.teleops.testing;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;
import com.vcs.valleylib.core.scheduler.CommandScheduler;
import com.vcs.valleylib.ftc.input.CommandGamepad;
import com.vcs.valleylib.ftc.opmode.CommandOpMode;

import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844global.PIDF;
import org.firstinspires.ftc.team2844.helpers.SavedVars;
import org.firstinspires.ftc.team2844.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.vision.Ball;
import org.firstinspires.ftc.team2844global.vision.Camera;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

import java.util.List;
import java.util.Locale;

public abstract class TestingTeleOp extends CommandOpMode {
    protected Subsystems subsystems;
    public Pose startPose;
    protected TestingContainer container;
    protected abstract int alliance();
    FieldManager field;


    @Override
    protected void initialize() {
        MatchInfo.changeAlliance(alliance());
        int target = (MatchInfo.side != GlobalConstants.NO_TARGET)? MatchInfo.side+alliance(): alliance();
        MatchInfo.changeTarget(target);
        startPose = new Pose(0,0,0);

        subsystems = new Subsystems(hardwareMap, startPose, target, true);
        container = new TestingContainer(subsystems, new CommandGamepad(gamepad1), new CommandGamepad(gamepad2));

        //set up the field on panels
        field = PanelsField.INSTANCE.getField();
        field.setBackground(PanelsField.INSTANCE.getImages().getBIOBUZZ().getDARK());
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    @Override
    protected void onStart() {
        subsystems.drive.startTeleOp(); //sets all the drive motors to 0 power for the start of teleop so that no auto paths accidentally roll over
        subsystems.light.startTimerLight();//starts the lights so they are accurate throughout the match

        //!Starts the state machine that controls everything, do not forget it!
        CommandScheduler.getInstance().schedule(container.getStateMachine());
    }

    @Override
    protected void run() {
        updatePanelsField();
        subsystems.update();

        //Telemetry
        telemetryBus.put("Use Bumpers to Switch States", "");
        telemetryBus.put("In State ", container.getStateMachine().getState().toString());
        telemetryBus.put(" ", " ");

        switch(container.getStateMachine().getState()){
            case DRIVE:
                telemetryBus.put("Dpad Down .", "AutoPark");
                telemetryBus.put("Guide     .", "Reset Pose");
                telemetryBus.put("Pose X .", subsystems.drive.getPose().x());
                telemetryBus.put("Pose Y .", subsystems.drive.getPose().y());
                telemetryBus.put("IMU    .", subsystems.drive.getNormalHeadingDegrees());
                break;

            case PIDF:
                telemetryBus.put("Triggers            .", "Intake and Outtake");
                telemetryBus.put("Dpad Up and Down    .", "Hood Control");
                telemetryBus.put("Dpad Left and Right .", "Increase Velocity");
                telemetryBus.put("Left Stick Y        .", "Selected PIDF");
                telemetryBus.put("Left Stick X        .", "PIDF Multiplier");
                telemetryBus.put("Right Stick Y       .", "Hood Multiplier");
                telemetryBus.put("Right Stick X       .", "Velocity Multiplier");
                telemetryBus.put("A                   .", "Change Selected Shooter");
                telemetryBus.put("Y                   .", "Open/Close Gates");
                telemetryBus.put("X, B                .", "Change Selected PIDF Value");
                telemetryBus.put("--------------------.", "-");
                telemetryBus.put("--------------------.", "-");
                telemetryBus.put("Expected Velocity           .", container.velocity);
                telemetryBus.put("Velocity                    .", container.currentShooter.getRPM());
                telemetryBus.put("Current Velocity Step Value .", container.velocityArray[container.velocityMultiplier]);
                telemetryBus.put("--------------------", "-");
                telemetryBus.put("Hood Pos        .", container.currentShooter.getHood());
                telemetryBus.put("Hood Step Value .", container.hoodArray[container.hoodMultiplier]);
                telemetryBus.put("--------------------", "-");
                telemetryBus.put("Selected Shooter        .", container.currentShooter.toString());
                telemetryBus.put("Selected PIDF           .", container.getSelectedPIDF());
                telemetryBus.put("Current PIDF Step Value .", container.pidfArray[container.pidfMultiplier]);
                telemetryBus.put("Nectar Power:           .", subsystems.nectar.getPower());
                telemetryBus.put("Pollen Power:           .", subsystems.pollen.getPower());
                PIDF temp = container.currentShooter.getPIDF();
                telemetryBus.put("P  ", temp.kP);
                telemetryBus.put("I  ", temp.kI);
                telemetryBus.put("D  ", temp.kD);
                telemetryBus.put("kS ", temp.kS);
                telemetryBus.put("kV ", temp.kV);

                break;

            case SHOOTING:
                telemetryBus.put("Triggers            .", "Intake and Outtake");
                telemetryBus.put("Dpad Up and Down    .", "Hood Control");
                telemetryBus.put("Dpad Left and Right .", "Increase Velocity");
                telemetryBus.put("Right Stick Y       .", "Hood Multiplier");
                telemetryBus.put("Right Stick X       .", "Velocity Multiplier");
                telemetryBus.put("Y                   .", "Open/Close Gates");
                telemetryBus.put("B                   .", "Go to Best Hood");
                telemetryBus.put("Velocity Multiplier .", container.velocityArray[container.velocityMultiplier]);
                telemetryBus.put("Hood Multiplier     .", container.hoodArray[container.hoodMultiplier]);
                telemetryBus.put("--------------------.", "-");
                telemetryBus.put("--------------------.", "-");
                telemetryBus.put("Expected Velocity  .", container.velocity);
                telemetryBus.put("Nectar Velocity    .", subsystems.nectar.getRPM());
                telemetryBus.put("Pollen Velocity    .", subsystems.pollen.getRPM());
                telemetryBus.put("--------------------.", "-");
                telemetryBus.put("Nectar Best Hood   .", subsystems.nectar.getExpectedHoodDegrees());
                telemetryBus.put("Pollen Best Hood   .", subsystems.nectar.getExpectedHoodDegrees());
                telemetryBus.put("Nectar Hood        .", subsystems.nectar.getCurrentHoodDegrees());
                telemetryBus.put("Pollen Hood        .", subsystems.pollen.getCurrentHoodDegrees());
                telemetryBus.put("--------------------.", "-");
                telemetryBus.put("Limelight Distance .", subsystems.vision.getDistance());
                telemetryBus.put("Pinpoint Distance  .", subsystems.drive.getDistance());

                break;

            case TURRET:
                telemetryBus.put("Right Stick X       .", "Turret Multiplier");
                telemetryBus.put("X                   .", "Turn Turret Left");
                telemetryBus.put("A                   .", "Turn Turret Center");
                telemetryBus.put("B                   .", "Turn Turret Right");
                telemetryBus.put("Y                   .", "Track Turret");
                telemetryBus.put("Dpad Left and Right .", "Step Turret");
                telemetryBus.put("--------------------", " ");
                telemetryBus.put("--------------------", " ");
                telemetryBus.put("Current Turret Relative Degrees      .", subsystems.turret.getAbsoluteDegrees());
                telemetryBus.put("Encoder1 Value      .", subsystems.turret.getEncoder1Value());
                telemetryBus.put("Encoder2 Value      .", subsystems.turret.getEncoder2Value());
                telemetryBus.put("Axon Pos            .", subsystems.turret.axonValues());
                telemetryBus.put("Current Field Centric Degrees        .", subsystems.turret.getFieldCentricDegrees(subsystems.turret.getAbsoluteDegrees(),subsystems.drive.getNormalHeadingDegrees()));
                telemetryBus.put("Expected Robot Tracking Degrees      .", subsystems.turret.getRobotTargetDegrees());
                telemetryBus.put("Expected Field Tracking Degrees      .", subsystems.turret.getFieldTargetDegrees());
                telemetryBus.put("Expected Turret Degrees(fed heading) .", subsystems.turret.getRobotTargetDegrees(subsystems.drive.getPose().x(), subsystems.drive.getPose().y(), subsystems.drive.getNormalHeadingDegrees()));
                telemetryBus.put("Turret Multiplier                    .", container.turretArray[container.turretMultiplier]);
                break;
            case VISION:
                Pose visionPose = subsystems.drive.getPose();
                telemetryBus.put("Robot Pose   .", String.format(Locale.US, "x %.1f  y %.1f  heading %.1f", visionPose.x(), visionPose.y(), Math.toDegrees(visionPose.heading())));
                telemetryBus.put("All Alive    .", subsystems.detection.allActive());
                cameraTelemetry("Front", subsystems.detection.frontCamera, true);
                cameraTelemetry("Right", subsystems.detection.rightCamera, false);
                cameraTelemetry("Left ", subsystems.detection.leftCamera, false);
                ballTelemetry(visionPose);
                break;
        }
    }

    @Override
    public void stop() {
        SavedVars.reset();
        super.stop();
    }

    /* ---------- VISION telemetry helpers ---------- */
    private static final int MAX_BLOB_LINES = 3;
    private static final int MAX_BALL_LINES = 5;

    /**State, FPS, frame age and blob counts for one camera. With details, also the biggest blobs' pixel data and distances.*/
    private void cameraTelemetry(String name, Camera camera, boolean details){
        List<ColorBlobLocatorProcessor.Blob> pollen = camera.getPollenBlobs();
        List<ColorBlobLocatorProcessor.Blob> nectar = camera.getNectarBlobs();
        telemetryBus.put("---- " + name + " camera ----", "");
        telemetryBus.put(name + " State     .", camera.getCameraState().toString());
        telemetryBus.put(name + " Alive     .", camera.isAlive() + "  (enabled " + camera.isEnabled() + ")");
        telemetryBus.put(name + " FPS       .", String.format(Locale.US, "%.1f", camera.getFps()));
        telemetryBus.put(name + " Frame Age .", String.format(Locale.US, "%.0f ms", camera.getMsSinceNewFrame()));
        telemetryBus.put(name + " Controls  .", camera.areControlsSet() ? "set" : "not set yet");
        telemetryBus.put(name + " Blobs     .", "pollen " + size(pollen) + "  nectar " + size(nectar));
        if(details){
            blobTelemetry(name + " Pollen", camera, pollen, GlobalConstants.POLLEN);
            blobTelemetry(name + " Nectar", camera, nectar, nectarID());
        }
    }

    /**Pixel center, size, shape and distance from the camera for the biggest few blobs (the processor sorts biggest first).*/
    private void blobTelemetry(String label, Camera camera, List<ColorBlobLocatorProcessor.Blob> blobs, int id){
        if(blobs == null) return;
        for(int i = 0; i < Math.min(blobs.size(), MAX_BLOB_LINES); i++){
            ColorBlobLocatorProcessor.Blob b = blobs.get(i);
            double forward = camera.getForwardInches(b, id);
            double right = camera.getHorizontalInches(b, forward, id);
            telemetryBus.put(label + " " + (i + 1) + " Pixels .", String.format(Locale.US, "x %.0f  y %.0f  r %.0f  area %d",
                    b.getCircle().getX(), b.getCircle().getY(), b.getCircle().getRadius(), b.getContourArea()));
            telemetryBus.put(label + " " + (i + 1) + " Shape  .", String.format(Locale.US, "circularity %.2f  aspect %.2f  density %.2f",
                    b.getCircularity(), b.getAspectRatio(), b.getDensity()));
            telemetryBus.put(label + " " + (i + 1) + " Inches .", String.format(Locale.US, "forward %.1f  right %.1f (from the camera)", forward, right));
        }
    }

    /**The tracked balls DetectionSubsystem returns, closest first.*/
    private void ballTelemetry(Pose pose){
        List<Ball> balls = subsystems.detection.getVisibleBalls(MatchInfo.alliance, pose);
        telemetryBus.put("---- Visible balls (tracked) ----", "");
        telemetryBus.put("Ball Count  .", balls.size());
        for(int i = 0; i < Math.min(balls.size(), MAX_BALL_LINES); i++){
            Ball b = balls.get(i);
            telemetryBus.put("Ball " + (i + 1) + "      .", String.format(Locale.US, "%s  track %d  x %.1f  y %.1f  dist %.1f",
                    colorName(b.getColorID()), b.getTrackID(), b.getPose().x(), b.getPose().y(), b.distance(pose)));
        }
    }

    private int nectarID(){
        return (MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE) ? GlobalConstants.BLUE_NECTAR : GlobalConstants.RED_NECTAR;
    }

    private static int size(List<?> list){
        return (list == null) ? 0 : list.size();
    }

    private static String colorName(int id){
        switch (id){
            case GlobalConstants.POLLEN:
                return "Pollen";
            case GlobalConstants.BLUE_NECTAR:
                return "Blue";
            case GlobalConstants.RED_NECTAR:
                return "Red";
            default:
                return "?";
        }
    }

    private void updatePanelsField(){
        Pose p = subsystems.drive.getPose();
        field.setStyle(PanelsField.INSTANCE.getBLUE(), PanelsField.INSTANCE.getWHITE(), 1.0);
        field.moveCursor(p.x(), p.y());
        field.setCursorHeading(p.heading());
        field.circle(7.0);
        field.update();
    }

    @Override
    protected boolean enableCommandLogging() {
        return true;
    }
}
