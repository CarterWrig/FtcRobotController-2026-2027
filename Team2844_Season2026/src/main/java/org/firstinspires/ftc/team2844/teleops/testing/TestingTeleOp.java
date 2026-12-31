package org.firstinspires.ftc.team2844.teleops.testing;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.vcs.valleylib.core.scheduler.CommandScheduler;
import com.vcs.valleylib.ftc.input.CommandGamepad;
import com.vcs.valleylib.ftc.opmode.CommandOpMode;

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
    /**Times each run() loop for the VISION page.*/
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;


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
        //time since the last loop, measured every loop so it is right as soon as the VISION page opens
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();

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
                cameraTelemetry("Front", subsystems.detection.getFrontCamera());
                List<Ball> visibleBalls = subsystems.detection.getAllFilteredBalls(visionPose);

                followedBallTelemetry(subsystems.detection.getFrontCamera(), visibleBalls);
                ballTelemetry(visionPose, visibleBalls);
                telemetryBus.put("------ Limelight ---.", "-");
                telemetryBus.put("Loop Time ms      .", String.format(Locale.US, "%.1f", loopMs));
                telemetryBus.put("LL Valid           .", subsystems.vision.valid());
                telemetryBus.put("LL Pipeline        .", subsystems.vision.getPipeline());
                telemetryBus.put("LL Since Valid ms  .", String.format(Locale.US, "%.0f", subsystems.vision.getTimeSinceValid()));
                telemetryBus.put("LL Raw Pitch       .", String.format(Locale.US, "%.2f", subsystems.vision.rawPitch()));
                telemetryBus.put("LL Raw Roll        .", String.format(Locale.US, "%.2f", subsystems.vision.rawRoll()));
                telemetryBus.put("LL Filtered Pitch  .", String.format(Locale.US, "%.2f", subsystems.vision.filteredPitch()));
                telemetryBus.put("LL Filtered Roll   .", String.format(Locale.US, "%.2f", subsystems.vision.filteredRoll()));
                telemetryBus.put("Hive Stationary    .", MatchInfo.stationary);
                break;
        }
    }

    @Override
    public void stop() {
        SavedVars.reset();
        super.stop();
    }

    /* ---------- VISION telemetry helpers ---------- */
    private static final int MAX_BALL_LINES = 5;
    /**How long the followed ball can go unseen before the closest ball is followed instead, in ms (same as when DetectionSubsystem forgets a ball).*/
    private static final double FOLLOW_TIMEOUT_MS = 2000;
    /**The tracked ball the "Followed" lines show, null until a ball is seen.*/
    private Ball followedBall = null;

    /**State, FPS, frame age and blob counts for one camera.*/
    private void cameraTelemetry(String name, Camera camera){
        List<ColorBlobLocatorProcessor.Blob> pollen = camera.getPollenBlobs();
        List<ColorBlobLocatorProcessor.Blob> nectar = camera.getNectarBlobs();
        telemetryBus.put("---- " + name + " camera ----", "");
        telemetryBus.put(name + " State     .", camera.getCameraState().toString());
        telemetryBus.put(name + " Alive     .", camera.isAlive() + "  (enabled " + camera.isEnabled() + ")");
        telemetryBus.put(name + " FPS       .", String.format(Locale.US, "%.1f", camera.getFps()));
        telemetryBus.put(name + " Frame Age .", String.format(Locale.US, "%.0f ms", camera.getMsSinceNewFrame()));
        telemetryBus.put(name + " Controls  .", camera.areControlsSet() ? "set" : "not set yet");
        telemetryBus.put(name + " Blobs     .", "pollen " + size(pollen) + "  nectar " + size(nectar));
    }

    /**Pixel center, size, shape and distance from the camera for ONE tracked ball. It keeps showing the same ball (same track ID)
     * instead of whatever blob is biggest, so the lines can't jump to a different object. If that ball isn't seen for
     * FOLLOW_TIMEOUT_MS, it follows the closest visible ball instead.*/
    private void followedBallTelemetry(Camera camera, List<Ball> visibleBalls){
        //is the ball we are following in this frame?
        Ball inFrame = null;
        if(followedBall != null){
            for(Ball b : visibleBalls){
                if(b.getTrackID() == followedBall.getTrackID()){
                    inFrame = b;
                    break;
                }
            }
        }
        //never had one, or lost it for too long, so follow the closest ball (the list is closest first)
        if(inFrame == null && !visibleBalls.isEmpty() && (followedBall == null || followedBall.getSinceSeen() > FOLLOW_TIMEOUT_MS)){
            inFrame = visibleBalls.get(0);
        }
        if(inFrame != null){
            followedBall = inFrame;
        }

        telemetryBus.put("---- Followed ball (tracked) ----", "");
        if(followedBall == null || followedBall.getBlob() == null){
            telemetryBus.put("Followed Ball   .", "none seen yet");
            telemetryBus.put("Followed Pixels .", "-");
            telemetryBus.put("Followed Shape  .", "-");
            telemetryBus.put("Followed Inches .", "-");
            telemetryBus.put("Followed Field  .", "-");
            return;
        }

        //the numbers below are from the last frame that saw this ball
        ColorBlobLocatorProcessor.Blob b = followedBall.getBlob();
        int id = followedBall.getColorID();
        double forward = camera.getForwardInches(b, id);
        double right = camera.getHorizontalInches(b, forward, id);
        String seen = (inFrame != null) ? "seen now" : String.format(Locale.US, "NOT seen for %.0f ms", followedBall.getSinceSeen());
        telemetryBus.put("Followed Ball   .", String.format(Locale.US, "%s  track %d  (%s)", colorName(id), followedBall.getTrackID(), seen));
        telemetryBus.put("Followed Pixels .", String.format(Locale.US, "x %.0f  y %.0f  r %.0f  area %d",
                b.getCircle().getX(), b.getCircle().getY(), b.getCircle().getRadius(), b.getContourArea()));
        telemetryBus.put("Followed Shape  .", String.format(Locale.US, "circularity %.2f  aspect %.2f  density %.2f",
                b.getCircularity(), b.getAspectRatio(), b.getDensity()));
        telemetryBus.put("Followed Inches .", String.format(Locale.US, "forward %.1f  right %.1f (from the camera)", forward, right));
        telemetryBus.put("Followed Field  .", String.format(Locale.US, "x %.1f  y %.1f", followedBall.getPose().x(), followedBall.getPose().y()));
    }

    /**The tracked balls DetectionSubsystem returned this loop, closest first.*/
    private void ballTelemetry(Pose pose, List<Ball> balls){
        telemetryBus.put("---- Visible balls (tracked) ----", "");
        telemetryBus.put("Ball Count  .", balls.size());
        for(int i = 0; i < Math.min(balls.size(), MAX_BALL_LINES); i++){
            Ball b = balls.get(i);
            telemetryBus.put("Ball " + (i + 1) + "      .", String.format(Locale.US, "%s  track %d  x %.1f  y %.1f  dist %.1f",
                    colorName(b.getColorID()), b.getTrackID(), b.getPose().x(), b.getPose().y(), b.distance(pose)));
        }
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
