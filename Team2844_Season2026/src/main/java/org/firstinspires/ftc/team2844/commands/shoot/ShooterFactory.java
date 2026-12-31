package org.firstinspires.ftc.team2844.commands.shoot;

import com.vcs.valleylib.core.fsm.StateMachine;

import org.firstinspires.ftc.team2844.commands.turret.DefaultTurretCmd;
import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844.helpers.HotZones;
import org.firstinspires.ftc.team2844.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.collision.CollisionBox;

import java.util.function.BooleanSupplier;

/**
 * Builds the shooter state machine. It runs on its own, next to whatever else is driving or
 * intaking (the teleop cycle, an auto routine), and only owns the shooting side of the robot:
 * the flywheels, the gates, turret tracking, and the feed (transfer + intake) while it is shooting.
 * <p>States:
 * <ul>
 *   <li>IDLE: flywheels at idle, gates closed. The turret starts tracking in the buffer zone.</li>
 *   <li>PREPARE: flywheels spun up, turret tracking, gates closed. Intaking still works in here.</li>
 *   <li>SHOOT: gates open on whichever shooter is at speed, transfer and intake feed the balls.</li>
 * </ul>
 * <p>Hot zones: in the buffer zone (with balls) it spins up and tracks. In the hot zone itself it
 * shoots once the turret is within Constants.AUTO_SHOOT_AIM_TOLERANCE of the target.
 * Only ACTIVE zones count (HotZones.isActive), and the operator can turn it all off with setAutoShoot.
 * <p>Usage: build it once, schedule it once, and don't run ShootCmd at the same time
 * (both would fight over the gates and the transfer).
 * <pre>
 * ShooterFactory shooter = new ShooterFactory(subsystems, turretCmd, MatchInfo.alliance);
 * CommandScheduler.getInstance().schedule(shooter.getStateMachine()); //hot zones only, for auto
 * </pre>
 */
public class ShooterFactory {
    public enum Shot {IDLE, PREPARE, SHOOT}

    private final Subsystems subsystems;
    private final DefaultTurretCmd turretCmd;

    /**This alliance's hot zones. The robot shoots in these.*/
    private final CollisionBox[] hotZones;
    /**The hot zones grown by Constants.HOT_ZONE_BUFFER. The robot spins up and tracks in these, but doesn't shoot yet.*/
    private final CollisionBox[] bufferZones;

    /**Operator can turn automatic shooting off if it starts doing something dumb.*/
    private boolean autoShoot = Constants.AUTO_SHOOT_DEFAULT;
    /**Auto keeps the turret tracking the whole time, teleop only tracks when it's about to shoot.*/
    private boolean trackWhenIdle = false;
    /**Used in IDLE so the buffer zone only flips tracking when the robot crosses its edge,
     * and doesn't override the operator's aim button every loop.*/
    private boolean wasInBuffer = false;

    /**
     * @param subsystems the robot
     * @param turretCmd the turret's default command (the machine just flips its track flag)
     * @param alliance GlobalConstants.BLUE_ALLIANCE or GlobalConstants.RED_ALLIANCE
     */
    public ShooterFactory(Subsystems subsystems, DefaultTurretCmd turretCmd, int alliance){
        this.subsystems = subsystems;
        this.turretCmd = turretCmd;
        hotZones = HotZones.forAlliance(alliance);
        bufferZones = HotZones.buffersFor(hotZones);
    }

    /**
     * Shooter that only shoots on its own in hot zones. Good for auto.
     */
    public StateMachine<Shot> getStateMachine(){
        return getStateMachine(() -> false, () -> false, () -> false);
    }

    /**
     * @param spinUp spin up and track while there are balls (ex. the driver tapped shoot). Stays in PREPARE while this is true.
     * @param fire feed the balls into the shooter (ex. the driver holding shoot). Skips the aim check, the driver is trusted.
     * @param hold force IDLE and stay there (ex. while outtaking)
     * @return a new shooter state machine, schedule it once
     */
    public StateMachine<Shot> getStateMachine(BooleanSupplier spinUp, BooleanSupplier fire, BooleanSupplier hold){
        //?Something wants the shooter spun up, and there are balls to shoot
        BooleanSupplier wantPrepare = () -> !hold.getAsBoolean()
                && !subsystems.intake.empty()
                && (spinUp.getAsBoolean() || subsystems.intake.full() || inBufferZone());

        //?An auto shot also needs the turret on target, so it doesn't dump balls while the turret is still swinging.
        //?Shoot when asked OR the robot is ready in a hot zone, as long as a shooter is at speed
        BooleanSupplier readyToShoot = () -> !hold.getAsBoolean()
                && !subsystems.intake.empty()
                && (fire.getAsBoolean() || (inHotZone() && aimed()))
                && (subsystems.nectar.atVelocity() || subsystems.pollen.atVelocity());

        return new StateMachine<>(Shot.IDLE)
                /*--- states ---*/
                //?IDLE: flywheels idle, gates closed, only track in the buffer zone (or always in auto)
                .onEnter(Shot.IDLE, () -> {
                    subsystems.transfer.closeGates();
                    wasInBuffer = inBufferZone();
                    turretCmd.setTrack(trackWhenIdle || wasInBuffer);
                })
                .state(Shot.IDLE, () -> {
                    subsystems.nectar.idleShoot();
                    subsystems.pollen.idleShoot();
                    boolean inBuffer = inBufferZone();
                    if(inBuffer != wasInBuffer){
                        turretCmd.setTrack(trackWhenIdle || inBuffer);
                        wasInBuffer = inBuffer;
                    }
                })

                //?PREPARE: spin up both shooters and aim, gates stay closed so the transfer can still load balls
                .onEnter(Shot.PREPARE, subsystems.transfer::closeGates)
                .state(Shot.PREPARE, () -> {
                    subsystems.nectar.shoot();
                    subsystems.pollen.shoot();
                    turretCmd.setTrack(true);
                })

                //?SHOOT: open the gate of whichever shooter is at speed and feed the balls in
                .state(Shot.SHOOT, () -> {
                    if(subsystems.nectar.atVelocity()){
                        subsystems.transfer.openNectarGate();
                    } else {
                        subsystems.transfer.closeNectarGate();
                    }
                    if(subsystems.pollen.atVelocity()){
                        subsystems.transfer.openPollenGate();
                    } else {
                        subsystems.transfer.closePollenGate();
                    }
                    subsystems.nectar.shoot();
                    subsystems.pollen.shoot();
                    turretCmd.setTrack(true);
                    subsystems.transfer.fastTransfer();
                    subsystems.intake.intake();
                })
                //!Stop feeding as soon as it leaves SHOOT, the intake/auto takes it back from here
                .onExit(Shot.SHOOT, () -> {
                    subsystems.transfer.stop();
                    subsystems.intake.stopIntake();
                    subsystems.transfer.closeGates();
                })

                /*--- transitions ---*/
                //?Hold (outtaking) beats everything
                .transitionFromAny(Shot.IDLE, hold)

                .transition(Shot.IDLE, Shot.PREPARE, wantPrepare)

                .transition(Shot.PREPARE, Shot.SHOOT, readyToShoot)
                .transition(Shot.PREPARE, Shot.IDLE, () -> !wantPrepare.getAsBoolean())

                //Empty goes straight to IDLE, otherwise drop back to PREPARE until it's ready again
                .transition(Shot.SHOOT, Shot.IDLE, subsystems.intake::empty)
                .transition(Shot.SHOOT, Shot.PREPARE, () -> !readyToShoot.getAsBoolean());
    }

    /* ---------- HOT ZONES ---------- */
    /**True while auto shooting is on and the robot center is in an active hot zone.*/
    public boolean inHotZone(){
        return autoShoot && HotZones.inActiveZone(hotZones, subsystems.drive.getPose());
    }

    /**True while auto shooting is on and the robot center is in an active buffer zone (the hot zone counts too).*/
    public boolean inBufferZone(){
        return autoShoot && HotZones.inActiveZone(bufferZones, subsystems.drive.getPose());
    }

    /**True if the turret is close enough to the target for an automatic shot.*/
    public boolean aimed(){
        return subsystems.turret.aimedAtTarget(Constants.AUTO_SHOOT_AIM_TOLERANCE);
    }

    /* ---------- GETTERS AND SETTERS ---------- */
    public void setAutoShoot(boolean autoShoot){
        this.autoShoot = autoShoot;
    }
    public boolean getAutoShoot(){
        return autoShoot;
    }

    /**Auto should set this true so IDLE doesn't turn the turret tracking off.*/
    public void setTrackWhenIdle(boolean trackWhenIdle){
        this.trackWhenIdle = trackWhenIdle;
    }
    public boolean getTrackWhenIdle(){
        return trackWhenIdle;
    }

    public CollisionBox[] getHotZones(){
        return hotZones;
    }
    public CollisionBox[] getBufferZones(){
        return bufferZones;
    }
}
