package org.firstinspires.ftc.team2844.teleops;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.vcs.valleylib.core.command.Command;
import com.vcs.valleylib.core.command.Commands;
import com.vcs.valleylib.core.command.InstantCommand;
import com.vcs.valleylib.core.fsm.StateMachine;
import com.vcs.valleylib.ftc.RobotContainer;
import com.vcs.valleylib.ftc.input.CommandGamepad;
import com.vcs.valleylib.ftc.input.Trigger;

import org.firstinspires.ftc.team2844.autos.AutoPaths;
import org.firstinspires.ftc.team2844.commands.CommandFactory;
import org.firstinspires.ftc.team2844.commands.drive.GoToCmd;
import org.firstinspires.ftc.team2844.commands.shoot.ShooterFactory;
import org.firstinspires.ftc.team2844.commands.turret.DefaultTurretCmd;
import org.firstinspires.ftc.team2844.helpers.Constants;
import org.firstinspires.ftc.team2844.helpers.Subsystems;
import org.firstinspires.ftc.team2844global.GlobalConstants;
import org.firstinspires.ftc.team2844global.MatchInfo;
import org.firstinspires.ftc.team2844global.collision.CollisionBox;

//TODO Driver practice time with the finished teleop
public class TeleOpContainer extends RobotContainer {
    public enum Cycle {IDLE, INTAKE, SHOOT, OUTTAKE}

    Subsystems subsystems;

    /* ---------- Controller and Buttons ---------- */
    CommandGamepad driver;
    CommandGamepad operator;

    /*--- driver ---*/
    final Trigger shootButton;
    final Trigger flowerRampButton;
    final Trigger intakeButton;
    final Trigger outtakeButton;
    final Trigger resetIMUButton;
    final Trigger resetPoseButton;
    final Trigger parkButton;
    final Trigger goToButton;

    /*--- operator/oh crap ---*/
    final Trigger aimButton;
    final Trigger turretLeftButton;
    final Trigger turretRightButton;
    final Trigger turretCenterButton;
    final Trigger switchManual;
    final Trigger relativeSwitch;
    final Trigger autoShootSwitch;

    /* ---------- Shooter ---------- */
    /**Builds the shooter state machine and owns the hot zones (see ShooterFactory).*/
    final ShooterFactory shooter;
    /**Runs next to teleOpCycle, so the robot can spin up/aim/shoot while driving and intaking.*/
    StateMachine<ShooterFactory.Shot> shooterCycle;
    /**Set when the driver taps shoot, cleared when the robot is empty or the driver goes back to intaking.*/
    boolean shootRequested = false;


    StateMachine<Cycle> teleOpCycle;
    CommandFactory factory;

    final Pose resetPose;
    DefaultTurretCmd defaultTurretCmd;
    private ElapsedTime transferTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);

    public TeleOpContainer(Subsystems subsystems, Gamepad gamepad1, Gamepad gamepad2) {
        this.subsystems = subsystems;
        factory = new CommandFactory(subsystems);
        defaultTurretCmd = new DefaultTurretCmd(subsystems.turret, subsystems.vision);
        resetPose = (MatchInfo.alliance == GlobalConstants.BLUE_ALLIANCE)
                ?new Pose(144.0-(Constants.ROBOT_LENGTH/2.0), Constants.ROBOT_WIDTH/2.0, Math.toRadians(180.0))
                :new Pose(Constants.ROBOT_LENGTH/2.0, (144-Constants.ROBOT_WIDTH/2.0), Math.toRadians(0.0));

        this.driver = CommandGamepad.forLogitechF310(gamepad1);
        this.operator = CommandGamepad.forLogitechF310(gamepad2);

        /* ---------- CONTROLLER BINDINGS ---------- */
        // ----- DRIVER ----- //
        this.shootButton = driver.rightBumper();
        this.flowerRampButton = driver.leftBumper();
        this.intakeButton = driver.rightTriggerButton(0.05); //runs the intake
        this.outtakeButton = driver.leftTriggerButton(0.05); //runs the intake backwards
        this.resetIMUButton = driver.guide();
        this.resetPoseButton = driver.start();
        this.parkButton = driver.dpadDown();
        this.goToButton = driver.a();

        // ----- OPERATOR ----- //
        this.aimButton = operator.rightBumper();//Automatically aims at expected target position, then apriltag target position
        this.turretLeftButton = operator.x();   //turns the turret to the Left of robot
        this.turretCenterButton = operator.a(); //turns the turret to face center of robot
        this.turretRightButton = operator.b();  //turns the turret to face Right of robot
        this.switchManual = operator.y();      //Lets the state Machine take back over
        this.relativeSwitch = operator.leftBumper();
        this.autoShootSwitch = operator.dpadUp(); //Turns hot zone auto shooting on/off


        /* ---------- SHOOTER ---------- */
        //!MatchInfo.alliance has to be set before this (TeleOpBase does it first thing)
        shooter = new ShooterFactory(subsystems, defaultTurretCmd, MatchInfo.alliance);

        //?Tapping shoot spins up and aims until the robot is empty (or the driver goes back to intaking).
        //?Holding it feeds the balls in. Hot zones do both on their own (see ShooterFactory).
        shootButton.onTrue(new InstantCommand(() -> shootRequested = !subsystems.intake.empty()));
        intakeButton.onTrue(new InstantCommand(() -> shootRequested = false));
        new Trigger(subsystems.intake::empty).onTrue(new InstantCommand(() -> shootRequested = false));

        shooterCycle = shooter.getStateMachine(
                () -> shootRequested,
                shootButton,
                () -> teleOpCycle.isIn(Cycle.OUTTAKE));
        Trigger feeding = new Trigger(shooterCycle.in(ShooterFactory.Shot.SHOOT));

        Trigger ballToTransfer = new Trigger(() ->
                teleOpCycle.getTimeInState() > 0.5
                        && subsystems.intake.getCurrent() > subsystems.intake.getAverageCurrent() + (Constants.CURRENT_THRESHOLD)
        );
        ballToTransfer.onTrue(new InstantCommand(()->transferTimer.reset()));

        //TODO Implement sensorless transfer: run the transfer until its current spikes instead of on a timer
        Trigger runTransfer = new Trigger(()->
                (teleOpCycle.isIn(Cycle.INTAKE)
                || teleOpCycle.isIn(Cycle.IDLE))
                && transferTimer.milliseconds() <= 400);
        runTransfer.whileTrue(subsystems.transfer.runEnd(subsystems.transfer::fastTransfer, subsystems.transfer::stop));

        //?This machine only runs the intake side. The shooter (flywheels, gates, turret tracking) is shooterCycle.
        teleOpCycle = new StateMachine<>(Cycle.IDLE) //initial state
                /*--- states ---*/
                //?IDLE: stop the intake (unless it is spitting out an extra ball)
                .state(Cycle.IDLE, () -> {
                    if(!subsystems.intake.overfull()) {
                        subsystems.intake.stopIntake();
                    }
                })
                //?INTAKE: turn on the intake
                .state(Cycle.INTAKE, subsystems.intake::intake)

                //?SHOOT: hands off the intake and transfer, the shooter machine is feeding balls with them
                .state(Cycle.SHOOT, () -> {})

                //?OUTTAKE: spits out the balls
                // Reached by force state on button press
                .state(Cycle.OUTTAKE, () ->{
                    subsystems.transfer.spitTransfer();
                    subsystems.intake.outtake();
                })
                .onExit(Cycle.OUTTAKE, ()-> {
                    subsystems.intake.stopIntake();
                    subsystems.transfer.stop();
                })

                /*--- shooter ---*/
                //Let go of the intake while the shooter feeds, then go back to whatever the driver is holding
                //Declared first so it wins over the intake button in the same loop
                .transition(Cycle.IDLE, Cycle.SHOOT, feeding)
                .transition(Cycle.INTAKE, Cycle.SHOOT, feeding)
                .transition(Cycle.SHOOT, Cycle.INTAKE, feeding.negate().and(intakeButton))
                .transition(Cycle.SHOOT, Cycle.IDLE, feeding.negate())

                /*--- transition buttons ---*/
                //?Intake
                //acts like an intake button with proper procedure
                .transition(Cycle.IDLE, Cycle.INTAKE, intakeButton)
                .transition(Cycle.INTAKE, Cycle.IDLE, intakeButton.negate());

        configureBindings();
    }

    @Override
    public void configureBindings() {
        configureDefaults();
        configureDriving();
        configureIntake();
        configureShooting();
        configureOperator();
    }

    @Override
    public Command getAutonomousCommand() {
        return null;
    }

    public void configureDefaults(){
        /*--- defaults ---*/
        //drive in fieldCentric
        subsystems.drive.setDefaultCommand(subsystems.drive.run(
                () -> subsystems.drive.driveFieldCentric(
                        -driver.leftY(),
                        -driver.leftX(),
                        -driver.rightX()
                )
        ));
        subsystems.turret.setDefaultCommand(defaultTurretCmd);


        /*--- triggers ---*/
        //?Change Target Trigger
        //Always checks the position of the robot and changes the pipeline and target based on that
        Trigger audienceSide = new Trigger(
                () -> subsystems.drive.getPose().y() < 72);

        //when the robot goes to the audience side, set the pipeline and target
        audienceSide.onTrue(
                new InstantCommand(() ->subsystems.vision.setPipeline(MatchInfo.alliance + GlobalConstants.AUDIENCE_SIDE))
                .andThen(() ->MatchInfo.changeSide(GlobalConstants.AUDIENCE_SIDE)));
        //when the robot goes to the back side, set the pipeline and target
        audienceSide.onFalse(new InstantCommand(() ->subsystems.vision.setPipeline(MatchInfo.alliance + GlobalConstants.BACK_SIDE))
                .andThen(() ->MatchInfo.changeSide(GlobalConstants.BACK_SIDE)));


        //?Lock Turret Trigger
        //Locks the turret if it is under the targets so that the turret doesn't spin rapidly
        Trigger lockTurret = new Trigger(
                () -> (48.0 < subsystems.drive.getPose().x() && subsystems.drive.getPose().x() < 96.0)
                        && (54.0 < subsystems.drive.getPose().y() && subsystems.drive.getPose().y() < 90.0)
        );

        lockTurret.onTrue(new InstantCommand(
                ()->defaultTurretCmd.setLocked(true)));
        lockTurret.onFalse(new InstantCommand(
                ()->defaultTurretCmd.setLocked(false)));


    }

    public void configureDriving(){
        resetIMUButton.onTrue(
                Commands.runOnce(subsystems.drive::resetHeading)
        );

        resetPoseButton.onTrue(
                Commands.runOnce(()->subsystems.drive.setPose(resetPose))
        );

        parkButton.whileTrue(
                new GoToCmd(subsystems.drive,
                        () ->subsystems.drive.autoRoute(subsystems.drive.getPose(), AutoPaths.park(AutoPaths.getField())), 1.0)
                        .andThen(Commands.run(() -> {}, subsystems.drive))
        );

        goToButton.whileTrue(
                new GoToCmd(subsystems.drive,
                        () ->subsystems.drive.autoRoute(subsystems.drive.getPose(),
                                (MatchInfo.side == GlobalConstants.BACK_SIDE)
                                        ? AutoPaths.backShoot(MatchInfo.alliance)
                                        : AutoPaths.audienceShoot(MatchInfo.alliance)), 1.0)
                        .andThen(Commands.run(() -> {}, subsystems.drive))
        );
    }

    public void configureIntake(){
        outtakeButton.onTrue(new InstantCommand(() ->{
            if(!teleOpCycle.isIn(Cycle.OUTTAKE)){
                teleOpCycle.forceState(Cycle.OUTTAKE);
            }
        }));

        outtakeButton.onFalse(new InstantCommand(()->{
            if(teleOpCycle.isIn(Cycle.OUTTAKE)){
                Cycle back = teleOpCycle.getPreviousState();
                teleOpCycle.forceState((back == null || back == Cycle.OUTTAKE)? Cycle.IDLE: back);
            }
        }));

        flowerRampButton.onTrue(Commands.runOnce(() -> {
            if (subsystems.intake.isFlowerRampUp())
                subsystems.intake.flowerRampDown();
            else
                subsystems.intake.flowerRampUp();
        }));
    }

    public void configureShooting(){
        //!Uses a single default command that can be modified to do different things so that the statemachine can't steal the requirement

        turretLeftButton.onTrue(new InstantCommand(() -> {
            defaultTurretCmd.setDegrees(90.0);
            defaultTurretCmd.setManual(true);
        }));
        turretCenterButton.onTrue(new InstantCommand(() -> {
            defaultTurretCmd.setDegrees(0.0);
            defaultTurretCmd.setManual(true);
        }));
        turretRightButton.onTrue(new InstantCommand(() -> {
            defaultTurretCmd.setDegrees(-90.0);
            defaultTurretCmd.setManual(true);
        }));
        switchManual.onTrue(new InstantCommand(() -> defaultTurretCmd.setManual(!defaultTurretCmd.getManual())));
        relativeSwitch.onTrue(new InstantCommand(() -> defaultTurretCmd.setRelative(!defaultTurretCmd.getRelative())));

        aimButton.onTrue(new InstantCommand(() -> {
            defaultTurretCmd.setManual(false);
            defaultTurretCmd.setTrack(true);
        }));

        autoShootSwitch.onTrue(new InstantCommand(() -> shooter.setAutoShoot(!shooter.getAutoShoot())));
    }

    public void configureOperator(){

    }

    private Trigger when(TeleOpContainer.Cycle c, Trigger button){
        return button.and(teleOpCycle.in(c));
    }

    public Command getStateMachine(){
        return teleOpCycle;
    }

    public Command getShooterMachine(){
        return shooterCycle;
    }

    /* ---------- GETTERS FOR TELEMETRY ---------- */
    public ShooterFactory.Shot getShooterState(){
        return shooterCycle.getState();
    }

    public boolean isAutoShootOn(){
        return shooter.getAutoShoot();
    }

    public boolean isInHotZone(){
        return shooter.inHotZone();
    }

    public boolean isInBufferZone(){
        return shooter.inBufferZone();
    }

    public CollisionBox[] getHotZones(){
        return shooter.getHotZones();
    }

    public CollisionBox[] getBufferZones(){
        return shooter.getBufferZones();
    }
}