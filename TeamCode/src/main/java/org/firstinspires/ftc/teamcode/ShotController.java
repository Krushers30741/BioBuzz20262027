package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;

/**
 * Spins up the shooter and feeds the balls, shared by TeleopDrive, Spot1 and Spot2.
 *
 * <p>Use it like this:
 * <pre>
 *   shot = new ShotController(shooter, conveyor);
 *   shot.start();          // begin spinning up
 *   shot.update();         // call EVERY loop - checks the wheel and runs the conveyor
 *   shot.stop();           // stop shooter and conveyor
 * </pre>
 * An autonomous can instead call {@code shot.run(seconds, this::opModeIsActive)}, which does
 * start / update-until-time-is-up / stop in one call.</p>
 *
 * <p>How it feeds: the conveyor stays off until the flywheel is at speed and has stayed there for
 * SETTLE_MS. Then it runs. When a ball pulls the wheel DIP_TRIGGER_PERCENT or more below
 * SHOOTER_SPEED, the target is raised by KICK_PERCENT until the wheel is back at SHOOTER_SPEED;
 * with PAUSE_AFTER_EACH_BALL the conveyor also stops until the speed is back and settled.</p>
 *
 * <p>Speed from distance: when USE_DISTANCE_SPEED is true, start() asks the camera how far away
 * our alliance's tags are and looks up the wheel speed in SHOOTER_TABLE (see ShooterSpeedTable).
 * If the camera can't see a tag, it uses SHOOTER_SPEED like before. The speed is picked once, at
 * start(), so it doesn't change in the middle of a volley. Fill in the table with the
 * "Utility - Shooter Distance Tuner" OpMode (steps in SHOOTER-DISTANCE-TUNING.md).</p>
 *
 * <p>All the numbers below are {@code @Config}: tune them live in FTC Dashboard under
 * ShotController. They reset when the app restarts or code is redeployed.</p>
 */
@Config
public class ShotController {

    // Target wheel speed in ticks/second. Used when USE_DISTANCE_SPEED is false, or when the
    // camera can't see one of our alliance's tags.
    public static double SHOOTER_SPEED = 1240;  // was 1280 (best backed up to the wall in front of the hive, Dec 1); +10 on Dec 4

    // ---- Speed from distance ----
    // Turn this on once SHOOTER_TABLE below has real, tuned numbers in it.
    public static boolean USE_DISTANCE_SPEED = false;
    // Which tags to measure to: "red" or "blue" (see VisionSystem.getCurrentDistance).
    public static String ALLIANCE = "blue";
    // Each row is {distance in inches, wheel speed in ticks/second}, closest first. Distance is from
    // the center of the robot, using the camera position in RobotSettings (from the camera lens
    // while those numbers are 0). Change the camera numbers = re-tune this table.
    // Distance is what VisionSystem.getCurrentDistance() reports - use the Shooter Distance Tuner
    // to read it, not a tape measure. These numbers are PLACEHOLDERS until the team tunes them.
    public static final ShooterSpeedTable SHOOTER_TABLE = new ShooterSpeedTable(new double[][] {
            {24, 650},
            {36, 690},
            {48, 725},
            {60, 770},
            {72, 820},
            {96, 920},
    });
    // The wheel must stay at speed this long (ms) before the conveyor feeds a ball.
    public static double SETTLE_MS = 150;
    // Raise the target by KICK_PERCENT when a ball drags the speed down by DIP_TRIGGER_PERCENT.
    // Set KICK_PERCENT to 0 to turn the kick off.
    public static double KICK_PERCENT = 40;
    public static double DIP_TRIGGER_PERCENT = 3;
    // true = conveyor STOPS after each ball until the speed is back and settled. false = nonstop.
    public static boolean PAUSE_AFTER_EACH_BALL = true;
    // Safety: if the speed has not recovered this long (ms) after a dip, feed the next ball anyway.
    public static double PAUSE_TIMEOUT_MS = 500;
    // Safety: if the wheel has not reached speed this long (ms) after start(), feed anyway so a
    // shot can never wait forever on a wheel that will not get up to speed.
    public static double SPINUP_TIMEOUT_MS = 3000;

    private final Shooter shooter;
    private final Conveyor conveyor;
    private final VisionSystem vision;
    private final Intake intake;
    private boolean running = false;       // start() called, not stopped yet
    private boolean feedAllowed = true;    // false = hold the balls (the robot is still aiming)
    private boolean feeding = false;       // conveyor has been started for this shot
    private boolean paused = false;        // conveyor stopped, waiting for speed to recover
    private boolean wasAtSpeed = false;
    private boolean inDip = false;
    private int dipCount = 0;
    private double lowestInDip = 0;
    private double lastDipLowSpeed = 0;
    private double lastRecoveryMs = 0;
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime dipTimer = new ElapsedTime();
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private double shotSpeed = SHOOTER_SPEED;   // the speed picked for this volley
    private double shotDistance = 0;            // camera distance used for it (0 = none)

    public ShotController(Shooter shooter, Conveyor conveyor, VisionSystem vision, Intake intake) {
        this.shooter = shooter;
        this.conveyor = conveyor;
        this.vision = vision;
        this.intake = intake;
    }

    /**
     * True if this robot has a shooter and an inside intake to shoot with. On a robot without
     * them (like the second robot), start(), update(), stop() and run() just do nothing.
     */
    public boolean canShoot() {
        return shooter != null && shooter.isOnRobot() && conveyor != null && conveyor.isOnRobot();
    }

    /** Begin spinning up. The conveyor stays off until the wheel is at speed. */
    public void start() {
        if (!canShoot()) return;   // nothing to shoot with on this robot
        startAt(pickShotSpeed());
    }

    /** Begin spinning up at this exact speed (ticks/second), e.g. one picked from the field position. */
    public void start(double speed) {
        if (!canShoot()) return;
        shotDistance = 0;
        shooter.setDirectionForward();
        startAt(speed);
    }

    private void startAt(double speed) {
        shotSpeed = speed;
        feedAllowed = true;
        shooter.setForwardDirection();
        shooter.startVelocitySpinUp(shotSpeed);
        conveyor.setDirectionForward();
        conveyor.setPower(0.5);
        intake.setDirectionForward();
        intake.setPower(0.5);
        running = true;
        feeding = false;
        paused = false;
        wasAtSpeed = false;
        inDip = false;
        dipCount = 0;
        spinUpTimer.reset();
    }

    /**
     * Picks this volley's wheel speed: from SHOOTER_TABLE if distance mode is on and the camera
     * sees one of our tags, otherwise SHOOTER_SPEED.
     */
    private double pickShotSpeed() {
        shotDistance = 0;
        if (!USE_DISTANCE_SPEED || vision == null) {
            return SHOOTER_SPEED;
        }
        double distance = vision.getCurrentDistance(ALLIANCE);   // 0 means no tag seen
        if (distance <= 0) {
            return SHOOTER_SPEED;
        }
        shotDistance = distance;
        return SHOOTER_TABLE.speedFor(distance);
    }

    /** Call every loop. Does nothing unless start() has been called. */
    public void update() {
        if (!running || !canShoot()) {
            return;
        }
        boolean atSpeed = shooter.atSpeed();
        double lowest = shooter.getShooterMotorVelocity();

        if (atSpeed && !wasAtSpeed) {
            settleTimer.reset();            // just got to speed - start the settle clock
        }
        wasAtSpeed = atSpeed;

        if (!feeding) {
            // Start feeding once at speed and settled (or the spin-up safety timeout passes).
            boolean ready = atSpeed && settleTimer.milliseconds() >= SETTLE_MS;
            if (feedAllowed && (ready || spinUpTimer.milliseconds() >= SPINUP_TIMEOUT_MS)) {
                feeding = true;
                conveyor.setPower(1.0);
            }
            return;
        }

        // A ball pulled the speed down: kick the target up a few percent until the wheel is
        // back at shotSpeed, then go back to the normal target.
        if (!inDip && lowest < shotSpeed * (1 - DIP_TRIGGER_PERCENT / 100.0)) {
            inDip = true;
            dipCount++;
            dipTimer.reset();
            lowestInDip = lowest;
            if (PAUSE_AFTER_EACH_BALL) {
                conveyor.setPower(0);       // hold the next ball until speed is back
                paused = true;
            }
            if (KICK_PERCENT > 0) {
                shooter.startVelocitySpinUp(shotSpeed * (1 + KICK_PERCENT / 100.0));
            }
        }
        if (inDip) {
            lowestInDip = Math.min(lowestInDip, lowest);
            if (lowest >= shotSpeed) {
                inDip = false;
                lastDipLowSpeed = lowestInDip;
                lastRecoveryMs = dipTimer.milliseconds();
                shooter.startVelocitySpinUp(shotSpeed);
                settleTimer.reset();        // settle clock for the next ball
            }
        }
        // Resume feeding once recovered and settled, if pause mode was switched off, or if the
        // speed has not come back within PAUSE_TIMEOUT_MS.
        boolean recovered = !inDip && atSpeed && settleTimer.milliseconds() >= SETTLE_MS;
        boolean timedOut = dipTimer.milliseconds() >= PAUSE_TIMEOUT_MS;
        if (paused && (!PAUSE_AFTER_EACH_BALL || recovered || timedOut)) {
            conveyor.setPower(1.0);
            paused = false;
        }
    }

    /** Stop the shooter and the conveyor. */
    public void stop() {
        if (!canShoot()) {
            cancel();
            return;
        }
        shooter.setPower(0);
        conveyor.setPower(0);
        cancel();
    }

    /**
     * Stop this controller's logic WITHOUT touching the motors. TeleopDrive uses it when another
     * control (reverse) takes over the conveyor.
     */
    public void cancel() {
        running = false;
        feeding = false;
        paused = false;
        inDip = false;
    }

    /**
     * Autonomous helper: start, keep updating until seconds have passed (or isActive turns
     * false), then stop. Pass {@code this::opModeIsActive} from your OpMode. The time includes
     * the spin-up.
     */
    public void run(double seconds, BooleanSupplier isActive) {
        if (!canShoot()) return;   // no shooter on this robot: skip the shot, don't wait
        long end = System.nanoTime() + (long) (seconds * 1e9);
        start();
        while (isActive.getAsBoolean() && System.nanoTime() < end) {
            update();
        }
        stop();
    }

    /**
     * false = don't start feeding yet, even at speed (the robot is still turning to the hive).
     * start() sets it back to true.
     */
    public void setFeedAllowed(boolean allowed) {
        feedAllowed = allowed;
    }

    public boolean isFeedAllowed() {
        return feedAllowed;
    }

    public boolean isRunning() {
        return running;
    }

    public boolean isFeeding() {
        return feeding && !paused;      // conveyor is actually moving right now
    }

    public boolean isPaused() {
        return paused;
    }

    public boolean isKickActive() {
        return inDip;
    }

    public int getDipCount() {
        return dipCount;
    }

    public double getLastDipLowSpeed() {
        return lastDipLowSpeed;
    }

    public double getLastRecoveryMs() {
        return lastRecoveryMs;
    }

    /** The wheel speed picked for the current (or last) volley, in ticks/second. */
    public double getShotSpeed() {
        return shotSpeed;
    }

    /** The camera distance (inches) that speed came from, or 0 if it used SHOOTER_SPEED. */
    public double getShotDistance() {
        return shotDistance;
    }
}
