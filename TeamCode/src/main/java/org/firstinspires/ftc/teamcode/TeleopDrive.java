package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * BIOBUZZ TeleOp — robot-centric mecanum drive with heading hold, intake and shooter.
 *
 * <p>Telemetry goes to the Driver Station, FTC Dashboard, and Panels all at once. Panels:
 * {@code http://192.168.43.1:8001}. FTC Dashboard: {@code http://192.168.43.1:8080/dash}. The
 * {@code public static} fields below are marked {@code @Config}, so they can be tuned live in
 * Dashboard while the robot runs (they reset when the app restarts or code is redeployed).</p>
 *
 * <p>Controls (gamepad 1):
 * left stick     - drive forward/back and strafe
 * right stick X  - turn
 * left bumper    - press once: spin up the shooter; the flapper feeds by itself when at speed.
 *                  With field aiming on (FieldSettings.USE_FIELD_AIM), the robot also turns to
 *                  face the hive, picks its speed from the distance, and feeds once aimed.
 *                  (While held it also puts the drive in slow mode.)
 * right stick X  - while aiming: turning yourself cancels the aim (the shot keeps going)
 * left trigger   - stop shooter, flapper and intake
 * right bumper   - hold: run the outside intake
 * right trigger  - hold: reverse the intake (clear a jam)
 * options        - reset the heading
 *
 * Before Start: X = blue, B = red. Dpad left = robot is at spot 1, dpad right = spot 2,
 * dpad up = carry on from where the auto ended (picked by itself after an auto),
 * dpad down = position unknown (no aiming).
 */
@Config
@TeleOp(name = "TeleopDrive", group = "BIOBUZZ")
public class TeleopDrive extends FTC30741Base {

    // Driving at full power all the time makes fine positioning (lining up on the Hive,
    // Flowers, etc.) hard. Holding the left bumper scales everything down for precision.
    // Live-tunable from FTC Dashboard or Panels.
   public static double MaxDriveSpeed = 0.85;
    public static double SLOW_MODE_SCALE = 0.4;
    // Stick values smaller than this count as 0, so a worn stick that rests a little off
    // center doesn't make the robot creep.
    public static double STICK_DEADBAND = 0.05;
    // The shooter numbers (SHOOTER_SPEED, SETTLE_MS, KICK_PERCENT, pause settings) now live in
    // ShotController, shared with Spot1 and Spot2 - tune them in Dashboard under ShotController.

    // FTC teleop periods are 2:00 (120s). These fire a one-time rumble + LED color change as
    // warnings, instead of checking a driver's own watch/count. Live-tunable.
    public static double WARNING_SECONDS_LEFT = 20.0;
    public static double FINAL_WARNING_SECONDS_LEFT = 5.0;
    private static final double TELEOP_DURATION_SECONDS = 120.0;
    private boolean warningGiven = false;
    private boolean finalWarningGiven = false;
    private ShotController shot;                 // shooter spin-up and feeding, shared with the autos
    private boolean reverseWasActive = false;    // right trigger held last loop
    private boolean aiming = false;              // turning to face the hive for this shot
    private final ElapsedTime aimTimer = new ElapsedTime();
    // Loop timing (shown in Panels): how long one pass of the main loop takes.
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;
    private double maxLoopMs = 0;


    private TelemetryManager panelsTelemetry;

    @Override
    public void runOpMode() throws InterruptedException {
        // Mirror telemetry to Panels, FTC Dashboard, and the Driver Station all at once.
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Drive, outside intake ("Intake"), shooter ("shooter" + "shooter2") and inside intake
        // ("flapper"). Parts missing from the configuration just do nothing (robot 2).
        initOpMode(true, true, true, true, false, true);
        shot = new ShotController(shooter, conveyor,vision, intake);
        initOdometry();   // the Pinpoint: where the robot is on the field (see FieldSettings)

        panelsTelemetry.debug("Ready - press START");
        panelsTelemetry.update(telemetry);
        // Before Start: pick the alliance and where the robot is (see the controls above).
        int startSpot = waitForStartPickingField(true,
                FieldTracker.hasSavedPose() ? SPOT_FROM_AUTO : SPOT_UNKNOWN);
        startFieldTracking(startSpot);
        loopTimer.reset();
        while (opModeIsActive()) {
            loopMs = loopTimer.milliseconds();   // time since the start of the previous pass
            loopTimer.reset();
            maxLoopMs = Math.max(maxLoopMs, loopMs);
            field.update();
            engageDrive();
            runIntake();
            reverseIntake();
            shootBalls();
            stopShooting();
            showTelemetry();
            reverseFlapper();
            checkEndgameWarnings();
            runFlowerFlapper();
        }
    }

    public void engageDrive() {
        if (gamepad1.options) {
            drive.resetHeading();
        }

        double slowModeScale = gamepad1.left_bumper ? SLOW_MODE_SCALE : 1.0;
        double forward = deadband(gamepad1.left_stick_y) * MaxDriveSpeed * slowModeScale;
        double strafe = deadband(gamepad1.left_stick_x) * MaxDriveSpeed * slowModeScale;
        double turn = deadband(gamepad1.right_stick_x) * MaxDriveSpeed * slowModeScale;

        if (aiming && turn != 0) {
            stopAiming();   // the driver is turning: they're in charge now
        }
        if (aiming) {
            // Keep the front pointed at the hive; the driver can still drive and strafe.
            drive.driveRobotCentric(forward, strafe, FieldTracker.turnPowerFor(field.aimErrorDeg()));
            return;
        }
        drive.driveRobotCentricHeadingHold(forward, strafe, turn);
    }


    /** Returns 0 for tiny stick values (see STICK_DEADBAND), otherwise the value unchanged. */
    private double deadband(double stick) {
        return Math.abs(stick) < STICK_DEADBAND ? 0 : stick;
    }

    public void runIntake() {
        if (intake != null && gamepad1.right_bumper) {
            intake.setDirectionForward();
            intake.setPower(0.5);
            //conveyor.setDirectionForward();
            //conveyor.setPower(1.0);
        }
    }
    public void reverseShooter() {
        if (shooter != null && gamepad1.b) {
            shooter.setDirectionReverse();
            shooter.setPower(1.0);
        }
    }
    public void reverseFlapper() {
        if (conveyor != null && gamepad1.a) {
            conveyor.setDirectionForward();
            conveyor.setPower(1.0);
        }
    }

    public void runFlowerFlapper() {
        if (flowerFlapper == null) {
            return;   // not set up in initOpMode
        }
        if (gamepad1.x) {
            flowerFlapper.setPosition(1);
        }
        else
            flowerFlapper.setPosition(0.1);
    }

    public void reverseIntake() {
        boolean active = gamepad1.right_trigger > 0;
        if (intake != null && active) {
            intake.setDirectionReverse();
            intake.setPower(0.75);
           //conveyor.setDirectionReverse();
           //conveyor.setPower(1.0);
            //shooter.setReverseDirection();
            //shooter.setPower(1.0);
            shot.cancel();      // the reverse control owns the conveyor now
        } else if (intake != null && reverseWasActive) {
            // Trigger just released: stop everything it was running, once.
            intake.setPower(0);
            conveyor.setPower(0);
            shooter.setPower(0);
        }
        reverseWasActive = active;
    }

    public void Odometry() {
        if (odo == null) {
            return;   // call initOdometry() in runOpMode() first
        }
        odo.update();

        Pose2D pos = odo.getPosition();
        double xInches = pos.getX(DistanceUnit.INCH);
        double yInches = pos.getY(DistanceUnit.INCH);
        double headingDeg = pos.getHeading(AngleUnit.DEGREES);

        telemetry.addData("Status", odo.getDeviceStatus());
        telemetry.addData("X (in)", "%.2f", xInches);
        telemetry.addData("Y (in)", "%.2f", yInches);
        telemetry.addData("Heading (deg)", "%.2f", headingDeg);
        telemetry.update();
    }

    public void shootBalls() {
        if (shooter == null) {
            return;
        }
        // Left bumper (one press): start the shooter. The conveyor runs BY ITSELF whenever both
        // wheels are up to speed - no second press. ShotController does the rest every loop.
        if (gamepad1.leftBumperWasPressed()) {
            if (intake != null) {
                intake.setPower(0);
            }
            if (field.canAim()) {
                // Speed from the distance to the hive; hold the balls until we face it.
                shot.start(field.shotSpeed());
                shot.setFeedAllowed(false);
                aiming = true;
                aimTimer.reset();
            } else {
                shot.start();   // the flapper starts by itself once the wheel is at speed
            }
        }
        if (aiming && !shot.isRunning()) {
            aiming = false;     // the shot was stopped or cancelled
        }
        if (aiming && !shot.isFeedAllowed()
                && (field.isAimed() || aimTimer.milliseconds() >= FieldSettings.AIM_TIMEOUT_MS)) {
            shot.setFeedAllowed(true);   // aimed (or gave up aiming): feed
        }
        shot.update();
    }

    private void stopAiming() {
        aiming = false;
        shot.setFeedAllowed(true);
    }

    public void stopShooting() {
        if (shooter != null && gamepad1.left_trigger_pressed) {
            shot.stop();
            aiming = false;
            if (intake != null) {
                intake.setPower(0);
            }
        }
    }

    public void showTelemetry() {
        // Same shooter and intake lines as the "Test - Shooter and Intakes" OpMode.
        if (shooter != null) {
            double ticksPerSec = shooter.getShooterMotorVelocity();
            panelsTelemetry.addData("Shooter", shot.isRunning() ? "ON" : "off");
            panelsTelemetry.addData("Target speed (ticks/s)", String.format("%.0f", shooter.getTargetVelocity()));
            panelsTelemetry.addData("Shooter ticks/s", String.format("%.0f", ticksPerSec));
            panelsTelemetry.addData("Shooter RPM", String.format("%.0f",
                    ticksPerSec / TestShooterAndIntakes.TICKS_PER_REV * 60.0));
            // A motor port can't measure its own voltage, so this is the battery voltage the
            // hub feeds the shooter motor (it dips when the shooter pulls hard).
            panelsTelemetry.addData("Shooter volts (battery)", String.format("%.2f", drive.getBatteryVoltage()));
            panelsTelemetry.addData("Shooter amps", String.format("%.2f", shooter.getShooterMotorAmps()));
            panelsTelemetry.addData("Shooter2 amps", shooter.hasShooter2()
                    ? String.format("%.2f", shooter.getShooter2MotorAmps()) : "no shooter2");
            panelsTelemetry.addData("At speed", shooter.atSpeed());
        }
        boolean reversing = gamepad1.right_trigger > 0;
        panelsTelemetry.addData("Outside intake", reversing ? "REVERSE" : (gamepad1.right_bumper ? "ON" : "off"));
        panelsTelemetry.addData("Inside intake", reversing ? "REVERSE" : (shot.isFeeding() ? "ON" : "off"));
        // Flower flapper: "NOT FOUND" = no Servo named "FlowerFlapper" in the robot config.
        if (flowerFlapper != null && flowerFlapper.isOnRobot()) {
            panelsTelemetry.addData("Flower flapper", String.format("found, set to %.2f, X %s",
                    flowerFlapper.getLastPosition(), gamepad1.x ? "held" : "not held"));
        } else {
            panelsTelemetry.addData("Flower flapper", "NOT FOUND (needs a Servo named FlowerFlapper in the config), X "
                    + (gamepad1.x ? "held" : "not held"));
        }

        // Where the robot thinks it is. Use "hive distance" to fill in FieldSettings.FIELD_SPEED_TABLE.
        panelsTelemetry.addData("alliance", FieldSettings.alliance);
        panelsTelemetry.addData("field position from", field.getSource());
        if (field.isKnown()) {
            panelsTelemetry.addData("X / Y (in)", String.format("%.1f / %.1f", field.x(), field.y()));
            panelsTelemetry.addData("field heading (deg)", String.format("%.1f", field.headingDeg()));
            panelsTelemetry.addData("hive distance (in)", String.format("%.1f", field.hiveDistance()));
            panelsTelemetry.addData("turn to face hive (deg)", String.format("%.1f", field.aimErrorDeg()));
        }
        panelsTelemetry.addData("field aiming", FieldSettings.USE_FIELD_AIM ? (aiming ? "AIMING" : "on") : "off");
        panelsTelemetry.update(telemetry);   // send it all to Panels, Dashboard and the Driver Station
    }
    private void checkEndgameWarnings() {
        double secondsLeft = TELEOP_DURATION_SECONDS - now();

        if (!warningGiven && secondsLeft <= WARNING_SECONDS_LEFT) {
            warningGiven = true;
            gamepad1.rumbleBlips(2);
            gamepad1.setLedColor(1, 1, 0, Gamepad.LED_DURATION_CONTINUOUS); // yellow
        }

        if (!finalWarningGiven && secondsLeft <= FINAL_WARNING_SECONDS_LEFT) {
            finalWarningGiven = true;
            gamepad1.rumble(1.0, 1.0, 800);
            gamepad1.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS); // red
        }
    }
}
