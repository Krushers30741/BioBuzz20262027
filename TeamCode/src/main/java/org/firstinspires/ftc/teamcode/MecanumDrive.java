
package org.firstinspires.ftc.teamcode;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.function.BooleanSupplier;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * Drives the robot around. Owns the four drive motors and the Control Hub's built-in IMU,
 * and does field-centric mecanum driving — pushing the stick "forward" always drives away
 * from the driver, even if the robot has spun around mid-match.
 */
@Config
public class MecanumDrive {

    // Back-right wheel runs slow while strafing, which turns the robot a bit. This boosts that
    // wheel's power in proportion to how hard you strafe. 1.0 = no change. Try 1.05, 1.1, ...
    // Tune live in FTC Dashboard (Configuration -> MecanumDrive), no redeploy needed.
    // Re-check this now that rightBack brakes like the other wheels: it may not be needed anymore.
    public static double RIGHT_BACK_STRAFE_TRIM = 1.0;

    // ---- Heading hold (keeps the robot pointed the same way while driving straight/strafing) ----
    // Turn it on/off live in FTC Dashboard (Configuration -> MecanumDrive).
    public static boolean HEADING_HOLD_ENABLED = false;
    // Turn power added per degree of heading error. 5 degrees off * 0.02 = 0.1 turn power.
    // Too small = still drifts. Too big = the robot wobbles side to side.
    public static double HEADING_KP = 0.02;
    // Damping: raise slightly (e.g. 0.001) only if it wobbles. Leave 0 to start.
    public static double HEADING_KD = 0.0;
    public static double HEADING_MAX_CORRECTION = 0.3;

    private boolean holdingHeading = false;
    private double targetHeadingDeg = 0.0;
    private double lastHeadingErrorDeg = 0.0;
    private long lastHoldNanos = 0;

    // Front-left wheel is the weak one when strafing LEFT only. Boosts it in proportion to the
    // stick. 1.0 = no change. Try 1.05, 1.1, ... (below 1.0 if it gets worse). Live in Dashboard.
    public static double LEFT_FRONT_STRAFE_LEFT_TRIM = 1.0;

    private final HardwareMap hardwareMap;
    private Telemetry telemetry;
    private final DcMotorEx leftFront, leftBack, rightFront, rightBack;
    private final IMU imu;
    // The Pinpoint, for driving a real distance (driveSquares / driveInches). null = no Pinpoint,
    // so those fall back to counting wheel ticks. Set by FTC30741Base.initOdometry().
    private GoBildaPinpointDriver pinpoint;

    // One field tile (square) is 23.5 inches (measured on the field, not quite 2 feet).
    public static double INCHES_PER_SQUARE = 23.5;
    // driveInches/driveSquares: slow down over the last this-many inches so the robot doesn't
    // slide past the spot, but never below MIN_DRIVE_POWER (too little power and it stalls).
    public static double SLOW_DOWN_INCHES = 12.0;
    public static double MIN_DRIVE_POWER = 0.2;
    // driveInches/driveSquares: build up to full power over this many seconds instead of jumping
    // straight to it. A hard launch can make the Pinpoint pods skip and read short. 0 = no ramp.
    public static double RAMP_UP_SECONDS = 1.0;   // was 0.5; robot 1 turned right on a hard start (Dec 4)
    // driveInches/driveSquares: the robot keeps rolling after the motors stop (about 6 in at 0.75
    // power on robot 2). So cut the motors early by the distance it will roll at its current speed:
    // roll = speed * speed / (2 * BRAKE_DECEL). BRAKE_DECEL is how fast it slows with the motors
    // braking, in inches per second per second. Bigger = cuts later. 0 = don't cut early.
    public static double BRAKE_DECEL = 90;
    // A bad Pinpoint reading can show a speed the robot can't really reach (robot 1, Dec 4: 73 in/s
    // after 0.2 s, which cut the motors after 0.5 in). Speeds above MAX_TRUSTED_SPEED (in/s) are
    // ignored for the early cut, and the early cut never happens before EARLIEST_CUT_FRACTION of
    // the distance (0.5 = halfway).
    public static double MAX_TRUSTED_SPEED = 60;
    // driveTicks stops after this many seconds even if a wheel hasn't counted its ticks (a wheel
    // with an unplugged encoder reads 0 forever). 0 = no time limit.
    public static double DRIVE_TICKS_TIMEOUT_SECONDS = 5;
    // driveTicks STRAIGHTNESS (Dec 5: robot drifted right in driveTicks, nothing was steering it).
    // 1) Easy start: build up to the asked power over this many seconds instead of jumping to it
    //    (a hard start turned robot 1 right on Dec 4). Starts at TICKS_RAMP_START of the power. 0 = no ramp.
    public static double TICKS_RAMP_UP_SECONDS = 0.5;
    public static double TICKS_RAMP_START = 0.3;
    // 2) Heading hold with the Control Hub's IMU (not the Pinpoint): on legs that don't turn, it
    //    keeps the robot pointed the way it was when the leg started. Works on its own, whatever
    //    HEADING_HOLD_ENABLED says (that one is for TeleOp). Turn power added per degree off.
    //    If the robot gets WORSE or wiggles hard with this on, set TICKS_HOLD_HEADING false in
    //    Dashboard: the hub direction in RobotSettings may be wrong (or lower TICKS_HEADING_KP).
    public static boolean TICKS_HOLD_HEADING = true;
    public static double TICKS_HEADING_KP = 0.02;
    public static double TICKS_HEADING_KD = 0.0;
    public static double TICKS_HEADING_MAX = 0.3;
    public static double EARLIEST_CUT_FRACTION = 0.5;
    // After stopping, if the robot is still more than FINISH_TOLERANCE_INCHES off the spot (short
    // or past it), creep back to it at FINISH_POWER for up to FINISH_SECONDS. false = don't.
    public static boolean FINISH_CORRECTION = true;
    public static double FINISH_TOLERANCE_INCHES = 0.75;
    public static double FINISH_POWER = 0.2;
    public static double FINISH_SECONDS = 1.5;
    // driveInches/driveSquares: keep the robot pointed the way it started, using the Pinpoint's
    // heading. Turn power added per degree it has drifted (3 degrees off * 0.02 = 0.06).
    // One value per robot (Dec 4: robot 1 tuned to 0.04 on the field; robot 2 stays at 0.02).
    public static double DRIVE_HEADING_KP_ROBOT1 = 0.04;
    public static double DRIVE_HEADING_KP_ROBOT2 = 0.02;
    // driveInches/driveSquares DAMPING: eases off the heading correction while the robot is already
    // turning back, so it doesn't swing past straight (the "drifts right, then overcorrects left"
    // wobble). Turn power taken off per degree/second it is turning back. One value per robot, so
    // robot 2 keeps driving exactly as before (0 = no damping).
    // HOW TO TUNE (FTC Dashboard -> MecanumDrive, while Find Square runs):
    //   1. Set this robot's DRIVE_HEADING_KP_ROBOT1/2 so it corrects firmly (it may swing past a little).
    //   2. Raise this robot's KD in small steps (0.001 at a time) until the swing past stops.
    //   3. Too much KD makes it slow and lazy to correct, or jittery: back off one step.
    // Dec 4: robot 1 tuned to 0.004 on the field.
    public static double DRIVE_HEADING_KD_ROBOT1 = 0.004;
    public static double DRIVE_HEADING_KD_ROBOT2 = 0.0;
    // driveInches/driveSquares: stay on the straight line it started on. If the robot slides off
    // to one side, push back toward the line: this much power per inch off, at most LINE_MAX.
    // Set HOLD_LINE to false to switch it off (do that if the Pinpoint push test isn't done:
    // a pod counting backward would push the robot the WRONG way).
    public static boolean HOLD_LINE = true;
    public static double LINE_KP = 0.05;
    public static double LINE_MAX = 0.3;
    // driveInches/driveSquares SAFETY STOPS, so a Pinpoint problem can't send the robot across the field:
    // give up after 1.5 s + this many seconds per square,
    public static double DRIVE_SECONDS_PER_SQUARE = 3.0;
    // stop if the Pinpoint has seen less than 1 inch of movement after this many seconds,
    public static double NO_MOVE_SECONDS = 1.0;
    // and stop if the robot has gone this many inches the WRONG way.
    public static double WRONG_WAY_INCHES = 3.0;

    /** Why the last driveInches/driveSquares stopped early, or "" if it finished normally. */
    public String lastDriveProblem = "";
    /** Last driveInches/driveSquares: how far the Pinpoint said the robot had gone when the motors were cut. */
    public double lastDriveEndedInches = 0;
    /** Last driveInches/driveSquares: seconds from start until the motors were cut. */
    public double lastDriveSeconds = 0;
    /** Last driveInches/driveSquares: raw pod counts when it started, to show the counts for that drive. */
    public int lastDriveStartCountX = 0, lastDriveStartCountY = 0;
    /** Last driveInches/driveSquares: robot speed (in/s) when the motors were cut. */
    public double lastDriveCutSpeed = 0;
    /** Last driveInches/driveSquares: how far along the line it ended up after the finish creep. */
    public double lastDriveFinalInches = 0;
    /** Last driveInches/driveSquares: heading (deg) at the start, when the motors were cut, and
     *  once it stopped rolling. Shows WHEN the robot turned: while driving, braking, or creeping. */
    public double lastDriveStartHeading = 0, lastDriveCutHeading = 0, lastDriveStoppedHeading = 0;
    /** Last driveInches/driveSquares: how far it was asked to go (inches). */
    public double lastDriveTargetInches = 0;
    public static int square = 450;
    /** The last Find Square result, kept until the robot app restarts so the next INIT screen can show it. */
    public static String lastDriveReport = "";

    public MecanumDrive(HardwareMap hw, Telemetry telemetry) {
        this.hardwareMap = hw;
        this.telemetry = telemetry;
        // TODO: make sure your robot configuration (Driver Station app -> Configure Robot)
        //   has motors with these exact names, or change the names below to match.
        leftFront = hw.get(DcMotorEx.class, "leftFront"); //Expansion Hub 1
        leftBack = hw.get(DcMotorEx.class, "leftBack"); //Expansion Hub 3
        rightBack = hw.get(DcMotorEx.class, "rightBack");//Control Hub 0
        rightFront = hw.get(DcMotorEx.class, "rightFront");//Control Hub 1

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
         rightBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);

        // All FOUR wheels brake when the stick is let go. (rightBack used to be missing here, so it
        // coasted while the others braked.)
        for (DcMotorEx motor : new DcMotorEx[]{leftFront, leftBack, rightFront, rightBack}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Built-in Control Hub IMU — used for field-centric drive below.
        // Which way the hub is mounted can differ between our robots, so it lives in
        // RobotSettings.java. How to pick the directions:
        //   https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html
        RobotSettings robot = RobotSettings.forThisRobot();
        imu = hw.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                robot.hubLogoFacing,
                robot.hubUsbFacing)));
    }

    /**
     * Drives the robot relative to the FIELD instead of relative to the robot's current
     * heading. Reads the IMU heading and rotates the stick input by it before mixing into
     * the four wheel powers.
     *
     * @param forward how much to drive forward/back (-1 to 1; pass -gamepad.left_stick_y)
     * @param strafe  how much to strafe left/right (-1 to 1; pass gamepad.left_stick_x)
     * @param turn    how much to rotate (-1 to 1; pass gamepad.right_stick_x)
     */
    public void driveFieldCentric(double forward, double strafe, double turn) {
        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        // Rotate the stick vector by -heading so "forward" means "away from the driver"
        // instead of "whichever way the robot's front currently points."
        // (strafe = x to the right, forward = y away from the driver, heading counter-clockwise.)
        // Check: robot turned 90 deg left + stick forward = the robot strafes RIGHT.
        double rotatedStrafe = strafe * Math.cos(-heading) - forward * Math.sin(-heading);
        double rotatedForward = strafe * Math.sin(-heading) + forward * Math.cos(-heading);

        // Same wheel mix as driveRobotCentric.
        double frontLeftPower = rotatedForward + rotatedStrafe + turn;
        double frontRightPower = rotatedForward - rotatedStrafe - turn;
        double backLeftPower = rotatedForward - rotatedStrafe + turn;
        double backRightPower = rotatedForward + rotatedStrafe - turn;

        // Scale all four down together (never up) so pushing two sticks at once can't push
        // any wheel's requested power over 1.0 and distort the direction the robot travels.
        double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));

        leftFront.setPower(frontLeftPower / max);
        rightFront.setPower(frontRightPower / max);
        leftBack.setPower(backLeftPower / max);
         rightBack.setPower(backRightPower / max);
    }

    /**
     * Drives the robot relative to the FIELD instead of relative to the robot's current
     * heading. Reads the IMU heading and rotates the stick input by it before mixing into
     * the four wheel powers.
     *
     * @param forward how much to drive forward/back (-1 to 1; pass -gamepad.left_stick_y)
     * @param strafe  how much to strafe left/right (-1 to 1; pass gamepad.left_stick_x)
     * @param turn    how much to rotate (-1 to 1; pass gamepad.right_stick_x)
     */
    /**
     * Like driveRobotCentric, but when you are driving without turning, it uses the IMU to keep
     * the robot pointed the same way (a PD controller on heading error). If you ask for a turn,
     * or the robot is not translating, the hold lets go and re-locks on the new heading later.
     * Does nothing extra unless HEADING_HOLD_ENABLED is true.
     */
    public void driveRobotCentricHeadingHold(double forward, double strafe, double turn) {
        boolean translating = Math.abs(forward) > 0.05 || Math.abs(strafe) > 0.05;
        if (!HEADING_HOLD_ENABLED || Math.abs(turn) > 0.05 || !translating) {
            holdingHeading = false;
            driveRobotCentric(forward, strafe, turn);
            return;
        }

        double heading = getHeadingDegrees();
        long now = System.nanoTime();
        if (!holdingHeading) {
            holdingHeading = true;
            targetHeadingDeg = heading;
            lastHeadingErrorDeg = 0;
            lastHoldNanos = now;
        }

        // Error in degrees, wrapped to -180..180 so it never takes the long way around.
        double error = targetHeadingDeg - heading;
        while (error > 180) error -= 360;
        while (error < -180) error += 360;

        double dt = (now - lastHoldNanos) / 1e9;
        double derivative = dt > 0 ? (error - lastHeadingErrorDeg) / dt : 0;
        lastHeadingErrorDeg = error;
        lastHoldNanos = now;

        // IMU yaw is positive when the robot turns LEFT, but a positive turn power spins it
        // RIGHT, so the correction is the opposite sign of the error.
        double correction = -(HEADING_KP * error + HEADING_KD * derivative);
        correction = Math.max(-HEADING_MAX_CORRECTION, Math.min(HEADING_MAX_CORRECTION, correction));

        driveRobotCentric(forward, strafe, correction);
    }

    public void driveRobotCentric(double forward, double strafe, double turn) {
        forward = -forward;
        //strafe = -strafe;
        double frontLeftPower = forward + strafe + turn;
        double frontRightPower = forward - strafe - turn;
        double backLeftPower = forward - strafe + turn;
        double backRightPower = forward + strafe - turn;

        // Scale all four down together (never up) so pushing two sticks at once can't push
        // any wheel's requested power over 1.0 and distort the direction the robot travels.
        double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));

        double lfTrim = strafe < 0
                ? 1.0 + (LEFT_FRONT_STRAFE_LEFT_TRIM - 1.0) * Math.min(1.0, Math.abs(strafe))
                : 1.0;
        leftFront.setPower(Math.max(-1.0, Math.min(1.0, frontLeftPower / max * lfTrim)));
        rightFront.setPower(frontRightPower / max);
        leftBack.setPower(backLeftPower / max);
        double trim = 1.0 + (RIGHT_BACK_STRAFE_TRIM - 1.0) * Math.min(1.0, Math.abs(strafe));
         rightBack.setPower(Math.max(-1.0, Math.min(1.0, backRightPower / max * trim)));
    }

    /**
     * Tells the IMU "whatever direction the robot is facing right now counts as forward."
     * Bind this to a button so a driver can re-zero the heading if the robot got bumped or
     * turned by hand between autonomous and teleop, or between matches.
     */
    public void resetHeading() {
        imu.resetYaw();
    }

    /**
     * Current heading in degrees — mainly for telemetry/debugging.
     */
    public double getHeadingDegrees() {
        return Math.toDegrees(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
    }

    public double[] getWheelVelocities() {
        return new double[]{
                leftFront.getVelocity(),
                rightFront.getVelocity(),
                leftBack.getVelocity(),
                rightBack.getVelocity()
        };
    }

    public double[] getWheelPositions() {
        return new double[]{
                leftFront.getCurrentPosition(),
                rightFront.getCurrentPosition(),
                leftBack.getCurrentPosition(),
                rightBack.getCurrentPosition()
        };
    }

    public double[] getWheelCurrents() {
        return new double[]{
                leftFront.getCurrent(CurrentUnit.AMPS),
                rightFront.getCurrent(CurrentUnit.AMPS),
                leftBack.getCurrent(CurrentUnit.AMPS),
                rightBack.getCurrent(CurrentUnit.AMPS)
        };
    }

    public double getBatteryVoltage() {
        double minVoltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0 && v < minVoltage) {
                minVoltage = v;
            }
        }
        return minVoltage;
    }

    /**
     * Drives for a set time, then stops. Same directions as driveTicks: forward + = forward,
     * strafe and turn as driveTicks takes them, with the same heading hold while not turning.
     * Pass {@code this::opModeIsActive} from your OpMode so Stop works.
     */
    public void driveForTime(double forward, double strafe, double turn, double seconds, BooleanSupplier isActive) {
        long endNanos = System.nanoTime() + (long) (seconds * 1e9);
        while (isActive.getAsBoolean() && System.nanoTime() < endNanos) {
            driveRobotCentricHeadingHold(-forward, strafe, turn);
        }
        holdingHeading = false;   // next move locks onto its own starting heading
        driveRobotCentric(0, 0, 0);
    }

    /**
     * Old signature: kept so existing code compiles. It cannot see the Stop button, so prefer
     * the version below that takes isActive.
     */
    public void driveTicks(double ticks, double forward, double strafe, double turn) {
        driveTicks(ticks, forward, strafe, turn, () -> true);
    }

    /**
     * Drives until every wheel has travelled at least {@code ticks} (in either direction), or
     * until isActive turns false (pass {@code this::opModeIsActive} from your OpMode).
     */
    public void driveTicks(double ticks, double forward, double strafe, double turn, BooleanSupplier isActive) {
        lastDriveProblem = "";
        // Wheel positions do not start at zero, so remember where each wheel began.
        double[] start = getWheelPositions();
        long startNanos = System.nanoTime();
        // Heading hold: only on legs that don't ask for a turn (turn legs are how we aim).
        boolean holdHeading = TICKS_HOLD_HEADING && Math.abs(turn) < 0.05;
        double startHeading = getHeadingDegrees();
        double lastError = 0;
        double lastSeconds = 0;
        double headingError = 0;
        while (isActive.getAsBoolean() && !wheelsTravelled(start, ticks)) {
            double seconds = (System.nanoTime() - startNanos) / 1e9;
            if (DRIVE_TICKS_TIMEOUT_SECONDS > 0 && seconds > DRIVE_TICKS_TIMEOUT_SECONDS) {
                // A wheel that reads 0 (loose encoder cable, hub missing) would otherwise run forever.
                double[] now = getWheelPositions();
                stopDrive(String.format("driveTicks timed out after %.1f s. Ticks of %.0f: FL %.0f, FR %.0f, BL %.0f, BR %.0f"
                                + " (a wheel near 0 = check its encoder cable)", seconds, ticks,
                        now[0] - start[0], now[1] - start[1], now[2] - start[2], now[3] - start[3]));
                return;
            }
            // Easy start: TICKS_RAMP_START of the power at first, full power after TICKS_RAMP_UP_SECONDS.
            double scale = 1.0;
            if (TICKS_RAMP_UP_SECONDS > 0 && seconds < TICKS_RAMP_UP_SECONDS) {
                scale = TICKS_RAMP_START + (1.0 - TICKS_RAMP_START) * seconds / TICKS_RAMP_UP_SECONDS;
            }
            double correction = 0;
            if (holdHeading) {
                // How far it has turned since the leg started, -180..180. IMU heading goes UP when
                // the robot turns LEFT, and positive turn power spins it RIGHT, so the correction
                // has the opposite sign: drifting right (heading going down) adds left turn.
                headingError = startHeading - getHeadingDegrees();
                while (headingError > 180) headingError -= 360;
                while (headingError < -180) headingError += 360;
                double dt = seconds - lastSeconds;
                double turningRate = dt > 0 ? (headingError - lastError) / dt : 0;
                lastError = headingError;
                lastSeconds = seconds;
                correction = -(TICKS_HEADING_KP * headingError + TICKS_HEADING_KD * turningRate);
                correction = Math.max(-TICKS_HEADING_MAX, Math.min(TICKS_HEADING_MAX, correction));
            }
            // driveRobotCentric flips forward, so -forward here means forward + = forward (as before).
            driveRobotCentric(-forward * scale, strafe * scale, turn * scale + correction);
            // telemetry can be null if whoever built this MecanumDrive didn't pass one in.
            if (telemetry != null) {
                double[] now = getWheelPositions();
                telemetry.addData("Ticks to go", "%.0f", ticks);
                telemetry.addData("Heading off by (deg)", holdHeading ? String.format("%.1f", -headingError) : "not holding (turn leg or off)");
                telemetry.addData("Front-left / front-right ticks", "%.0f / %.0f", now[0] - start[0], now[1] - start[1]);
                telemetry.addData("Back-left / back-right ticks", "%.0f / %.0f", now[2] - start[2], now[3] - start[3]);
                telemetry.update();
            }
        }
        holdingHeading = false;   // next move locks onto its own starting heading
        driveRobotCentric(0, 0, 0);
    }

    // True once EVERY wheel has moved at least ticks from its start, forward or backward.
    private boolean wheelsTravelled(double[] start, double ticks) {
        double[] now = getWheelPositions();
        for (int i = 0; i < 4; i++) {
            if (Math.abs(now[i] - start[i]) < ticks) {
                return false;
            }
        }
        return true;
    }

    /** Wheel ticks for a number of squares. Only used when there's no Pinpoint (see driveSquares). */
    public double squares(double numOfSquares) {
        return square * numOfSquares;
    }

    /** Lets driveSquares / driveInches measure with the Pinpoint. null = count wheel ticks instead. */
    public void setPinpoint(GoBildaPinpointDriver pinpoint) {
        this.pinpoint = pinpoint;
    }

    /**
     * Drives a number of field squares (INCHES_PER_SQUARE, 23.5 in each) in the direction of forward/strafe, stopping
     * when the Pinpoint says the robot has really moved that far. Without a Pinpoint it counts
     * wheel ticks with squares() like before. Pass {@code this::opModeIsActive} as isActive.
     */
    public void driveSquares(double numOfSquares, double forward, double strafe, double turn, BooleanSupplier isActive) {
        if (pinpoint == null) {
            driveTicks(squares(numOfSquares), forward, strafe, turn, isActive);
            return;
        }
        driveInches(numOfSquares * INCHES_PER_SQUARE, forward, strafe, turn, isActive);
    }

    /**
     * Drives until the Pinpoint says the robot has moved {@code inches} (straight-line distance from
     * where it started, any direction), or until isActive turns false. It keeps the robot pointed
     * the way it started (Pinpoint heading), on the line it started on (HOLD_LINE), and slows
     * down over the last SLOW_DOWN_INCHES. Without
     * a Pinpoint it does nothing, so use driveSquares if the robot might not have one.
     */
    public void driveInches(double inches, double forward, double strafe, double turn, BooleanSupplier isActive) {
        if (pinpoint == null) return;
        lastDriveProblem = "";
        lastDriveTargetInches = inches;
        lastDriveEndedInches = 0;
        lastDriveFinalInches = 0;

        // Make sure the Pinpoint is working before trusting it (wait up to 1 s if it's still starting).
        long readyBy = System.nanoTime() + 1_000_000_000L;
        pinpoint.update();
        while (isActive.getAsBoolean() && pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY
                && System.nanoTime() < readyBy) {
            pinpoint.update();
        }
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            stopDrive("Pinpoint not ready: " + pinpoint.getDeviceStatus() + " - didn't drive");
            return;
        }

        double[] start = pinpointPosition();
        long startNanos = System.nanoTime();
        double timeoutSec = 1.5 + inches / INCHES_PER_SQUARE * DRIVE_SECONDS_PER_SQUARE;
        double startHeading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        lastDriveStartHeading = startHeading;
        lastDriveCutHeading = startHeading;
        lastDriveStoppedHeading = startHeading;
        double kd = driveHeadingKd();
        double power = Math.max(Math.abs(forward), Math.abs(strafe));
        // The direction we mean to travel, on the field: forward/strafe turned by the start heading.
        // (Robot frame: forward = +x, LEFT = +y; a positive strafe argument means go RIGHT.)
        double startRad = Math.toRadians(startHeading);
        double len = Math.hypot(forward, strafe);
        double dirX = 0, dirY = 0;
        if (len > 0) {
            double robotX = forward / len, robotY = -strafe / len;
            dirX = robotX * Math.cos(startRad) - robotY * Math.sin(startRad);
            dirY = robotX * Math.sin(startRad) + robotY * Math.cos(startRad);
        }
        pinpoint.update();
        lastDriveStartCountX = pinpoint.getEncoderX();
        lastDriveStartCountY = pinpoint.getEncoderY();
        lastDriveEndedInches = 0;
        lastDriveSeconds = 0;
        lastDriveCutSpeed = 0;
        lastDriveFinalInches = 0;
        while (isActive.getAsBoolean()) {
            // Read the Pinpoint ONCE per loop and use that reading for everything below.
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double[] here = {pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH)};
            double heading = pose.getHeading(AngleUnit.DEGREES);
            double moved = Math.hypot(here[0] - start[0], here[1] - start[1]);
            double seconds = (System.nanoTime() - startNanos) / 1e9;
            double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
            double roll = BRAKE_DECEL > 0 ? Math.min(inches, speed * speed / (2 * BRAKE_DECEL)) : 0;
            if (speed > MAX_TRUSTED_SPEED || moved < inches * EARLIEST_CUT_FRACTION) {
                roll = 0;   // a speed that can't be real, or too early to cut: drive on
            }
            lastDriveEndedInches = moved;
            lastDriveSeconds = seconds;
            lastDriveCutSpeed = speed;
            lastDriveCutHeading = heading;
            if (moved + roll >= inches) {
                break;   // the Pinpoint says we're there (or will be once it rolls to a stop)
            }
            // How far we've gone in the direction we MEANT to go (negative = the wrong way).
            double along = dirX * (here[0] - start[0]) + dirY * (here[1] - start[1]);
            if (seconds > timeoutSec) {
                stopDrive(String.format("Timed out after %.1f s, Pinpoint saw %.1f of %.1f in", seconds, moved, inches));
                return;
            }
            if (seconds > NO_MOVE_SECONDS && moved < 1.0) {
                stopDrive("Pinpoint sees no movement (pods plugged in? status " + pinpoint.getDeviceStatus() + ")");
                return;
            }
            if (len > 0 && along < -WRONG_WAY_INCHES) {
                stopDrive(String.format("Moving the WRONG way per the Pinpoint (%.1f in) - check pod directions", along));
                return;
            }

            // Slow down near the end (power never drops below MIN_DRIVE_POWER).
            double left = inches - moved;
            double scale = 1.0;
            double minScale = power > 0 ? Math.min(1.0, MIN_DRIVE_POWER / power) : 1.0;
            if (power > 0 && left < SLOW_DOWN_INCHES) {
                scale = Math.max(left / SLOW_DOWN_INCHES, minScale);
            }
            // Ramp up at the start (never below MIN_DRIVE_POWER, so it doesn't stall).
            if (power > 0 && RAMP_UP_SECONDS > 0 && seconds < RAMP_UP_SECONDS) {
                scale = Math.min(scale, Math.max(seconds / RAMP_UP_SECONDS, minScale));
            }
            // Hold the starting heading (with damping, see DRIVE_HEADING_KD_ROBOT1/2).
            double correction = turn != 0
                    ? Math.max(-HEADING_MAX_CORRECTION, Math.min(HEADING_MAX_CORRECTION, turn))
                    : headingHoldTurn(startHeading, heading, kd);
            double f = forward * scale, st = strafe * scale;
            if (HOLD_LINE && len > 0) {
                // How far LEFT of the line we are (inches; negative = right of it).
                double off = dirX * (here[1] - start[1]) - dirY * (here[0] - start[0]);
                double push = Math.max(-LINE_MAX, Math.min(LINE_MAX, -LINE_KP * off)); // + = go left
                // "Go left of the line" on the field, turned into the robot's own forward/left.
                double fieldX = -dirY * push, fieldY = dirX * push;
                double h = Math.toRadians(heading);
                double robotFwd = fieldX * Math.cos(h) + fieldY * Math.sin(h);
                double robotLeft = -fieldX * Math.sin(h) + fieldY * Math.cos(h);
                f += robotFwd;
                st -= robotLeft;   // positive strafe power goes RIGHT
            }
            // driveRobotCentric's strafe is flipped on our robots (like forward): on robot 1 a
            // positive strafe there went LEFT per the Pinpoint (Dec 4). st here means "+ = right",
            // so send -st. The HOLD_LINE and wrong-way checks above all use "+ = right".
            driveRobotCentric(-f, -st, correction);
            if (telemetry != null) {
                telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
                telemetry.addData("X / Y (in)", "%.1f / %.1f", here[0], here[1]);
                telemetry.addData("Heading (deg)", "%.1f", heading);
                telemetry.addData("Moved / to go (in)", "%.1f / %.1f", moved, inches - moved);
                telemetry.addData("Pod counts this drive X / Y", "%d / %d",
                        pinpoint.getEncoderX() - lastDriveStartCountX, pinpoint.getEncoderY() - lastDriveStartCountY);
                telemetry.update();
            }
        }
        driveRobotCentric(0, 0, 0);
        finishAtSpot(inches, forward, strafe, start, startHeading, dirX, dirY, len, isActive);
        holdingHeading = false;   // next move locks onto its own starting heading
        driveRobotCentric(0, 0, 0);
    }

    /**
     * After driveInches stops: let the robot stop rolling, then creep forward or back along the
     * line until it is within FINISH_TOLERANCE_INCHES of the spot (or FINISH_SECONDS runs out).
     */
    private void finishAtSpot(double inches, double forward, double strafe, double[] start,
                              double startHeading, double dirX, double dirY, double len,
                              BooleanSupplier isActive) {
        // Wait until it has stopped rolling (or half a second).
        long settleBy = System.nanoTime() + 500_000_000L;
        while (isActive.getAsBoolean() && System.nanoTime() < settleBy) {
            pinpoint.update();
            double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
            if (speed < 1.0) break;
        }
        lastDriveStoppedHeading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        lastDriveFinalInches = alongLine(start, dirX, dirY);
        if (!FINISH_CORRECTION || len <= 0) return;

        long giveUp = System.nanoTime() + (long) (FINISH_SECONDS * 1e9);
        double unitF = forward / len, unitS = strafe / len;   // the direction we drove, power 1
        double kd = driveHeadingKd();
        while (isActive.getAsBoolean() && System.nanoTime() < giveUp) {
            double along = alongLine(start, dirX, dirY);
            lastDriveFinalInches = along;
            double error = inches - along;   // + = short of the spot, - = past it
            if (Math.abs(error) <= FINISH_TOLERANCE_INCHES) break;
            double p = error > 0 ? FINISH_POWER : -FINISH_POWER;
            double heading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
            driveRobotCentric(-unitF * p, -unitS * p, headingHoldTurn(startHeading, heading, kd));   // see driveInches
        }
        driveRobotCentric(0, 0, 0);
        // Final reading once it has stopped.
        long stopBy = System.nanoTime() + 200_000_000L;
        while (isActive.getAsBoolean() && System.nanoTime() < stopBy) {
            pinpoint.update();
        }
        lastDriveFinalInches = alongLine(start, dirX, dirY);
    }

    /** Inches the robot has gone from start along the line it meant to drive (fresh Pinpoint read). */
    private double alongLine(double[] start, double dirX, double dirY) {
        double[] now = pinpointPosition();
        return dirX * (now[0] - start[0]) + dirY * (now[1] - start[1]);
    }

    private static boolean isRobot2() {
        return RobotSettings.forThisRobot().configName.equalsIgnoreCase("Robot2");
    }

    /** The heading-hold gain for whichever robot this is (see DRIVE_HEADING_KP_ROBOT1/2). */
    private static double driveHeadingKp() {
        return isRobot2() ? DRIVE_HEADING_KP_ROBOT2 : DRIVE_HEADING_KP_ROBOT1;
    }

    /** The damping gain for whichever robot this is (see DRIVE_HEADING_KD_ROBOT1/2). */
    private static double driveHeadingKd() {
        return isRobot2() ? DRIVE_HEADING_KD_ROBOT2 : DRIVE_HEADING_KD_ROBOT1;
    }

    /**
     * Turn power to hold startHeading: KP on how far it has drifted, minus KD on how fast it is
     * already turning back (Pinpoint heading velocity). Heading goes UP turning LEFT, but a positive
     * turn power spins the robot RIGHT, so the signs are flipped.
     */
    private double headingHoldTurn(double startHeading, double heading, double kd) {
        double drift = startHeading - heading;
        while (drift > 180) drift -= 360;
        while (drift < -180) drift += 360;
        double turningLeftDegPerSec = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        double correction = -driveHeadingKp() * drift + kd * turningLeftDegPerSec;
        return Math.max(-HEADING_MAX_CORRECTION, Math.min(HEADING_MAX_CORRECTION, correction));
    }

    /** Stop the drive and leave a message on the Driver Station saying why. */
    private void stopDrive(String why) {
        driveRobotCentric(0, 0, 0);
        holdingHeading = false;
        lastDriveProblem = why;
        if (telemetry != null) {
            telemetry.addLine("DRIVE STOPPED: " + why);
            telemetry.update();
        }
    }

    /**
     * The Pinpoint version of wheelsTravelled: true once the robot is at least {@code inches} away
     * from {@code start} (from pinpointPosition()), in any direction.
     */
    public boolean pinpointTravelled(double[] start, double inches) {
        return inchesFrom(start) >= inches;
    }

    /** Straight-line inches from start to where the Pinpoint says the robot is now. */
    public double inchesFrom(double[] start) {
        double[] now = pinpointPosition();
        return Math.hypot(now[0] - start[0], now[1] - start[1]);
    }

    /** {x, y} in inches from the Pinpoint, freshly read. {0, 0} without a Pinpoint. */
    public double[] pinpointPosition() {
        if (pinpoint == null) return new double[] {0, 0};
        pinpoint.update();
        return new double[] {
                pinpoint.getPosition().getX(DistanceUnit.INCH),
                pinpoint.getPosition().getY(DistanceUnit.INCH)};
    }
}

