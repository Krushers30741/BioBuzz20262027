package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;

/**
 * Base class for all FTC30741 OpModes — BIOBUZZ (2026-2027) season.
 *
 * <p>Every OpMode fills out the same "form": which subsystems does it actually need?
 * initOpMode() builds only the ones you ask for and wires them up —
 * the real behavior for each subsystem lives in its own class ({@link MecanumDrive},
 * {@link Intake}), not here. Call this from your OpMode's runOpMode() before waitForStart().</p>
 */
public abstract class FTC30741Base extends LinearOpMode implements Clock {

    protected MecanumDrive drive;          // the mecanum drivetrain; set by initOpMode(true, ...)
    protected GoBildaPinpointDriver odo;   // the Pinpoint odometry board; set by initOdometry()
    protected FieldTracker field;          // where the robot is on the field; set by initOdometry()
    protected Intake intake;
    protected Shooter shooter;
    protected VisionSystem vision;
    protected Conveyor conveyor;
    protected ColorSensor colorSensor;
    protected FlowerFlapper flowerFlapper;

    /**
     * @param useDrive       whether to build the mecanum drivetrain (see {@link MecanumDrive})
     * @param useIntake      whether to build the outside intake (see {@link Intake})
     * @param useShooter     whether to build the shooter (see {@link Shooter})
     * @param useConveyor    whether to build the inside intake (see {@link Conveyor})
     * @param useColorSensor whether to build the color sensor (see {@link ColorSensor})
     *
     * <p>The intake, shooter, inside intake and color sensor are OPTIONAL: on a robot whose
     * configuration doesn't have them (like the second robot), they are still built but do
     * nothing, and the Driver Station shows which ones are missing. The drive is NOT optional:
     * every robot needs leftFront, leftBack, rightFront and rightBack.</p>
     */
    public void initOpMode(boolean useDrive, boolean useIntake, boolean useShooter, boolean useConveyor, boolean useColorSensor, boolean useflowerFlapper) {
        if (useDrive) {
            drive = new MecanumDrive(hardwareMap, telemetry);
        }

        if (useIntake) {
            intake = new Intake(hardwareMap);
        }

        if (useShooter) {
            shooter = new Shooter(hardwareMap);
        }

        if (useConveyor) {
            conveyor = new Conveyor(hardwareMap);
        }

        if (useColorSensor) {
            colorSensor = new ColorSensor(hardwareMap, telemetry);
        }

        if (useflowerFlapper) {
            flowerFlapper = new FlowerFlapper(hardwareMap, telemetry);
        }

        // Say which optional parts this robot doesn't have, so nobody wonders why they don't move.
        if (intake != null && !intake.isOnRobot()) {
            telemetry.addLine("No \"Intake\" on this robot - skipping the outside intake");
        }
        if (shooter != null && !shooter.isOnRobot()) {
            telemetry.addLine("No \"shooter\" on this robot - skipping the shooter");
        } else if (shooter != null && !shooter.hasShooter2()) {
            telemetry.addLine("No \"shooter2\" on this robot - shooter runs on one motor");
        }
        if (conveyor != null && !conveyor.isOnRobot()) {
            telemetry.addLine("No \"flapper\" on this robot - skipping the inside intake");
        }
        if (colorSensor != null && !colorSensor.isOnRobot()) {
            telemetry.addLine("No \"colorSensor\" on this robot - skipping the color sensor");
        }
        if (flowerFlapper != null && !flowerFlapper.isOnRobot()) {
            telemetry.addLine("No \"FlowerFlapper\" servo on this robot - skipping the flower flapper");
        }
        // Which robot's numbers (pods, camera, hub) are in use - see RobotSettings.java.
        telemetry.addLine(RobotSettings.describe());
        telemetry.addLine("Robot Init Complete");
        telemetry.update();
    }

    public void initOpMode(boolean useDrive) {
        initOpMode(useDrive, false,false,false,false,false);
    }

    public void initOpMode(boolean useDrive, boolean useIntake, boolean useShooter, boolean useConveyor, boolean useColorSensor) {
        initOpMode(useDrive, useIntake,useShooter,useConveyor,useColorSensor,false);
    }
        /**
         * Sets up the webcam and AprilTag detector (see {@link VisionSystem}). Call this once, in
         * addition to , in any OpMode that needs to see
         * AprilTags. Kept separate from initOpMode so OpModes that don't use the camera don't pay
         * for starting it up.
         */
    protected void initVision() {
        vision = new VisionSystem(hardwareMap);
    }

    /**
     * Sets up the goBILDA Pinpoint odometry board (named "pinpoint" in the robot configuration), with
     * the same settings as the Pinpoint Odometry OpMode. Call it before waitForStart(), with the
     * robot still, in any OpMode that needs odo. Call odo.update() every loop to read position.
     */
    protected void initOdometry() {
        // A robot without a "pinpoint" in its configuration still runs; it just can't aim.
        if (hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint") == null) {
            odo = null;
            telemetry.addLine("No \"pinpoint\" on this robot - no field position, no aiming");
        } else {
            odo = PinpointOdometryOpMode.setUp(hardwareMap);
        }
        field = new FieldTracker(odo);
        if (drive != null) {
            drive.setPinpoint(odo);   // driveSquares measures with the Pinpoint (wheel ticks if null)
        }
    }

    /** Spot codes for {@link #waitForStartPickingField}. */
    protected static final int SPOT_UNKNOWN = 0;
    protected static final int SPOT_FROM_AUTO = -1;

    /**
     * Use this INSTEAD of waitForStart(). Before Start, the driver picks the alliance on gamepad 1
     * (X = blue, B = red). With pickSpot, the driver also picks where the robot is:
     * dpad left = spot 1, dpad right = spot 2, dpad up = where the last auto ended,
     * dpad down = unknown (no aiming). Returns the spot picked (1, 2, SPOT_FROM_AUTO or
     * SPOT_UNKNOWN); without pickSpot it returns defaultSpot.
     */
    protected int waitForStartPickingField(boolean pickSpot, int defaultSpot) {
        int spot = defaultSpot;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) setAlliance(FieldSettings.Alliance.BLUE);
            if (gamepad1.b) setAlliance(FieldSettings.Alliance.RED);
            if (pickSpot) {
                if (gamepad1.dpad_left) spot = 1;
                if (gamepad1.dpad_right) spot = 2;
                if (gamepad1.dpad_up && FieldTracker.hasSavedPose()) spot = SPOT_FROM_AUTO;
                if (gamepad1.dpad_down) spot = SPOT_UNKNOWN;
            }
            telemetry.addLine(RobotSettings.describe());
            telemetry.addData("Alliance (X = blue, B = red)", FieldSettings.alliance);
            if (pickSpot) {
                telemetry.addData("Start (dpad: left 1, right 2, up auto, down unknown)",
                        spot == 1 ? "spot 1" : spot == 2 ? "spot 2"
                                : spot == SPOT_FROM_AUTO ? "where the auto ended" : "unknown");
            }
            if (field == null || !field.hasPinpoint()) {
                telemetry.addLine("No Pinpoint - no field position");
            }
            telemetry.addData("Field aiming", FieldSettings.USE_FIELD_AIM
                    ? (FieldSettings.looksMeasured() ? "ON" : "ON, but the hive is still 0,0 - measure it!")
                    : "off (FieldSettings.USE_FIELD_AIM)");
            if (!MecanumDrive.lastDriveReport.isEmpty()) {
                telemetry.addLine("Last " + MecanumDrive.lastDriveReport);
            }
            telemetry.addLine("Ready - press START");
            telemetry.update();
            sleep(50);
        }
        waitForStart();
        return spot;
    }

    /** Picks our alliance, for field aiming and for the camera's tags. */
    protected void setAlliance(FieldSettings.Alliance alliance) {
        FieldSettings.alliance = alliance;
        ShotController.ALLIANCE = alliance == FieldSettings.Alliance.RED ? "red" : "blue";
    }

    /** Call right after Start: tells the Pinpoint where the robot is (see waitForStartPickingField). */
    protected void startFieldTracking(int spot) {
        if (field == null) return;
        if (spot == 1 || spot == 2) {
            field.setStart(FieldSettings.alliance, spot);
        } else if (spot == SPOT_FROM_AUTO) {
            field.useSavedPose();
            setAlliance(FieldSettings.alliance);
        }
    }

    /**
     * Autonomous shot. With field aiming on and a known position, the shooter spins up while the
     * robot turns to face the hive, feeds once it's aimed, then turns back to the heading it started
     * from (so the drive path after it is the same). Otherwise it's the plain shot, no turning.
     * The time includes spin-up and aiming.
     */
    protected void shootAtHive(ShotController shot, double seconds) {
        if (!shot.canShoot()) return;
        if (field == null || !field.canAim()) {
            shot.run(seconds, this::opModeIsActive);
            return;
        }
        field.update();
        double startHeading = field.headingDeg();
        double end = now() + seconds;
        double aimEnd = now() + FieldSettings.AIM_TIMEOUT_MS / 1000.0;
        shot.start(field.shotSpeed());
        shot.setFeedAllowed(false);   // hold the balls until we're aimed
        while (opModeIsActive() && now() < end) {
            field.update();
            if (!shot.isFeedAllowed()) {
                if (field.isAimed() || now() >= aimEnd) {
                    drive.driveRobotCentric(0, 0, 0);
                    shot.setFeedAllowed(true);
                } else {
                    drive.driveRobotCentric(0, 0, FieldTracker.turnPowerFor(field.aimErrorDeg()));
                }
            }
            shot.update();
        }
        shot.stop();
        drive.driveRobotCentric(0, 0, 0);
        turnToHeading(startHeading, 2.0);
    }

    /**
     * Turns in place so the robot's FRONT points at a spot on the field, or gives up after
     * timeoutSec. Give the spot in FieldSettings' field coordinates, measured on the RED side
     * (inches, 0,0 = field center); on blue it's mirrored, like everything in FieldSettings.
     * Needs a known position (an auto that started at spot 1 or 2), otherwise it does nothing.
     */
    protected void pointAt(double redX, double redY, double timeoutSec) {
        if (field == null || !field.isKnown()) return;
        field.update();
        double[] target = FieldSettings.forAlliance(FieldSettings.alliance, redX, redY);
        turnToHeading(field.headingToDeg(target[0], target[1]), timeoutSec);
    }

    /** Turns in place so the robot's front points at our hive. */
    protected void pointAtHive(double timeoutSec) {
        pointAt(FieldSettings.RED_HIVE_X, FieldSettings.RED_HIVE_Y, timeoutSec);
    }

    /** Turns in place to a field heading (degrees) using the Pinpoint, or gives up after timeoutSec. */
    protected void turnToHeading(double targetDeg, double timeoutSec) {
        if (field == null || !field.isKnown()) return;
        double end = now() + timeoutSec;
        while (opModeIsActive() && now() < end) {
            field.update();
            double error = FieldTracker.angleDiff(targetDeg, field.headingDeg());
            if (Math.abs(error) <= FieldSettings.AIM_TOLERANCE_DEG) break;
            drive.driveRobotCentric(0, 0, FieldTracker.turnPowerFor(error));
        }
        drive.driveRobotCentric(0, 0, 0);
    }

    /**
     * Returns the current runtime of this OpMode in seconds.
     *
     * <p>Implements {@link Clock#now()} using {@link #getRuntime()}.</p>
     *
     * @return current runtime in seconds
     */
    public double now() {
        return this.getRuntime();
    }

    protected void wait(double seconds) {
        double endTime = now() + seconds;
        while (opModeIsActive() && now() < endTime) {
        }
    }


    // ---- Auto results: what each drive leg did, kept on screen at the end ----
    private final List<String> legResults = new ArrayList<>();

    /**
     * Call right after a drive.driveSquares(...) leg. Remembers how far that leg went and, if the
     * drive stopped early, why ("DRIVE STOPPED: ..."). showResultsUntilStop shows them all.
     */
    protected void recordLeg(String name) {
        if (drive == null) return;
        if (odo == null) {
            legResults.add(name + ": drove by wheel ticks (no Pinpoint)");
            return;
        }
        double went = drive.lastDriveProblem.isEmpty() ? drive.lastDriveFinalInches : drive.lastDriveEndedInches;
        String line = String.format("%s: went %.1f of %.1f in", name, went, drive.lastDriveTargetInches);
        if (!drive.lastDriveProblem.isEmpty()) {
            line += "\n  DRIVE STOPPED: " + drive.lastDriveProblem;
        }
        legResults.add(line);
    }

    /**
     * Shows the auto's result (each leg from recordLeg, plus where the Pinpoint says the robot
     * ended) on the Driver Station until Stop. Also keeps it for the next INIT screen, in case the
     * 30-second auto timer clears the Driver Station.
     */
    protected void showResultsUntilStop(String title) {
        StringBuilder r = new StringBuilder(title);
        for (String leg : legResults) {
            r.append("\n").append(leg);
        }
        if (odo != null) {
            odo.update();
            r.append(String.format("\nPinpoint X / Y: %.1f / %.1f in, heading %.1f deg",
                    odo.getPosition().getX(DistanceUnit.INCH), odo.getPosition().getY(DistanceUnit.INCH),
                    odo.getPosition().getHeading(AngleUnit.DEGREES)));
            r.append("\nPinpoint status: ").append(odo.getDeviceStatus());
        }
        MecanumDrive.lastDriveReport = r.toString();
        while (opModeIsActive()) {
            telemetry.addLine(MecanumDrive.lastDriveReport);
            telemetry.update();
            sleep(250);
        }
    }

}
