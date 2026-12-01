package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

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
    protected Intake intake;
    protected Shooter shooter;
    protected VisionSystem vision;
    protected Conveyor conveyor;
    protected ColorSensor colorSensor;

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
    public void initOpMode(boolean useDrive, boolean useIntake, boolean useShooter, boolean useConveyor, boolean useColorSensor) {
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
            telemetry.addLine("No \"Inside_Intake\" on this robot - skipping the inside intake");
        }
        if (colorSensor != null && !colorSensor.isOnRobot()) {
            telemetry.addLine("No \"colorSensor\" on this robot - skipping the color sensor");
        }
        // Which robot's numbers (pods, camera, hub) are in use - see RobotSettings.java.
        telemetry.addLine(RobotSettings.describe());
        telemetry.addLine("Robot Init Complete");
        telemetry.update();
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
        odo = PinpointOdometryOpMode.setUp(hardwareMap);
    }

    protected void driveForTime(double forward, double strafe, double turn, double seconds) {
        double endTime = now() + seconds;
        while (opModeIsActive() && now() < endTime) {
            drive.driveRobotCentric(forward, strafe, turn);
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

}
