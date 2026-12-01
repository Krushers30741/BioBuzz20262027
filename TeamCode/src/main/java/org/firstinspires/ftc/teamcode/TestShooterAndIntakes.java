package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Test - Shooter and Intakes: a TeleOp for bench-testing the shooter, the outside intake
 * ("Intake") and the inside intake ("Inside_Intake", the Core Hex that replaced the conveyor).
 * Drives like TeleopDrive (same speed settings), so you can test shooting from different spots.
 *
 * Gamepad 1:
 *   left stick   - drive forward/back and strafe
 *   right stick  - turn
 *   left bumper  - hold for slow mode
 *   options      - reset heading
 *   A            - outside intake on/off
 *   B            - inside intake on/off
 *   X (hold)     - run BOTH intakes in reverse (clear a jam)
 *   Y            - shooter on/off at the target speed
 *   dpad up/down - target speed +/- SPEED_STEP (works while the shooter is running)
 *   right bumper - inside intake on only while the shooter is at speed (auto feed) on/off
 *   left trigger - stop everything
 *
 * Powers and the speed step can be changed live in FTC Dashboard (Configuration -> TestShooterAndIntakes).
 */
@Config
@TeleOp(name = "Test - Shooter and Intakes", group = "BIOBUZZ")
public class TestShooterAndIntakes extends FTC30741Base {

    public static double OUTSIDE_INTAKE_POWER = 0.5;   // was 0.75, too fast
    public static double INSIDE_INTAKE_POWER = 1.0;
    public static double SPEED_STEP = 25;      // ticks per second per dpad press
    public static double TICKS_PER_REV = 28;   // shooter motor encoder ticks per motor turn

    private double targetSpeed = ShotController.SHOOTER_SPEED;
    private boolean outsideOn = false;
    private boolean insideOn = false;
    private boolean shooterOn = false;
    private boolean autoFeed = false;

    @Override
    public void runOpMode() {
        // Show telemetry on the Driver Station and in FTC Dashboard (where it can be graphed).
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // drive, intake, shooter, conveyor (inside intake), color sensor
        initOpMode(true, true, true, true, false);
        shooter.setForwardDirection();

        telemetry.addLine("Sticks drive, LB slow. A outside intake, B inside intake, X hold reverse");
        telemetry.addLine("Y shooter, dpad up/down speed, RB auto feed, LT stop all");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // ----- driving (same as TeleopDrive) -----
            if (gamepad1.options) {
                drive.resetHeading();
            }
            double slow = gamepad1.left_bumper ? TeleopDrive.SLOW_MODE_SCALE : 1.0;
            double forward = deadband(gamepad1.left_stick_y) * TeleopDrive.MaxDriveSpeed * slow;
            double strafe = deadband(gamepad1.left_stick_x) * TeleopDrive.MaxDriveSpeed * slow;
            double turn = deadband(gamepad1.right_stick_x) * TeleopDrive.MaxDriveSpeed * slow;
            drive.driveRobotCentricHeadingHold(forward, strafe, turn);

            // ----- buttons -----
            if (gamepad1.aWasPressed()) {
                outsideOn = !outsideOn;
            }
            if (gamepad1.bWasPressed()) {
                insideOn = !insideOn;
                autoFeed = false;
            }
            if (gamepad1.rightBumperWasPressed()) {
                autoFeed = !autoFeed;
                insideOn = false;
            }
            if (gamepad1.yWasPressed()) {
                shooterOn = !shooterOn;
                if (shooterOn) {
                    shooter.setForwardDirection();
                    shooter.startVelocitySpinUp(targetSpeed);
                } else {
                    shooter.setPower(0);
                }
            }
            if (gamepad1.dpadUpWasPressed()) {
                targetSpeed += SPEED_STEP;
                if (shooterOn) {
                    shooter.startVelocitySpinUp(targetSpeed);
                }
            }
            if (gamepad1.dpadDownWasPressed()) {
                targetSpeed = Math.max(0, targetSpeed - SPEED_STEP);
                if (shooterOn) {
                    shooter.startVelocitySpinUp(targetSpeed);
                }
            }
            if (gamepad1.left_trigger > 0.5) {
                outsideOn = false;
                insideOn = false;
                autoFeed = false;
                shooterOn = false;
                shooter.setPower(0);
            }

            // ----- intakes -----
            boolean reversing = gamepad1.x;
            boolean insideRunning;
            if (reversing) {
                intake.setDirectionReverse();
                intake.setPower(OUTSIDE_INTAKE_POWER);
                conveyor.setDirectionReverse();
                conveyor.setPower(INSIDE_INTAKE_POWER);
                insideRunning = true;
            } else {
                intake.setDirectionForward();
                intake.setPower(outsideOn ? OUTSIDE_INTAKE_POWER : 0);

                insideRunning = insideOn || (autoFeed && shooterOn && shooter.atSpeed());
                conveyor.setDirectionForward();
                conveyor.setPower(insideRunning ? INSIDE_INTAKE_POWER : 0);
            }

            // ----- telemetry -----
            telemetry.addData("Shooter", shooterOn ? "ON" : "off");
            telemetry.addData("Target speed (ticks/s)", "%.0f", targetSpeed);
            double ticksPerSec = shooter.getShooterMotorVelocity();
            telemetry.addData("Shooter ticks/s", "%.0f", ticksPerSec);
            telemetry.addData("Shooter RPM", "%.0f", ticksPerSec / TICKS_PER_REV * 60.0);
            // A motor port can't measure its own voltage, so this is the battery voltage the
            // hub feeds the shooter motor (it dips when the shooter pulls hard).
            telemetry.addData("Shooter volts (battery)", "%.2f", drive.getBatteryVoltage());
            telemetry.addData("Shooter amps", "%.2f", shooter.getShooterMotorAmps());
            telemetry.addData("Shooter2 amps", shooter.hasShooter2()
                    ? String.format("%.2f", shooter.getShooter2MotorAmps()) : "no shooter2");
            telemetry.addData("At speed", shooter.atSpeed());
            telemetry.addData("Outside intake", reversing ? "REVERSE" : (outsideOn ? "ON" : "off"));
            telemetry.addData("Inside intake", reversing ? "REVERSE" : (insideRunning ? "ON" : "off"));
            telemetry.addData("Auto feed", autoFeed ? "ON" : "off");
            telemetry.update();
        }

        shooter.setPower(0);
        intake.setPower(0);
        conveyor.setPower(0);
        drive.driveRobotCentric(0, 0, 0);
    }

    /** Small stick values count as 0 so a worn stick doesn't make the robot creep. */
    private double deadband(double stick) {
        return Math.abs(stick) < TeleopDrive.STICK_DEADBAND ? 0 : stick;
    }
}
