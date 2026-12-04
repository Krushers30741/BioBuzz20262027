package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime; // Added for non-blocking timing

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.function.BooleanSupplier;

/**
 * Shooter: two flywheel motors, "shooter" (Expansion Hub 3) and "shooter2", in the robot
 * configuration. shooter2 always gets the same power or speed as shooter, but spins the OPPOSITE
 * direction.
 *
 * <p>OPTIONAL PART: if this robot's configuration has no motor named "shooter" (like the second
 * robot), this class does nothing instead of crashing: speeds read 0 and atSpeed() is false.
 * isOnRobot() tells you which. If it has "shooter" but no "shooter2", the shooter runs on the
 * one motor (hasShooter2() tells you which).</p>
 */
@Config
public class Shooter {

    // Velocity-control tuning, live in FTC Dashboard (Configuration -> Shooter).
    // Leave VELOCITY_F at 0 to keep the hub's built-in values. To tune: set F to
    // 32767 / (max ticks per second from the Utility - Shooter Max Speed test), then raise P a
    // little at a time (about 10% of F is a common start) until the speed snaps back quickly after
    // a ball without oscillating. The new values apply the next time the shooter spins up.
    public static double VELOCITY_P = 0;
    public static double VELOCITY_I = 0;
    public static double VELOCITY_D = 0;
    public static double VELOCITY_F = 0;


    // Flywheel motors, named "shooter" (Expansion Hub 3) and "shooter2" in the robot configuration.
    // shooter2 runs the opposite direction of shooter. Speed checks (atSpeed) read "shooter".
    private final DcMotorEx shooterMotor;    // null when this robot has no shooter
    private final DcMotorEx shooterMotor2;   // null when this robot has no shooter2


    // Asynchronous tracking variables
    // "At speed" means the wheel reaches this fraction of the target. A motor in velocity mode
    // hovers around its target and often sits just under it, so 100% can never be met.
    private static final double READY_FRACTION = 0.97;

    private final ElapsedTime timer = new ElapsedTime();
    private double targetVelocity = 0;
    private int waitCounter = 0;
    private boolean isSpinningUp = false;

    public Shooter(HardwareMap hardwareMap) {
        // tryGet gives back null (instead of crashing) when the name is not in the configuration.
        shooterMotor = hardwareMap.tryGet(DcMotorEx.class, "shooter");//Expansion Hub 3
        // shooter2 only counts if there is a "shooter" too (it just follows shooter).
        shooterMotor2 = shooterMotor == null ? null : hardwareMap.tryGet(DcMotorEx.class, "shooter2");
        if (shooterMotor == null) return;   // no shooter on this robot
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (shooterMotor2 != null) {
            shooterMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        setForwardDirection();   // shoot direction (FORWARD shoots on shooter, flipped Dec 1)
    }

    /** True if this robot's configuration has the shooter motor. */
    public boolean isOnRobot() {
        return shooterMotor != null;
    }

    /** True if this robot also has the second shooter motor, "shooter2". */
    public boolean hasShooter2() {
        return shooterMotor2 != null;
    }

    // Call this ONCE to initiate the spin-up sequence
    public void startVelocitySpinUp(double velocity) {
        if (shooterMotor == null) return;   // no shooter on this robot

        this.targetVelocity = velocity;
        if (VELOCITY_F > 0) {
            PIDFCoefficients pidf = new PIDFCoefficients(VELOCITY_P, VELOCITY_I, VELOCITY_D, VELOCITY_F);
            shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            if (shooterMotor2 != null) {
                shooterMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            }
        }
        // Same speed for both. shooter2's direction is set opposite, so it spins the other way.
        shooterMotor.setVelocity(velocity);
        if (shooterMotor2 != null) {
            shooterMotor2.setVelocity(velocity);
        }

        this.waitCounter = 0;
        this.timer.reset();
        this.isSpinningUp = true;
    }

    // Call this inside your main OpMode loop continuously.
    // It returns true when the motors are at speed OR it has timed out (max 2 seconds).
    public boolean isReady() {
        if (!isSpinningUp) {
            return false;
        }

        // Check if we hit target velocity
        if (atSpeed()) {
            isSpinningUp = false;
            return true;
        }

        // Handle the 500ms intervals non-blockingly
        if (timer.milliseconds() >= 500) {
            waitCounter++;
            timer.reset();
            if (waitCounter >= 4) { // 4 * 500ms = 2 seconds max timeout
                isSpinningUp = false;
                return true;
            }
        }

        return false;
    }

    /**
     * True whenever the wheel is at (97% of) the target speed. Unlike isReady() this can be
     * asked every loop - it does not use up its answer and it has no timeout, so true really
     * means "up to speed".
     */
    public boolean atSpeed() {
        if (targetVelocity <= 0) {
            return false;
        }
        double needed = targetVelocity * READY_FRACTION;
        return getShooterMotorVelocity() >= needed;
    }

    /** The hub's velocity-control values currently in use on the shooter motor (debug). */
    public String getVelocityPidf() {
        if (shooterMotor == null) return "no shooter on this robot";
        PIDFCoefficients c = shooterMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        return String.format("P=%.2f I=%.2f D=%.2f F=%.2f", c.p, c.i, c.d, c.f);
    }
    public void setDirectionReverse() {
        if (shooterMotor == null) return;
        shooterMotor.setDirection(DcMotorEx.Direction.FORWARD);
        shooterMotor2.setDirection(DcMotorEx.Direction.FORWARD);
    }

    public void setDirectionForward() {
        if (shooterMotor == null) return;
        shooterMotor.setDirection(DcMotorEx.Direction.REVERSE);
        shooterMotor2.setDirection(DcMotorEx.Direction.FORWARD);
    }


    public double getTargetVelocity() {
        return targetVelocity;
    }

    /**
     * Blocks until the shooter is at speed, but never forever: gives up after timeoutSeconds, or
     * as soon as isActive turns false (pass {@code this::opModeIsActive} from your OpMode).
     * Call startVelocitySpinUp(...) first. Returns true if the shooter became ready.
     */
    public boolean waitUntilReady(double timeoutSeconds, BooleanSupplier isActive) {
        long end = System.nanoTime() + (long) (timeoutSeconds * 1e9);
        while (isActive.getAsBoolean() && System.nanoTime() < end) {
            // isReady() reports true only once per spin-up, so use its answer right away.
            if (isReady()) {
                return true;
            }
        }
        return false;
    }

    public void setPower(double power) {
        if (shooterMotor == null) return;
        shooterMotor.setPower(power);
        if (shooterMotor2 != null) {
            shooterMotor2.setPower(power);   // same power; its direction is opposite
        }
    }

    /** Flywheel speed in ticks/second (28 ticks per motor turn, so RPM = this / 28 * 60). */
    public double getShooterMotorVelocity() {
        if (shooterMotor == null) return 0;
        return shooterMotor.getVelocity();
    }

    /** How much current the shooter motor is pulling right now, in amps (0 if no shooter). */
    public double getShooterMotorAmps() {
        if (shooterMotor == null) return 0;
        return shooterMotor.getCurrent(CurrentUnit.AMPS);
    }

    /** How much current shooter2 is pulling right now, in amps (0 if no shooter2). */
    public double getShooter2MotorAmps() {
        if (shooterMotor2 == null) return 0;
        return shooterMotor2.getCurrent(CurrentUnit.AMPS);
    }

    // "Forward" = the direction that shoots. Flipped Dec 1 (was REVERSE): on the new robot the
    // wheel spun the wrong way, so FORWARD shoots now.
    // shooter2 always gets the OPPOSITE direction of shooter.
    // If the wheels spin backwards on the robot, swap REVERSE and FORWARD in these two methods.
    // If only shooter2 fights shooter, swap REVERSE and FORWARD on the shooter2 lines only.
    public void setForwardDirection(){
        if (shooterMotor == null) return;
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        if (shooterMotor2 != null) {
            shooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
        }
    }


    public void setFloat(){
        if (shooterMotor == null) return;
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (shooterMotor2 != null) {
            shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }
}
