package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Outside intake: one motor named "Intake" in the robot configuration (Expansion Hub 0).
 *
 * <p>OPTIONAL PART: if this robot's configuration has no motor named "Intake" (like the second
 * robot), this class does nothing instead of crashing. isOnRobot() tells you which.</p>
 */
public class Intake {

    private final DcMotorEx intakeMotor;   // null when this robot has no intake

    public Intake(HardwareMap hardwareMap) {
        // tryGet gives back null (instead of crashing) when the name is not in the configuration.
        intakeMotor = hardwareMap.tryGet(DcMotorEx.class, "Intake"); //Expansion Hub 0
        setDirectionForward();   // start out pulling in, even in OpModes that never set a direction
    }

    /** True if this robot's configuration has the intake motor. */
    public boolean isOnRobot() {
        return intakeMotor != null;
    }

    public void setPower(double power) {
        if (intakeMotor == null) return;   // no intake on this robot
        intakeMotor.setPower(power);
    }

    // Flipped Nov 30: the outside intake was spinning backward, so "forward" (pull in) is REVERSE.
    public void setDirectionReverse() {
        if (intakeMotor == null) return;
        intakeMotor.setDirection(DcMotorEx.Direction.FORWARD);
    }

    public void setDirectionForward() {
        if (intakeMotor == null) return;
        intakeMotor.setDirection(DcMotorEx.Direction.REVERSE);
    }
}
