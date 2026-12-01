package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Inside intake: the Core Hex motor named "Inside_Intake" in the robot configuration. (It took
 * the old conveyor's place, so the class is still called Conveyor.)
 *
 * <p>OPTIONAL PART: if this robot's configuration has no motor named "Inside_Intake" (like the
 * second robot), this class does nothing instead of crashing. isOnRobot() tells you which.</p>
 */
public class Conveyor {

    private final DcMotorEx conveyor;   // null when this robot has no inside intake

    public Conveyor(HardwareMap hardwareMap) {
        // tryGet gives back null (instead of crashing) when the name is not in the configuration.
        conveyor = hardwareMap.tryGet(DcMotorEx.class, "Inside_Intake");
    }

    /** True if this robot's configuration has the inside intake motor. */
    public boolean isOnRobot() {
        return conveyor != null;
    }

    public void setPower(double power) {
        if (conveyor == null) return;   // no inside intake on this robot
        conveyor.setPower(power);
    }

    public void setDirectionForward() {
        if (conveyor == null) return;
        conveyor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void setDirectionReverse() {
        if (conveyor == null) return;
        conveyor.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public void brake() {
        if (conveyor == null) return;
        conveyor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        conveyor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}
