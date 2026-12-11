package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Outside intake: one motor named "Intake" in the robot configuration (Expansion Hub 0).
 *
 * <p>OPTIONAL PART: if this robot's configuration has no motor named "Intake" (like the second
 * robot), this class does nothing instead of crashing. isOnRobot() tells you which.</p>
 */
public class FlowerFlapper {

    private final DcMotorEx flowerServo;   // null when this robot has no intake

    public FlowerFlapper(HardwareMap hardwareMap) {
        // tryGet gives back null (instead of crashing) when the name is not in the configuration.
       flowerServo = hardwareMap.tryGet(DcMotorEx.class, "FlowerFlapper"); //Expansion Hub 0
        setDirectionForward();   // start out pulling in, even in OpModes that never set a direction
    }

    public boolean isOnRobot() {
        return flowerServo != null;
    }

    public void setPower(double power) {
        if (flowerServo == null) return;   // no intake on this robot
        flowerServo.setPower(power);
    }

    // Flipped Nov 30: the outside intake was spinning backward, so "forward" (pull in) is REVERSE.
    public void setDirectionReverse() {
        if (flowerServo == null) return;
        flowerServo.setDirection(DcMotorEx.Direction.FORWARD);
    }

    public void setDirectionForward() {
        if (flowerServo == null) return;
        flowerServo.setDirection(DcMotorEx.Direction.REVERSE);
    }
}