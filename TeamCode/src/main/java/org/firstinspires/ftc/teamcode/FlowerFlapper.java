package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Outside intake: one motor named "Intake" in the robot configuration (Expansion Hub 0).
 *
 * <p>OPTIONAL PART: if this robot's configuration has no motor named "Intake" (like the second
 * robot), this class does nothing instead of crashing. isOnRobot() tells you which.</p>
 */
public class FlowerFlapper {

    private final Servo flowerServo;   // null when this robot has no intake
    private double lastPosition = 0;   // the position last sent to the servo (for the screen)

    public FlowerFlapper(HardwareMap hardwareMap, Telemetry telemetry) {
        // tryGet gives back null (instead of crashing) when the name is not in the configuration.
        flowerServo = hardwareMap.tryGet(Servo.class, "FlowerFlapper"); //Expansion Hub 0
        if (flowerServo != null) {   // no intake on this robot
            flowerServo.setPosition(0);
            lastPosition = 0;
        }
    }

    public boolean isOnRobot() {
        return flowerServo != null;
    }

    public void setPosition(double position) {
        if (flowerServo == null) return;   // no intake on this robot
        flowerServo.setPosition(position);
        lastPosition = position;
    }

    /** The position last sent to the servo (0 to 1). */
    public double getLastPosition() {
        return lastPosition;
    }
}

