package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config

@Autonomous(name = "Find Square", group = "Autos")
public class squareCal extends FTC30741Base {


// Total seconds for the shot, spin-up included. Tune live in Dashboard under Spot1.
public static double SHOOT_SECONDS = 7.0;

    @Override
    public void runOpMode() throws InterruptedException {
        // Drive, outside intake ("Intake"), shooter ("shooter" + "shooter2") and inside intake
        // ("flapper"). Parts missing from the configuration just do nothing (robot 2).
        initOpMode(true, true, true, true, false);
        initVision();
        initOdometry();   // the Pinpoint: where the robot is on the field (see FieldSettings)

        telemetry.addLine("");
        telemetry.update();
        // Before Start: X = blue, B = red. The robot starts at spot 1.
        int spot = waitForStartPickingField(false, 1);
        startFieldTracking(spot);

        double giveUpTime = now() + 30.0;

        if (opModeIsActive()) {
           drive.driveSquares(1, 0.75, 0, 0, this::opModeIsActive);
           telemetry.update();
        }


        drive.driveRobotCentric(0, 0, 0);

        // Remember where the robot ended, so TeleopDrive carries on from here.
        field.savePose();

        telemetry.addLine("Test complete!");
        if (!drive.lastDriveProblem.isEmpty()) {
            telemetry.addLine("DRIVE STOPPED: " + drive.lastDriveProblem);
        }
        // What the Pinpoint thinks happened. Measure how far the robot REALLY went and compare:
        // it should have moved 24 inches. Raw counts for 24 in with 4-bar pods: about 12,100.
        if (odo != null) {
            odo.update();
            telemetry.addData("Pinpoint status", odo.getDeviceStatus());
            telemetry.addData("Pinpoint X / Y (in)", "%.1f / %.1f",
                    odo.getPosition().getX(DistanceUnit.INCH), odo.getPosition().getY(DistanceUnit.INCH));
            telemetry.addData("Pinpoint heading (deg)", "%.1f", odo.getPosition().getHeading(AngleUnit.DEGREES));
            // When the motors were cut vs. now: if "now" is much bigger, the robot kept rolling.
            telemetry.addData("Pinpoint said done at (in)", "%.1f after %.1f s",
                    drive.lastDriveEndedInches, drive.lastDriveSeconds);
            // Counts for this drive only. 4-bar pods: about 505 per inch, 12,100 for 24 in.
            telemetry.addData("Pod counts this drive X / Y", "%d / %d",
                    odo.getEncoderX() - drive.lastDriveStartCountX, odo.getEncoderY() - drive.lastDriveStartCountY);
        } else {
            telemetry.addLine("No Pinpoint: drove by wheel ticks (1100 per square)");
        }
        telemetry.update();
        // Keep the result on the Driver Station until Stop is pressed.
        while (opModeIsActive()) {
            idle();
        }


    }

}
