package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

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
        telemetry.update();
        // Keep the result on the Driver Station until Stop is pressed.
        while (opModeIsActive()) {
            idle();
        }


    }

}
