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

// Drive power for the one-square test. Change it live in Dashboard under squareCal
// (try 0.3 to see if the Pinpoint matches the tape at low speed).
public static double DRIVE_POWER = 0.3;
public static double TRAVEL_TIME = 5.0;
public static double numSquare = .05;

// true = drive the square by wheel ticks (driveTicks: shows all four wheels, stops after 5 s).
// false = drive it with the Pinpoint (driveSquares). Switch it live in Dashboard under squareCal.
public static boolean USE_TICKS = true;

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

        // Where each wheel and Pinpoint pod started, so the result shows this drive only.
        double[] wheelStart = drive.getWheelPositions();
        int podStartX = odo != null ? odo.getEncoderX() : 0;
        int podStartY = odo != null ? odo.getEncoderY() : 0;

        if (opModeIsActive()) {
            if (USE_TICKS) {
                drive.driveTicks(drive.squares(.3), 0, 0,-.3, this::opModeIsActive);
                drive.driveTicks(drive.squares(1), .3, 0,0, this::opModeIsActive);
                drive.driveTicks(drive.squares(.2), 0, 0,-.3, this::opModeIsActive);
                drive.driveTicks(drive.squares(3), 0, -.5,0, this::opModeIsActive);
                drive.driveTicks(drive.squares(.01), 0, 0,.3, this::opModeIsActive);
                drive.driveTicks(drive.squares(4.5), .3, 0,0, this::opModeIsActive);
                drive.driveTicks(drive.squares(.1), 0, 0,-.3, this::opModeIsActive);
            } else {
                drive.driveSquares(1, DRIVE_POWER, 0, 0, this::opModeIsActive);
            }
            telemetry.update();
        }


        drive.driveRobotCentric(0, 0, 0);

        // Remember where the robot ended, so TeleopDrive carries on from here.
        field.savePose();

        // Let the robot finish rolling before reading where it ended.
        sleep(500);

        // Build the result once. It is also kept in MecanumDrive.lastDriveReport, so it still shows
        // on the next INIT screen (Find Square or Pinpoint Odometry) if the Driver Station clears it
        // when the 30-second auto timer runs out.
        StringBuilder r = new StringBuilder(USE_TICKS
                ? String.format("Find Square result (wheel ticks, %.0f per square):", drive.squares(1))
                : "Find Square result (Pinpoint):");
        if (!drive.lastDriveProblem.isEmpty()) {
            r.append("\nDRIVE STOPPED: ").append(drive.lastDriveProblem);
        }
        // Every wheel's ticks for this drive. A wheel near 0 = check its encoder cable.
        double[] wheelEnd = drive.getWheelPositions();
        r.append(String.format("\nWheel ticks FL / FR: %.0f / %.0f", wheelEnd[0] - wheelStart[0], wheelEnd[1] - wheelStart[1]));
        r.append(String.format("\nWheel ticks BL / BR: %.0f / %.0f", wheelEnd[2] - wheelStart[2], wheelEnd[3] - wheelStart[3]));
        if (odo != null && USE_TICKS) {
            odo.update();
            r.append(String.format("\nPinpoint X / Y where it ended: %.1f / %.1f in",
                    odo.getPosition().getX(DistanceUnit.INCH), odo.getPosition().getY(DistanceUnit.INCH)));
            r.append(String.format("\nHeading: %.1f deg", odo.getPosition().getHeading(AngleUnit.DEGREES)));
            r.append(String.format("\nPod counts this drive X / Y: %d / %d",
                    odo.getEncoderX() - podStartX, odo.getEncoderY() - podStartY));
            r.append("\nPinpoint status: ").append(odo.getDeviceStatus());
        } else if (odo != null) {
            odo.update();
            // When the motors were cut vs. where it ended: if "ended" is much bigger, it kept rolling.
            r.append(String.format("\nMotors cut at %.1f in, %.0f in/s, after %.1f s",
                    drive.lastDriveEndedInches, drive.lastDriveCutSpeed, drive.lastDriveSeconds));
            r.append(String.format("\nAfter the finish creep: %.1f in along the line", drive.lastDriveFinalInches));
            r.append(String.format("\nPinpoint X / Y where it ended: %.1f / %.1f in",
                    odo.getPosition().getX(DistanceUnit.INCH), odo.getPosition().getY(DistanceUnit.INCH)));
            r.append(String.format("\nHeading: %.1f deg", odo.getPosition().getHeading(AngleUnit.DEGREES)));
            // When did it turn? start -> motors cut (while driving) -> stopped rolling (braking) -> end (creep).
            r.append(String.format("\nHeading start / cut / stopped / end: %.1f / %.1f / %.1f / %.1f",
                    drive.lastDriveStartHeading, drive.lastDriveCutHeading, drive.lastDriveStoppedHeading,
                    odo.getPosition().getHeading(AngleUnit.DEGREES)));
            // Counts for this drive only. 4-bar pods: about 505 per inch, 11,900 for one 23.5 in square.
            r.append(String.format("\nPod counts this drive X / Y: %d / %d",
                    odo.getEncoderX() - drive.lastDriveStartCountX, odo.getEncoderY() - drive.lastDriveStartCountY));
            r.append("\nPinpoint status: ").append(odo.getDeviceStatus());
        } else {
            r.append("\nNo Pinpoint: drove by wheel ticks (1100 per square)");
        }
        MecanumDrive.lastDriveReport = r.toString();

        // Keep sending the result to the Driver Station until Stop (or the 30-second timer).
        while (opModeIsActive()) {
            telemetry.addLine("Test complete!");
            telemetry.addLine(MecanumDrive.lastDriveReport);
            telemetry.update();
            sleep(250);
        }
    }

}
