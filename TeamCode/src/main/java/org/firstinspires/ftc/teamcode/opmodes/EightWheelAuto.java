package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.neuronpathing.MathFunc;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;

/**
 * Simple timed auto for the 8-motor mecanum drive: drives for DRIVE_TIME_MS at
 * DRIVE_POWER (e.g. to park), then stops. No alliance and no mechanisms.
 *
 * The robot has no odometry pods anymore, so it can't drive to field points; it drives by
 * time instead. The Pinpoint's IMU still gives heading, which is used to hold the
 * starting heading so the robot drives straight.
 * Tune the numbers in FTC Dashboard under "EightWheelAuto".
 */
@Config
@Autonomous(name = "8 Wheel Auto", preselectTeleOp = "8 Wheel TeleOp")
public class EightWheelAuto extends LinearOpMode {
    /** Wait this long after START before driving (e.g. to stay out of a partner's way). */
    public static double START_DELAY_MS = 0;
    /** How long to drive, and how hard. */
    public static double DRIVE_TIME_MS = 1500;
    public static double DRIVE_POWER = 0.4;
    /** Direction to drive: forward (+1 = forward, -1 = backward) and strafe (+1 = right). */
    public static double FORWARD = 1, STRAFE = 0;
    /** Heading hold: turn power per degree of heading error (NeuronDrive's auto hP). */
    public static double HEADING_P = 0.05;
    public static double MAX_TURN = 0.3;

    @Override
    public void runOpMode() {
        NeuronLocalizer localizer = new NeuronLocalizer(hardwareMap, telemetry, /*xOffsetMm=*/144.0, /*yOffsetMm=*/-144.0);
        NeuronDrive drive = new NeuronDrive(hardwareMap, localizer, /*trackWidthIn=*/405.0 / 25.4);
        localizer.calibrate(true);

        telemetry.addLine("8 Wheel Auto ready");
        telemetry.addData("plan", "drive %.0f ms at %.2f power", DRIVE_TIME_MS, DRIVE_POWER);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < START_DELAY_MS) {
            idle();
        }

        drive.update();
        double startHeading = drive.pose.h;
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < DRIVE_TIME_MS) {
            drive.update();
            // CCW-positive heading error; drive() turns clockwise for positive rx
            double errorDeg = Math.toDegrees(MathFunc.angleWrap(startHeading - drive.pose.h));
            double turn = Range.clip(-HEADING_P * errorDeg, -MAX_TURN, MAX_TURN);
            drive.drive(FORWARD, STRAFE, turn / DRIVE_POWER, DRIVE_POWER);

            telemetry.addData("time (ms)", "%.0f / %.0f", timer.milliseconds(), DRIVE_TIME_MS);
            telemetry.addData("heading error (deg)", "%.1f", errorDeg);
            telemetry.update();
        }

        drive.drive(0, 0, 0, DRIVE_POWER);
    }
}
