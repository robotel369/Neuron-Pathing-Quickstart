package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;

/**
 * Drive-only TeleOp for the 8-motor mecanum drive. No intake, shooter or other
 * mechanisms, and no alliance: it only needs the 8 drive motors (frontLeft, frontRight,
 * backLeft, backRight, motor1-motor4) and the Pinpoint ("pinpoint").
 *
 * Left stick: drive forward/back and strafe. Right stick x: turn.
 * Hold right bumper for slow mode (SLOW_POWER), for lining up.
 */
@Config
@TeleOp(name = "8 Wheel TeleOp")
public class EightWheelTeleOp extends LinearOpMode {
    /** Max drive power normally and in slow mode (right bumper held). */
    public static double DRIVE_POWER = 0.75;
    public static double SLOW_POWER = 0.35;
    /** Turning is scaled to this fraction of the drive power. */
    public static double TURN_SCALE = 0.8;

    @Override
    public void runOpMode() {
        NeuronLocalizer localizer = new NeuronLocalizer(hardwareMap, telemetry, /*xOffsetMm=*/144.0, /*yOffsetMm=*/-144.0);
        NeuronDrive drive = new NeuronDrive(hardwareMap, localizer, /*trackWidthIn=*/405.0 / 25.4);
        localizer.calibrate(true);

        telemetry.addLine("8 Wheel TeleOp ready");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double power = gamepad1.right_bumper ? SLOW_POWER : DRIVE_POWER;
            drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                    gamepad1.right_stick_x * TURN_SCALE, power);
            drive.update();

            telemetry.addData("mode", gamepad1.right_bumper ? "SLOW" : "normal");
            telemetry.addData("heading (deg)", Math.toDegrees(drive.pose.h));
            telemetry.update();
        }
    }
}
