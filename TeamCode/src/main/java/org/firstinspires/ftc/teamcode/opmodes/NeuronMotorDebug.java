package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;

/**
 * Drive motor assignment + direction debug for Neuron Pathing.
 *
 * Hold a face button to spin ONE drive motor at a time:
 *   A = frontLeft    B = frontRight
 *   X = backLeft     Y = backRight
 * Hold RIGHT BUMPER + a face button for the second motor on that corner (8-motor drive):
 *   RB+A = motor1 (FL)   RB+B = motor2 (FR)   RB+X = motor3 (BL)   RB+Y = motor4 (BR)
 * Hold LEFT TRIGGER + a face button to spin BOTH motors on that corner together: they must
 * not fight each other (no buzzing/stalling). If they do, flip that MOTORn_REVERSED in
 * NeuronDrive.
 *
 * What to check (robot on blocks, wheels off the ground):
 *   1. ASSIGNMENT: the wheel that spins is the one named on telemetry.
 *      If not, fix the names in your robot configuration (or the NAMES below).
 *   2. DIRECTION: with the default (standard mecanum) directions applied, every
 *      wheel should spin so the robot would roll FORWARD.
 *      The Neuron docs assume frontLeft/backLeft are the reversed motors.
 *   3. ENCODERS: the encoder count shown should go UP when the wheel spins forward.
 *
 * Controls:
 *   Left bumper  : toggle "Neuron default directions" (left side reversed) vs RAW (all FORWARD)
 *   D-pad up/down: raise/lower test power (0.05 steps, 0.10 to 1.00)
 *
 * Tip: run once in RAW mode to see each motor's natural direction, then in
 * DEFAULT mode to confirm the robot-forward result.
 */
@TeleOp(name = "Neuron Motor Debug", group = "Neuron")
public class NeuronMotorDebug extends LinearOpMode {

    // Hardware config names (the defaults the Neuron Pathing docs use)
    private static final String FRONT_LEFT_NAME  = "frontLeft";
    private static final String FRONT_RIGHT_NAME = "frontRight";
    private static final String BACK_LEFT_NAME   = "backLeft";
    private static final String BACK_RIGHT_NAME  = "backRight";

    private static final double POWER_STEP = 0.05;
    private static final double MIN_POWER = 0.10;
    private static final double MAX_POWER = 1.00;

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx motor1, motor2, motor3, motor4; // second motor on FL, FR, BL, BR

    private double testPower = 0.30;
    private boolean useNeuronDefaults = true;

    // edge detection for toggles
    private boolean lastLeftBumper, lastDpadUp, lastDpadDown;

    @Override
    public void runOpMode() {
        frontLeft  = hardwareMap.get(DcMotorEx.class, FRONT_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT_NAME);
        backLeft   = hardwareMap.get(DcMotorEx.class, BACK_LEFT_NAME);
        backRight  = hardwareMap.get(DcMotorEx.class, BACK_RIGHT_NAME);
        motor1 = hardwareMap.get(DcMotorEx.class, NeuronDrive.MOTOR1_NAME);
        motor2 = hardwareMap.get(DcMotorEx.class, NeuronDrive.MOTOR2_NAME);
        motor3 = hardwareMap.get(DcMotorEx.class, NeuronDrive.MOTOR3_NAME);
        motor4 = hardwareMap.get(DcMotorEx.class, NeuronDrive.MOTOR4_NAME);

        for (DcMotorEx m : allMotors()) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        applyDirections();

        telemetry.addLine("Neuron Motor Debug ready");
        telemetry.addLine("A=FL  B=FR  X=BL  Y=BR (hold); RB+button = motor1-4; LT+button = both");
        telemetry.addLine("LB = toggle directions, DPad up/down = power");
        telemetry.addLine("Put the robot on blocks first!");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            handleToggles();

            // Only one motor runs at a time; if several buttons are held,
            // priority is A, B, X, Y so wheels never fight each other.
            // Which corner (A/B/X/Y), and whether to run the main motor, the second motor
            // (right bumper) or both (left trigger)
            DcMotorEx main = null, second = null;
            String corner = "none";
            if (gamepad1.a) { main = frontLeft; second = motor1; corner = "FL"; }
            else if (gamepad1.b) { main = frontRight; second = motor2; corner = "FR"; }
            else if (gamepad1.x) { main = backLeft; second = motor3; corner = "BL"; }
            else if (gamepad1.y) { main = backRight; second = motor4; corner = "BR"; }

            boolean both = gamepad1.left_trigger > 0.5;
            boolean secondOnly = !both && gamepad1.right_bumper;
            String active = corner.equals("none") ? "none"
                    : corner + (both ? " (both motors)" : secondOnly ? " (second motor)" : " (main motor)");

            for (DcMotorEx m : allMotors()) {
                boolean run = (m == main && !secondOnly) || (m == second && (secondOnly || both));
                m.setPower(run ? testPower : 0);
            }

            telemetry.addData("Active motor", active);
            telemetry.addData("Test power", "%.2f", testPower);
            telemetry.addData("Directions", useNeuronDefaults
                    ? "NEURON DEFAULT (FL, BL reversed)"
                    : "RAW (all FORWARD)");
            telemetry.addLine();
            addMotorLine("frontLeft  (A)", frontLeft);
            addMotorLine("frontRight (B)", frontRight);
            addMotorLine("backLeft   (X)", backLeft);
            addMotorLine("backRight  (Y)", backRight);
            addMotorLine("motor1 FL  (RB+A)", motor1);
            addMotorLine("motor2 FR  (RB+B)", motor2);
            addMotorLine("motor3 BL  (RB+X)", motor3);
            addMotorLine("motor4 BR  (RB+Y)", motor4);
            telemetry.update();
        }

        stopAll();
    }

    private void handleToggles() {
        boolean lb = gamepad1.left_bumper;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        if (lb && !lastLeftBumper) {
            useNeuronDefaults = !useNeuronDefaults;
            stopAll();
            applyDirections();
        }
        if (up && !lastDpadUp) {
            testPower = Range.clip(testPower + POWER_STEP, MIN_POWER, MAX_POWER);
        }
        if (down && !lastDpadDown) {
            testPower = Range.clip(testPower - POWER_STEP, MIN_POWER, MAX_POWER);
        }

        lastLeftBumper = lb;
        lastDpadUp = up;
        lastDpadDown = down;
    }

    private void applyDirections() {
        if (useNeuronDefaults) {
            // Same convention NeuronDrive's constructor uses for standard mecanum wiring
            frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
            backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
            frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
            backRight.setDirection(DcMotorSimple.Direction.FORWARD);
            // Second motors use the same settings NeuronDrive does
            motor1.setDirection(dir(NeuronDrive.MOTOR1_REVERSED));
            motor2.setDirection(dir(NeuronDrive.MOTOR2_REVERSED));
            motor3.setDirection(dir(NeuronDrive.MOTOR3_REVERSED));
            motor4.setDirection(dir(NeuronDrive.MOTOR4_REVERSED));
        } else {
            for (DcMotorEx m : new DcMotorEx[]{motor1, motor2, motor3, motor4}) {
                m.setDirection(DcMotorSimple.Direction.FORWARD);
            }
            frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
            backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
            frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
            backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        }
    }

    private void addMotorLine(String label, DcMotorEx m) {
        telemetry.addData(label, "dir=%s  power=%.2f  enc=%d",
                m.getDirection(), m.getPower(), m.getCurrentPosition());
    }

    private void stopAll() {
        for (DcMotorEx m : allMotors()) {
            m.setPower(0);
        }
    }

    private DcMotorEx[] allMotors() {
        return new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight,
                motor1, motor2, motor3, motor4};
    }

    private static DcMotorSimple.Direction dir(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }
}