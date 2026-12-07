
package org.firstinspires.ftc.teamcode.pedro.teleops;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@Disabled
@TeleOp(name = "GPT Example")
public class exampleCode extends LinearOpMode {

    // Drive motors
    private DcMotor FL;
    private DcMotor BL;
    private DcMotor FR;
    private DcMotor BR;

    // Mechanism motors
    private DcMotorEx shooter;
    private DcMotor intake;
    private DcMotor secondintake;

    // Servos
    private Servo rightintakeservo;
    private Servo motorstopperservo;

    // Drive variables
    private double axial;
    private double lateral;
    private double yaw;

    // Driving speed
    private double speedMultiplier = 0.7;

    // Intake power
    private final double intakePower = 0.7;

    @Override
    public void runOpMode() {

        // ==============================
        // HARDWARE INITIALIZATION
        // ==============================

        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        intake = hardwareMap.get(DcMotor.class, "intake");
        secondintake = hardwareMap.get(DcMotor.class, "second intake");

        rightintakeservo = hardwareMap.get(Servo.class, "right intake servo");
        motorstopperservo = hardwareMap.get(Servo.class, "motor stopper servo");

        // ==============================
        // MOTOR DIRECTIONS
        // ==============================

        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);

        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);

        shooter.setDirection(DcMotor.Direction.REVERSE);

        // ==============================
        // BRAKING SETTINGS
        // ==============================

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ==============================
        // SERVO INITIALIZATION
        // ==============================

        rightintakeservo.setDirection(Servo.Direction.FORWARD);
        motorstopperservo.setDirection(Servo.Direction.FORWARD);

        rightintakeservo.setPosition(0.5);

        // ==============================
        // READY
        // ==============================

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        // ==============================
        // MAIN TELEOP LOOP
        // ==============================

        while (opModeIsActive()) {

            // =================================
            // DRIVE CONTROLS - GAMEPAD 2
            // =================================

            axial = -gamepad2.left_stick_y;
            lateral = gamepad2.left_stick_x;
            yaw = gamepad2.right_stick_x;

            // Speed selection
            if (gamepad2.left_bumper) {

                // Precision mode
                speedMultiplier = 0.35;

            } else if (gamepad2.right_bumper) {

                // Full speed
                speedMultiplier = 1.0;

            } else {

                // Normal speed
                speedMultiplier = 0.7;
            }

            drive();


            // =================================
            // MAIN INTAKE - GAMEPAD 1
            // =================================

            if (gamepad1.dpad_left) {

                intake.setPower(intakePower);

            } else if (gamepad1.y) {

                intake.setPower(-intakePower);

            } else if (gamepad1.dpad_right) {

                intake.setPower(0);
            }


            // =================================
            // RIGHT INTAKE SERVO
            // =================================

            if (gamepad1.a) {
                rightintakeservo.setPosition(0.5);
            }

            if (gamepad1.dpad_up) {
                rightintakeservo.setPosition(0.8);
            }

            if (gamepad1.dpad_down) {
                rightintakeservo.setPosition(0.87);
            }


            // =================================
            // SHOOTER - GAMEPAD 1
            // =================================

            if (gamepad1.right_trigger > 0) {

                // Run shooter forward
                shooter.setPower(1.0);

                // Reduce power after reaching speed threshold
                if (shooter.getVelocity() > 1250) {
                    shooter.setPower(0.25);
                }

                // Feed balls when shooter reaches speed
                if (shooter.getVelocity() > 1100) {
                    secondintake.setPower(1.0);
                } else {
                    secondintake.setPower(0);
                }

            } else if (gamepad1.left_trigger > 0) {

                // Reverse shooter
                shooter.setPower(-0.75);

                // Reverse second intake
                secondintake.setPower(-0.7);

                // Run main intake unless start is pressed
                if (!gamepad1.start) {
                    intake.setPower(intakePower);
                }

            } else {

                // Stop shooter
                shooter.setPower(0);
            }


            // =================================
            // STOP SECOND INTAKE WHEN NOT SHOOTING
            // =================================

            if (!(gamepad1.right_trigger > 0 ||
                    gamepad1.left_trigger > 0)) {

                secondintake.setPower(0);
            }


            // =================================
            // TELEMETRY
            // =================================

            telemetry.addData("Shooter Velocity", shooter.getVelocity());
            telemetry.addData("Drive Speed", speedMultiplier);
            telemetry.addData("Axial", axial);
            telemetry.addData("Lateral", lateral);
            telemetry.addData("Yaw", yaw);

            telemetry.update();

            idle();
        }
    }


    // =====================================
    // MECANUM DRIVE FUNCTION
    // =====================================

    private void drive() {

        // Apply deadzone to joystick inputs
        double y = applyDeadzone(axial, 0.06);
        double x = applyDeadzone(lateral, 0.06);
        double turn = applyDeadzone(yaw, 0.06);


        // Calculate wheel powers
        double frontLeftPower = y + x + turn;
        double frontRightPower = y - x - turn;
        double backLeftPower = y - x + turn;
        double backRightPower = y + x - turn;


        // Normalize motor powers
        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(turn),
                1.0
        );

        frontLeftPower /= denominator;
        frontRightPower /= denominator;
        backLeftPower /= denominator;
        backRightPower /= denominator;


        // Apply speed multiplier
        FL.setPower(frontLeftPower * speedMultiplier);
        FR.setPower(frontRightPower * speedMultiplier);

        BL.setPower(backLeftPower * speedMultiplier);
        BR.setPower(backRightPower * speedMultiplier);
    }


    // =====================================
    // JOYSTICK DEADZONE
    // =====================================

    private double applyDeadzone(double value, double deadzone) {

        if (Math.abs(value) < deadzone) {
            return 0.0;
        }

        return Math.copySign(
                (Math.abs(value) - deadzone) / (1.0 - deadzone),
                value
        );
    }
}
