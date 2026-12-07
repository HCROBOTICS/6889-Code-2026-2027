package org.firstinspires.ftc.teamcode.pedro.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.JavaUtil;

@TeleOp(name = "metesti (Blocks to Java)")
public class _2627teleop extends LinearOpMode {

    private DcMotor FL;
    private DcMotor BL;
    private DcMotor FR;
    private DcMotor BR;
    private DcMotor shooter;
    private Servo rightintakeservo;
    private Servo motorstopperservo;
    private DcMotor intake;
    private DcMotor secondintake;

    double boost;
    float yaw;
    float axial;
    float lateral;

    /**
     * This OpMode illustrates driving a 4-motor Omni-Directional (or Holonomic) robot.
     * This code will work with either a Mecanum-Drive or an X-Drive train.
     * Note that a Mecanum drive must display an X roller-pattern when viewed from above.
     *
     * Also note that it is critical to set the correct rotation direction for each motor. See details below.
     *
     * Holonomic drives provide the ability for the robot to move in three axes (directions) simultaneously.
     * Each motion axis is controlled by one Joystick axis.
     *
     * 1) Axial -- Driving forward and backward -- Left-joystick Forward/Backward
     * 2) Lateral -- Strafing right and left -- Left-joystick Right and Left
     * 3) Yaw -- Rotating Clockwise and counter clockwise -- Right-joystick Right and Left
     *
     * This code is written assuming that the right-side motors need to be reversed for the robot to drive forward.
     * When you first test your robot, if it moves backward when you push the left stick forward, then you must flip
     * the direction of all 4 motors (see code below).
     */
    @Override
    public void runOpMode() {
        double intake_power;
        ElapsedTime runtime;
        int motor_stopper;

        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");
        shooter = hardwareMap.get(DcMotor.class, "shooter");
        rightintakeservo = hardwareMap.get(Servo.class, "right intake servo");
        motorstopperservo = hardwareMap.get(Servo.class, "motor stopper servo");
        intake = hardwareMap.get(DcMotor.class, "intake");
        secondintake = hardwareMap.get(DcMotor.class, "second intake");

        runtime = new ElapsedTime();
        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        rightintakeservo.setDirection(Servo.Direction.FORWARD);
        motorstopperservo.setDirection(Servo.Direction.FORWARD);
        intake_power = 0.7;
        rightintakeservo.setPosition(0.5);
        motor_stopper = 0;
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        runtime.reset();
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        while (opModeIsActive()) {
            axial = -gamepad2.left_stick_y;
            lateral = gamepad2.left_stick_x;
            yaw = gamepad2.right_stick_x;
            if (gamepad2.left_bumper) {
                boost = -0.3;
            } else if (gamepad2.right_bumper) {
                boost = 0.2;
            } else {
                boost = 0;
            }
            drive();
            if (gamepad1.dpad_left) {
                intake.setPower(intake_power);
            } else if (gamepad1.y) {
                intake.setPower(-intake_power);
            } else if (gamepad1.dpad_right) {
                intake.setPower(0);
            }
            if (gamepad1.a) {
                rightintakeservo.setPosition(0.5);
            }
            if (gamepad1.dpad_up) {
                rightintakeservo.setPosition(0.8);
            }
            if (gamepad1.dpad_down) {
                rightintakeservo.setPosition(0.87);
            }
            if (gamepad1.right_trigger > 0) {
                shooter.setPower(1);
                if (((DcMotorEx) shooter).getVelocity() > 1250) {
                    shooter.setPower(0.25);
                }
                if (((DcMotorEx) shooter).getVelocity() > 1100) {
                    secondintake.setPower(1);
                } else {
                    secondintake.setPower(0);
                }
            } else if (gamepad1.left_trigger > 0) {
                shooter.setPower(-0.75);
                ((DcMotorEx) shooter).setVelocity(-500);
                secondintake.setPower(-0.7);
                if (!gamepad1.start) {
                    intake.setPower(intake_power);
                }
            } else {
                ((DcMotorEx) shooter).setVelocity(0);
                shooter.setPower(0);
            }
            if (!(gamepad1.right_trigger > 0 || gamepad1.left_trigger > 0)) {
                secondintake.setPower(0);
            }
            telemetry.addData("velo", ((DcMotorEx) shooter).getVelocity());
            telemetry.update();
        }
    }

    /**
     * Describe this function...
     */
    private void drive() {
        int frontLeftPower;
        int frontRightPower;
        int backLeftPower;
        int backRightPower;

        if (gamepad2.left_stick_x > 0.07 || gamepad2.right_stick_x > 0.07 || gamepad2.left_stick_y > 0.07 || gamepad2.left_stick_x < -0.07 || gamepad2.right_stick_x < -0.07 || gamepad2.left_stick_y < -0.07) {
            frontLeftPower = (int) ((axial + lateral + yaw) * 0.7 + boost);
            frontRightPower = (int) (((axial - lateral) - yaw) * 0.7 + boost);
            backLeftPower = (int) (((axial - lateral) + yaw) * 0.7 + boost);
            backRightPower = (int) (((axial + lateral) - yaw) * 0.7 + boost);
        } else {
            frontLeftPower = 0;
            backRightPower = 0;
            frontRightPower = 0;
            backLeftPower = 0;
        }
        FL.setPower(frontLeftPower);
        FR.setPower(frontRightPower);
        BL.setPower(backLeftPower);
        BR.setPower(backRightPower);
    }
}