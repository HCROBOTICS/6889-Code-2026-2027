package org.firstinspires.ftc.teamcode.pedro.autos;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.hardware.limelightvision.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

@Autonomous(name = "RED AUTONOMOUS")
public class RED_AUTO extends OpMode {
    private Follower follower;
    private Servo leftServo;
    private Servo rightServo;
    private Servo motorstopperservo;
    private DcMotor shooter;
    private DcMotor backShooter;
    private DcMotor intake;
    private DcMotor intake2;
    private double rightServoPos;
    private boolean redTagSeenAtCheck = false;
    Limelight3A limelight;
    ArrayList<Integer> tags = new ArrayList<>();
    private final PoseFactory p = PoseFactory.degrees(); // (X, Y, heading in deg.)

    private final Pose startPose = p.of(8, 24, 0);
    private final Pose checkPath1 = p.of(60, 37.17, 90);
    private final Pose path1r = p.of(19, 20, 45);
    private final Pose flower1 = p.of(30, 48.54, 180);
    private final Pose flower2 = p.of(20.5, 48.54, 180);
    private final Pose path1l = p.of(60, 122.90, -90);
    private final Pose path1lDone = p.of(17, 106.83, -180);
    private final Pose path1rDone = p.of(17, 92.00, 180); //curve with ctrlPose1

    private final Pose controlPose1 = p.of(24.839636913767023, 46.440242057488646, 0);
    private final Pose controlPose2 = p.of(34.08320726172465, 31.83963691376701, 0);


    private Path checkPath() {
        return line(startPose, checkPath1).linear(startPose, checkPath1).with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }
    private Path path1r() {
        return line(checkPath1, path1r).linear(checkPath1, path1r).with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }
    private Path path1l() {
        return line(checkPath1, path1l).constant(path1l).with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }
    private Path path1lDone() {
        return line(path1l, path1lDone).constant(path1lDone).with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    private Path path1rDone() {
        return curve(path1r, controlPose1, path1rDone).linear(path1r, path1rDone).with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }
    private Path flower1() {
        return line(path1r, flower1).linear(path1r, flower1).with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }
    private Path flower2() {
        return line(flower1, flower2).linear(flower1, flower2).with(Constants.foresightConfig.maxPathSpeed.at(0.4));
    }
    private Path flowerReturnToFlower1() {
        return line(flower2, flower1).linear(flower2, flower1).with(Constants.foresightConfig.maxPathSpeed.at(0.4));
    }

    private Path flowerReturnToCheck() {
        return curve(flower1, controlPose2, checkPath1).linear(flower1, checkPath1).with(Constants.foresightConfig.maxPathSpeed.at(0.75));
    }

    private boolean hasAnyTag(int... tagIds) {
        for (int tagId : tagIds) {
            if (tags.contains(tagId)) {
                return true;
            }
        }
        return false;
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> rightServoPos = 0.5),
                follow(follower, path1r()),

                shoot(),
                waitMs(200),
                flower(),
                // Allow Limelight time to get a reading
                waitMs(300),

                // Save whether a red tag was detected at the checking position
                instant(() -> redTagSeenAtCheck = hasAnyTag(34, 35, 36, 37)),


                // If ANY are detected: Red is 34, 35, 36, 37; Blue is 42, 43, 44, 45
                //      RIGHT
                // Otherwise:
                //      LEFT
                conditional(
                        () -> redTagSeenAtCheck,

                        // RIGHT
                        sequential(
                                follow(follower, path1r()),
                                shoot(),
                                follow(follower, path1rDone())
                        ),

                        // LEFT
                        sequential(
                                follow(follower, path1l()),
                                shoot(),
                                follow(follower, path1lDone())
                        )
                )
        );
    }


    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(6); //Red is 6, Blue is 7
        //result.getPipeLineIndex()


        //leftServo = hardwareMap.get(Servo.class, "left intake servo");
        rightServo = hardwareMap.get(Servo.class, "right intake servo");
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake2 = hardwareMap.get(DcMotor.class, "second intake");
        shooter = hardwareMap.get(DcMotor.class, "shooter");
        backShooter = hardwareMap.get(DcMotor.class, "small wheel");
        motorstopperservo = hardwareMap.get(Servo.class, "motor stopper servo");

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //rightStartServo = rightServo.getPosition();
        //leftStartServo = rightServo.getPosition();
        //leftServo.setPosition(0);

        telemetry.addData("Status:", "Press start");
        telemetry.update();

    }

    @Override
    public void start() {
        rightServoPos = 0.5;

        schedule(autoRoutine());

        intake.setPower(0);
        shooter.setPower(-0.3);
    }

    @Override
    public void loop() {

        follower.update();

        // Update tags first
        tags.clear();

        LLResult result = limelight.getLatestResult();

        // Clear old detections so invalid frames don't leave stale tags
        tags.clear();


        telemetry.addData("Limelight Connected", limelight.isConnected());
        telemetry.addData("Following Path", follower.following());

        if (result != null && result.isValid()) {

            telemetry.addData("Pipeline", result.getPipelineIndex());

            List<LLResultTypes.FiducialResult> fiducials =
                    result.getFiducialResults();

            telemetry.addData("AprilTags Detected", fiducials.size());

            for (LLResultTypes.FiducialResult fiducial : fiducials) {

                telemetry.addData(
                        "Tag ID",
                        fiducial.getFiducialId()
                );

                telemetry.addData(
                        "Target X",
                        fiducial.getTargetXDegrees()
                );

                telemetry.addData(
                        "Target Y",
                        fiducial.getTargetYDegrees()
                );

                tags.add(fiducial.getFiducialId());
            }

        } else {
            telemetry.addLine("No valid Limelight result");
        }

        // Execute scheduler after updating tags
        Scheduler.execute();

        // Apply servo position
        rightServo.setPosition(rightServoPos);

        telemetry.addData("Following Path", follower.following());
        telemetry.addData("Detected Tag IDs", tags.toString());
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Path Completion", follower.completion());
        telemetry.addData("Remaining Distance", follower.remainingDistance());
        telemetry.addData("Distance to Endpoint", follower.distanceToEndpoint());

        telemetry.update();

    }

    @Override
    public void stop() {

        rightServoPos = 0.5;
        rightServo.setPosition(0.5);

        intake.setPower(0);
        shooter.setPower(0);

        motorstopperservo.setPosition(0);

        limelight.stop();
    }

    private Command shoot() {
        return sequential(
                instant(() -> rightServoPos = 0.5),
                // Start shooter
                instant(() -> shooter.setPower(-0.75)),
                instant(() -> backShooter.setPower(0.5)),

                // Let shooter spin up
                waitMs(2000),

                // Open the stopper
                instant(() -> motorstopperservo.setPosition(0.3)),

                // Feed the balls
                instant(() -> intake.setPower(-0.9)),
                instant(() -> intake2.setPower(-0.8)),

                // Keep feeding for 2 seconds
                waitMs(2000),

                // Stop feeding
                instant(() -> intake.setPower(0)),
                instant(() -> intake2.setPower(0)),

                // Close stopper
                instant(() -> motorstopperservo.setPosition(0)),

                // Stop shooter
                instant(() -> shooter.setPower(-0.3)),
                instant(() -> backShooter.setPower(0))
        );
    }


    private Command flower() {
        return sequential(
                // Keep servo closed while approaching
                instant(() -> rightServoPos = 0.5),

                // Drive to the flower
                follow(follower, flower1()),

                // Open intake servo
                instant(() -> rightServoPos = 0.89),
                waitMs(300),

                // START INTAKE BEFORE MOVING INTO THE FLOWER
                instant(() -> intake.setPower(-0.9)),

                // Move into the flower while intake is running
                follow(follower, flower2()),

                waitMs(100),

                instant(() -> rightServoPos = 0.9),
                waitMs(100),
                instant(() -> rightServoPos = 0.85),

                // Continue collecting
                waitMs(1000),
                instant(() -> rightServoPos = 0.87),

                // Stop intake
                instant(() -> intake.setPower(0)),

                waitMs(1000),

                // Close intake slightly to keep balls in
                instant(() -> rightServoPos = 0.8),

                // Return from flower
                follow(follower, flowerReturnToFlower1()),

                // Close intake servo
                instant(() -> rightServoPos = 0.5),

                // Return to checking position
                follow(follower, flowerReturnToCheck())
        );
    }

}
