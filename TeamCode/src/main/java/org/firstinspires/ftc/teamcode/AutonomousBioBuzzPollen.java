/* Copyright (c) 2023 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/*
 * This OpMode illustrates using a camera to locate and drive towards a specific AprilTag or AprilTag Cluster
 * A "Cluster" is a group of Apriltags that share a common origin, and are identified by name.
 * The code assumes a Holonomic (Mecanum or X Drive) Robot.
 *
 * For an introduction to AprilTags, see the ftc-docs link below:
 * https://ftc-docs.firstinspires.org/en/latest/apriltag/vision_portal/apriltag_intro/apriltag-intro.html
 *
 * When an AprilTag/Cluster in the TagLibrary is detected, the SDK provides location and orientation of the target, relative to the camera.
 * This information is provided in the "ftcPose" member of the returned "detection", and is explained in the ftc-docs page linked below.
 * https://ftc-docs.firstinspires.org/apriltag-detection-values
 *
 * For a single tag, the "Drive Target" is the center of the Tag.  For a cluster of tags, the "Drive Target" will be the
 * (0,0,0) ORIGIN of the cluster, which may have been positioned somewhere other than the center of the cluster in order
 * to help to locate a game objective.
 *
 * The driving goal is to rotate to keep the Target centered in the camera, while strafing to be directly in front of the target,
 *  and driving towards the target to achieve the desired distance.
 * To reduce any motion blur (which will interrupt the detection process) the Camera exposure is reduced to a very low value (5mS)
 * You can determine the best Exposure and Gain values by using the ConceptAprilTagOptimizeExposure OpMode in this Samples folder.
 *
 * The code assumes a Robot Configuration with motors named: front_left_drive and front_right_drive, back_left_drive and back_right_drive.
 * The motor directions must be set so a positive power goes forward on all wheels.
 * This sample assumes that the current game AprilTag Library (usually for the current season) is being loaded by default,
 * so you should choose to approach a valid tag ID.
 *
 * Under manual control, the left stick will move forward/back & left/right.  The right stick will rotate the robot.
 * Manually drive the robot until it displays Target data on the Driver Station.
 *
 * Press and hold the *Left Bumper* to enable the automatic "Drive to target" mode.
 * Release the Left Bumper to return to manual driving mode.
 *
 * Under "Drive To Target" mode, the robot has three goals:
 * 1) Turn the robot to always keep the Target centered on the camera frame. (Use the Target Bearing to turn the robot.)
 * 2) Strafe the robot towards the centerline of the Target, so it approaches directly in front  of the tag.  (Use the Target Yaw to strafe the robot)
 * 3) Drive towards the Target to get to the desired distance.  (Use TargetRange to drive the robot forward/backward)
 *
 * Use DESIRED_DISTANCE to set how close you want the robot to get to the target.
 * Speed and Turn sensitivity can be adjusted using the SPEED_GAIN, STRAFE_GAIN and TURN_GAIN constants.
 *
 * Use Android Studio to Copy this Class, and Paste it into the TeamCode/src/main/java/org/firstinspires/ftc/teamcode folder.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list.
 *
 */

@Autonomous(name = "BioBuzz Cluster Pollen Auto", group = "BioBuzz")
//@Disabled
public class AutonomousBioBuzzPollen extends LinearOpMode {
    // Adjust these numbers to suit your robot.

    //  Set the GAIN constants to control the relationship between the measured position error, and how much power is
    //  applied to the drive motors to correct the error.
    //  Drive = Error * Gain    Make these values smaller for smoother control, or larger for a more aggressive response.

    // --- Autonomous Timing & Fallback Constants ---
    private static final double AUTO_TOTAL_SECONDS = 30.0;
    private static final double FALLBACK_START_SECOND = AUTO_TOTAL_SECONDS - 5.0; // 25.0s elapsed -> 5s left
    private static final double LAUNCH_DURATION_SECONDS = 10.0;

    // Tune these durations on your robot for 2 ft left strafe and 5 ft forward drive
    private static final double FALLBACK_STRAFE_POWER = 0.5;
    private static final double FALLBACK_DRIVE_POWER = 0.5;
    private static final double SECONDS_LEFT_2FT = 1.0;
    private static final double SECONDS_FORWARD_5FT = 2.0;

    // --- Aiming & Drive Gains ---
    private static final double SPEED_GAIN = 0.02;   //  Forward Speed Control "Gain". e.g. Ramp up to 50% power at a 25-inch error.   (0.50 / 25.0)
    private static final double DESIRED_DISTANCE = 30.0; //  this is how close the camera should get to the target (inches)
    private static final double STRAFE_GAIN = 0.015;   //  Strafe Speed Control "Gain".  e.g. Ramp up to 37% power at a 25 degree Yaw error.   (0.375 / 25.0)
    private static final double TURN_GAIN = 0.01;   //  Turn Control "Gain".  e.g. Ramp up to 25% power at a 25 degree error. (0.25 / 25.0)

    private static final double MAX_AUTO_SPEED = 0.5;    //  Clip the approach speed to this max value (adjust for your robot)
    private static final double MAX_AUTO_STRAFE = 0.5;    //  Clip the strafing speed to this max value (adjust for your robot)
    private static final double MAX_AUTO_TURN = 0.3;    //  Clip the turn speed to this max value (adjust for your robot)

    private static final double BEARING_TOLERANCE_DEG = 3.0;
    private static final double YAW_TOLERANCE_DEG = 4.0;
    private static final double RANGE_TOLERANCE_IN = 3.0;

    // --- Hardware & Vision ---
    private DcMotor frontLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor nectarShooterSwag = null;
    private DcMotorEx pollenShooterSwag = null;
    private DcMotor intakebob = null;
    private DcMotor windowWasher = null;
    private Servo pollenGate = null;

    private final boolean USE_WEBCAM = true;  // Set true to use a webcam, or false for a phone camera
    private final String DESIRED_CLUSTER_NAME = null; // The cluster name you want to approach, or set null for ANY cluster.

    private VisionPortal visionPortal;               // Used to manage the video source.
    private AprilTagProcessor aprilTag;              // Used for managing the AprilTag detection process.

    private boolean clusterFound = false;
    private String targetName = "none";
    private double targetRange = 0.0;
    private double targetBearing = 0.0;
    private double targetYaw = 0.0;

    private final int targetRPM = 3000;
    private final int targetTPS = (targetRPM * 28) / 60;

    private final ElapsedTime autoTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // Initialize the Apriltag Detection process
        initAprilTag();

        // Initialize the hardware variables. Note that the strings used here as parameters
        // to 'get' must match the names assigned during the robot configuration.
        // step (using the FTC Robot Controller app on the phone).
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");

        // To drive forward, most robots need the motor on one side to be reversed, because the axles point in opposite directions.
        // When run, this OpMode should start both motors driving forward. So adjust these two lines based on your first test drive.
        // Note: The settings here assume direct drive on left and right wheels.  Gear Reduction or 90 Deg drives may require direction flips
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        nectarShooterSwag = hardwareMap.get(DcMotor.class, "nectar_shooter_swag");
        pollenShooterSwag = (DcMotorEx) hardwareMap.get(DcMotor.class, "pollen_shooter_swag");
        intakebob = hardwareMap.get(DcMotor.class, "intakebob");
        windowWasher = hardwareMap.get(DcMotor.class, "window_washer");
        pollenGate = hardwareMap.get(Servo.class, "pollen_gate");

        pollenShooterSwag.setDirection(DcMotorEx.Direction.REVERSE);

        pollenGate.setPosition(0.0); // Closed
        PIDFCoefficients pidf = new PIDFCoefficients(1.3, 0, 0, 13.0);
        pollenShooterSwag.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        if (USE_WEBCAM) {
            setManualExposure(6, 250);  // Use low exposure time to reduce motion blur
        }

        telemetry.addData("Status", "Initialized");
        telemetry.addData(">", "Press START for 30s Autonomous");
        telemetry.update();
        waitForStart();
        autoTimer.reset();

        // Phase 1: Wait until a cluster tag is seen, or 5 seconds remain (25.0s elapsed)
        while (opModeIsActive() && !clusterFound && autoTimer.seconds() < FALLBACK_START_SECOND) {
            updateClusterDetection();
            moveRobot(0, 0, 0);

            telemetry.addData("Phase", "Waiting for Cluster Tag");
            telemetry.addData("Elapsed / Time Left", "%.1fs / %.1fs",
                    autoTimer.seconds(), Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
            telemetry.update();
            sleep(10);
        }

        if (opModeIsActive() && clusterFound) {
            // Phase 2: Aim toward the cluster tag while spinning up pollen shooter
            pollenShooterSwag.setVelocity(targetTPS);

            while (opModeIsActive() && autoTimer.seconds() < AUTO_TOTAL_SECONDS) {
                updateClusterDetection();

                if (!clusterFound) {
                    moveRobot(0, 0, 0);
                    telemetry.addData("Phase", "Cluster Lost - Holding");
                    telemetry.addData("Time Left", "%.1fs", Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
                    telemetry.update();
                    sleep(10);
                    continue;
                }

                double rangeError = targetRange - DESIRED_DISTANCE;
                double headingError = targetBearing;
                double yawError = targetYaw;

                double drive = Range.clip(rangeError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
                double turn = Range.clip(headingError * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);
                double strafe = Range.clip(-yawError * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);

                boolean aligned = Math.abs(headingError) <= BEARING_TOLERANCE_DEG
                        && Math.abs(yawError) <= YAW_TOLERANCE_DEG
                        && Math.abs(rangeError) <= RANGE_TOLERANCE_IN;

                telemetry.addData("Phase", aligned ? "Aimed - Launching Pollen" : "Aiming at Cluster");
                telemetry.addData("Cluster", "%s (Range %.1fin, Bearing %.1f deg)",
                        targetName, targetRange, targetBearing);
                telemetry.addData("Time Left", "%.1fs", Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
                telemetry.update();

                if (aligned) {
                    moveRobot(0, 0, 0);
                    launchPollenForDuration(LAUNCH_DURATION_SECONDS);
                    break;
                } else {
                    moveRobot(drive, strafe, turn);
                }

                sleep(10);
            }
        } else if (opModeIsActive()) {
            // Phase 3: Fallback at 5 seconds left -> strafe left 2 ft, then drive forward 5 ft
            driveForDuration(0.0, FALLBACK_STRAFE_POWER, 0.0, SECONDS_LEFT_2FT, "Fallback Left 2ft");
            driveForDuration(FALLBACK_DRIVE_POWER, 0.0, 0.0, SECONDS_FORWARD_5FT, "Fallback Forward 5ft");
        }

        stopAllActuators();
        telemetry.addData("Phase", "Autonomous Complete");
        telemetry.update();
    }

    private void launchPollenForDuration(double durationSeconds) {
        pollenShooterSwag.setVelocity(targetTPS);
        pollenGate.setPosition(0.6); // Open gate from TeleOp

        ElapsedTime launchTimer = new ElapsedTime();
        while (opModeIsActive()
                && launchTimer.seconds() < durationSeconds
                && autoTimer.seconds() < AUTO_TOTAL_SECONDS) {
            telemetry.addData("Phase", "Launching Pollen");
            telemetry.addData("Launch Elapsed", "%.1f / %.1fs", launchTimer.seconds(), durationSeconds);
            telemetry.addData("Time Left", "%.1fs", Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
            telemetry.update();
            sleep(20);
        }

        pollenGate.setPosition(0.0);
        pollenShooterSwag.setVelocity(0);
    }

    private void driveForDuration(double x, double y, double yaw, double durationSeconds, String label) {
        ElapsedTime moveTimer = new ElapsedTime();
        while (opModeIsActive()
                && moveTimer.seconds() < durationSeconds
                && autoTimer.seconds() < AUTO_TOTAL_SECONDS) {
            moveRobot(x, y, yaw);
            telemetry.addData("Phase", label);
            telemetry.addData("Time Left", "%.1fs", Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
            telemetry.update();
            sleep(10);
        }
        moveRobot(0, 0, 0);
    }

    private void stopAllActuators() {
        moveRobot(0, 0, 0);
        pollenGate.setPosition(0.0);
        pollenShooterSwag.setVelocity(0);
        nectarShooterSwag.setPower(0);
        intakebob.setPower(0);
        windowWasher.setPower(0);
    }

    private void updateClusterDetection() {
        clusterFound = false;

        // Step through the list of detected tags and look for a matching tag
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        for (AprilTagDetection detection : currentDetections) {

            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;

                if (DESIRED_CLUSTER_NAME == null || clusterDet.metadata.shortName.equals(DESIRED_CLUSTER_NAME)) {
                    // Yes, we want to use this tag.
                    targetName = clusterDet.metadata.shortName;
                    targetRange = clusterDet.ftcPose.range;
                    targetBearing = clusterDet.ftcPose.bearing;
                    targetYaw = clusterDet.ftcPose.yaw;
                    clusterFound = true;
                    break;  // don't look any further.
                }
            }
        }
    }

    public void moveRobot(double x, double y, double yaw) {
        // Calculate wheel powers.
        double frontLeftPower = x - y - yaw;
        double frontRightPower = x + y + yaw;
        double backLeftPower = x + y - yaw;
        double backRightPower = x - y + yaw;

        // Normalize wheel powers to be less than 1.0
        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        // Send powers to the wheels.
        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);
    }

    /**
     * Initialize the AprilTag processor.
     */
    private void initAprilTag() {
        // Create the AprilTag processor by using a builder.
        aprilTag = new AprilTagProcessor.Builder().build();
        // Adjust Image Decimation to trade-off detection-range for detection-rate.
        // e.g. Some typical detection data using a Logitech C920 WebCam
        // Decimation = 1 ..  Detect 2" Tag from 10 feet away at 10 Frames per second
        // Decimation = 2 ..  Detect 2" Tag from 6  feet away at 22 Frames per second
        // Decimation = 3 ..  Detect 2" Tag from 4  feet away at 30 Frames Per Second
        // Decimation = 3 ..  Detect 5" Tag from 10 feet away at 30 Frames Per Second
        // Note: Decimation can be changed on-the-fly to adapt during a match.
        aprilTag.setDecimation(3);

        // Create the vision portal by using a builder.
        if (USE_WEBCAM) {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(aprilTag)
                    .build();
        } else {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(BuiltinCameraDirection.BACK)
                    .addProcessor(aprilTag)
                    .build();
        }
    }

    /*
    Manually set the camera gain and exposure.
    This can only be called AFTER calling initAprilTag(), and only works for Webcams;
    */
    private void setManualExposure(int exposureMS, int gain) {
        // Wait for the camera to be open, then use the controls

        if (visionPortal == null) {
            return;
        }

        // Make sure camera is streaming before we try to set the exposure controls
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Camera", "Waiting");
            telemetry.update();
            while (!isStopRequested() && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)) {
                sleep(20);
            }
            telemetry.addData("Camera", "Ready");
            telemetry.update();
        }

        // Set camera controls unless we are stopping.
        if (!isStopRequested())
        {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
                sleep(50);
            }
            exposureControl.setExposure((long) exposureMS, TimeUnit.MILLISECONDS);
            sleep(20);
            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            gainControl.setGain(gain);
            sleep(20);
        }
    }
}