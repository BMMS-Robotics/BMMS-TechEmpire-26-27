/* Copyright (c) 2023 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this list
 * of conditions and the following disclaimer in the documentation and/or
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

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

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
 * Use Android Studio to Copy this Class, and Paste it into the TeamCode/src/main/java/org/firstinspires.ftc/teamcode folder.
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
    private static final double LAUNCH_DURATION_SECONDS = 5.0;

    // Tune these durations on your robot for 2 ft left strafe and 5 ft forward drive
    private static final double FALLBACK_STRAFE_POWER = 0.5;
    private static final double FALLBACK_DRIVE_POWER = 0.5;
    private static final double SECONDS_LEFT_2FT = 1.0;
    private static final double SECONDS_FORWARD_5FT = 2.0;

    private static final double BEARING_TOLERANCE_DEG = 3.0;
    private static final double YAW_TOLERANCE_DEG = 4.0;
    private static final double RANGE_TOLERANCE_IN = 3.0;

    // --- Hardware & Vision ---
    private final HardwareClass robot = new HardwareClass();
    private final String DESIRED_CLUSTER_NAME = null; // The cluster name you want to approach, or set null for ANY cluster.

    private boolean clusterFound = false;
    private String targetName = "none";
    private double targetRange = 0;
    private double targetBearing = 0;
    private double targetYaw = 0;

    private final ElapsedTime autoTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot.init(hardwareMap, telemetry, this);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addData("Status", "Initialized");
        telemetry.addData(">", "Press START for 30s Autonomous");
        telemetry.update();
        waitForStart();
        autoTimer.reset();

        // Phase 1: Wait until a cluster tag is seen, or 5 seconds remain (25.0s elapsed)
        while (opModeIsActive() && !clusterFound && autoTimer.seconds() < FALLBACK_START_SECOND) {
            updateClusterDetection();
            robot.moveRobot(0, 0, 0);

            telemetry.addData("Phase", "Waiting for Cluster Tag");
            telemetry.addData("Elapsed / Time Left", "%.1fs / %.1fs",
                    autoTimer.seconds(), Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
            telemetry.update();
            sleep(10);
        }

        if (opModeIsActive() && clusterFound) {
            // Phase 2: Aim toward the cluster tag while spinning up pollen shooter
            robot.setPollenShooterVelocity(HardwareClass.TARGET_TPS);

            while (opModeIsActive() && autoTimer.seconds() < AUTO_TOTAL_SECONDS) {
                updateClusterDetection();

                if (!clusterFound) {
                    robot.moveRobot(0, 0, 0);
                    telemetry.addData("Phase", "Cluster Lost - Holding");
                    telemetry.addData("Time Left", "%.1fs", Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
                    telemetry.update();
                    sleep(10);
                    continue;
                }

                double rangeError = targetRange - HardwareClass.DESIRED_DISTANCE;
                double headingError = targetBearing;
                double yawError = targetYaw;

                double drive = Range.clip(rangeError * HardwareClass.SPEED_GAIN, -HardwareClass.MAX_AUTO_SPEED, HardwareClass.MAX_AUTO_SPEED);
                double turn = Range.clip(headingError * HardwareClass.TURN_GAIN, -HardwareClass.MAX_AUTO_TURN, HardwareClass.MAX_AUTO_TURN);
                double strafe = Range.clip(-yawError * HardwareClass.STRAFE_GAIN, -HardwareClass.MAX_AUTO_STRAFE, HardwareClass.MAX_AUTO_STRAFE);

                boolean aligned = Math.abs(headingError) <= BEARING_TOLERANCE_DEG
                        && Math.abs(yawError) <= YAW_TOLERANCE_DEG
                        && Math.abs(rangeError) <= RANGE_TOLERANCE_IN;

                telemetry.addData("Phase", aligned ? "Aimed - Launching Pollen" : "Aiming at Cluster");
                telemetry.addData("Cluster", "%s (Range %.1fin, Bearing %.1f deg)",
                        targetName, targetRange, targetBearing);
                telemetry.addData("Time Left", "%.1fs", Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
                telemetry.update();

                if (aligned) {
                    robot.moveRobot(0, 0, 0);
                    launchPollenForDuration(LAUNCH_DURATION_SECONDS);
                    break;
                } else {
                    robot.moveRobot(drive, strafe, turn);
                }

                sleep(10);
            }
        } else if (opModeIsActive()) {
            // Phase 3: Fallback at 5 seconds left -> strafe left 2 ft, then drive forward 5 ft
            driveForDuration(0.0, FALLBACK_STRAFE_POWER, 0.0, SECONDS_LEFT_2FT, "Fallback Left 2ft");
            driveForDuration(FALLBACK_DRIVE_POWER, 0.0, 0.0, SECONDS_FORWARD_5FT, "Fallback Forward 5ft");
        }

        robot.stopAllActuators();
        telemetry.addData("Phase", "Autonomous Complete");
        telemetry.update();
    }

    private void launchPollenForDuration(double durationSeconds) {
        robot.setPollenShooterVelocity(HardwareClass.TARGET_TPS);
        boolean gateOpened = false;

        ElapsedTime launchTimer = new ElapsedTime();
        while (opModeIsActive()
                && launchTimer.seconds() < durationSeconds
                && autoTimer.seconds() < AUTO_TOTAL_SECONDS) {
            double currentVelocity = robot.getPollenShooterAbsVelocity();
            if (!gateOpened && robot.isPollenShooterAtTargetVelocity()) {
                robot.setPollenGatePosition(HardwareClass.GATE_OPEN_POSITION); // Open gate once target velocity is reached
                gateOpened = true;
            }

            telemetry.addData("Phase", gateOpened ? "Launching Pollen" : "Spinning Up Shooter");
            telemetry.addData("Velocity / Target", "%.0f / %d tps", currentVelocity, HardwareClass.TARGET_TPS);
            telemetry.addData("Launch Elapsed", "%.1f / %.1fs", launchTimer.seconds(), durationSeconds);
            telemetry.addData("Time Left", "%.1fs", Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
            telemetry.update();
            sleep(20);
        }

        robot.setPollenGatePosition(HardwareClass.GATE_CLOSED_POSITION);
        robot.setPollenShooterVelocity(0);
    }

    private void driveForDuration(double x, double y, double yaw, double durationSeconds, String label) {
        ElapsedTime moveTimer = new ElapsedTime();
        while (opModeIsActive()
                && moveTimer.seconds() < durationSeconds
                && autoTimer.seconds() < AUTO_TOTAL_SECONDS) {
            robot.moveRobot(x, y, yaw);
            telemetry.addData("Phase", label);
            telemetry.addData("Time Left", "%.1fs", Math.max(0.0, AUTO_TOTAL_SECONDS - autoTimer.seconds()));
            telemetry.update();
            sleep(10);
        }
        robot.moveRobot(0, 0, 0);
    }

    private void updateClusterDetection() {
        clusterFound = false;

        // Step through the list of detected tags and look for a matching tag
        List<AprilTagDetection> currentDetections = robot.getAprilTagDetections();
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
}