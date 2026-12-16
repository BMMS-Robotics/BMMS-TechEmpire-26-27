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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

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
 * Under manual control, the right stick will move forward/back & left/right.  The left stick will rotate the robot.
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

@TeleOp(name="Omni Drive To AprilTag", group = "Concept")
//@Disabled
public class RobotAutoDriveToAprilTagOmni extends LinearOpMode
{
    private final HardwareClass robot = new HardwareClass();

    private final int DESIRED_TAG_ID = -1;    // The tag you want to approach, or set to -1 for ANY tag.
    private final String DESIRED_CLUSTER_NAME = null; // The cluster name you want to approach, or set null for ANY cluster.

    private boolean targetFound  = false;    // Set to true when an AprilTag/Cluster target is detected
    private String targetName    = "none";
    private int    targetID      = 0;
    private double targetRange   = 0;
    private double targetBearing = 0;
    private double targetYaw     = 0;

    boolean gateManualOverride = false;
    boolean gateAutoOpenedThisSpin = false;
    boolean windowWasherManualOverride = false;

    //    double servoPosition = 0.0;
    @Override public void runOpMode()
    {
        double  drive           = 0;        // Desired forward power/speed (-1 to +1)
        double  strafe          = 0;        // Desired strafe power/speed (-1 to +1)
        double  turn            = 0;        // Desired turning power/speed (-1 to +1)

        boolean pollenShooterRunning = false;
        boolean autoTriggeredThisSpin = false;
        boolean rightBumperEjectActive = false;
        boolean prevLeftBumper2 = false;
        boolean prevRightBumper2 = false;
        boolean launcherOn = false;
        boolean pressedLastIteration = false;

        // Initialize the hardware variables. Note that the strings used here as parameters
        // to 'get' must match the names assigned during the robot configuration.
        // step (using the FTC Robot Controller app on the phone).
        robot.init(hardwareMap, telemetry, this);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        // Wait for driver to press start
        telemetry.addData("Camera preview on/off", "3 dots, Camera Stream");
        telemetry.addData(">", "Touch START to start OpMode");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            targetFound = false;
            //robot.setPollenShooterVelocity(HardwareClass.TARGET_TPS);
            // Step through the list of detected tags and look for a matching tag
            List<AprilTagDetection> currentDetections = robot.getAprilTagDetections();
            for (AprilTagDetection detection : currentDetections) {

                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection singleDetection = (AprilTagSingleDetection) detection;

                    // Look to see if we have size info on this tag.
                    if (singleDetection.metadata != null) {
                        //  Check to see if we want to track towards this tag.
                        if ((DESIRED_TAG_ID < 0) || (singleDetection.id == DESIRED_TAG_ID)) {
                            // Yes, we want to use this tag.
                            targetName = singleDetection.metadata.name;
                            targetID = singleDetection.id;
                            targetRange = singleDetection.ftcPose.range;
                            targetBearing = singleDetection.ftcPose.bearing;
                            targetYaw = singleDetection.ftcPose.yaw;
                            targetFound = true;
                            break;  // don't look any further.
                        } else {
                            // This tag is in the library, but we do not want to track it right now.
                            telemetry.addData("Skipping", "Tag ID %d is not desired", singleDetection.id);
                        }
                    } else {
                        // This tag is NOT in the library, so we don't have enough information to track to it.
                        telemetry.addData("Unknown", "Tag ID %d is not in TagLibrary", singleDetection.id);
                    }
                } else {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;

                    if (DESIRED_CLUSTER_NAME == null || clusterDet.metadata.shortName.equals(DESIRED_CLUSTER_NAME)) {
                        // Yes, we want to use this tag.
                        targetName = clusterDet.metadata.shortName;
                        targetID = -1;
                        targetRange = clusterDet.ftcPose.range;
                        targetBearing = clusterDet.ftcPose.bearing;
                        targetYaw = clusterDet.ftcPose.yaw;
                        targetFound = true;
                        break;  // don't look any further.
                    }
                }
            }

            //double n = 0.55;
            telemetry.addData("Position", robot.getPollenGatePosition());

            int[] encPos = robot.getDriveEncoderPositions();
            double[] wheelVel = robot.getDriveWheelVelocitiesTps();
            telemetry.addData("Enc Pos (FL, FR, BL, BR)", "%d, %d, %d, %d",
                    encPos[0], encPos[1], encPos[2], encPos[3]);
            telemetry.addData("Wheel Speed TPS (FL, FR, BL, BR)", "%.1f, %.1f, %.1f, %.1f, %.1f",
                    wheelVel[0], wheelVel[1], wheelVel[2], wheelVel[3], wheelVel[4]);
            telemetry.addData("Shooter Velocity (TPS)", "%.1f",
                    robot.getPollenShooterVelocity());
            telemetry.addData("Pollen Gate Position",robot.getPollenGatePosition());
            telemetry.addData("Shooter Velocity (RPM)",robot.getPollenShooterRpm());
/*
            // Toggle nectar shooter on press
            if (gamepad2.right_bumper && !prevRightBumper2) {
                nectarShooterSwag.setPower(nectarShooterSwag.getPower() == 0 ? n : 0);
            }
            prevRightBumper2 = gamepad2.right_bumper;
            */

            // Reverse eject while right bumper is held; restore shooter state when released
            if (gamepad2.right_bumper) {
                robot.setPollenShooterVelocity(-HardwareClass.TARGET_TPS);
                rightBumperEjectActive = true;
            } else if (rightBumperEjectActive) {
                rightBumperEjectActive = false;
                robot.setPollenShooterVelocity(pollenShooterRunning ? HardwareClass.TARGET_TPS : 0);
            }
/*
            //Toggle pollen shooter velocity on press
            if (gamepad2.left_bumper && !prevLeftBumper2) {
                if (!pollenShooterRunning) {
                    pollenShooterRunning = true;
                    autoTriggeredThisSpin = false;
                    gateAutoOpenedThisSpin = false;
                    gateManualOverride = false;
                    if (!rightBumperEjectActive) {
                        robot.setPollenShooterVelocity(HardwareClass.TARGET_TPS);
                    }
                } else {
                    pollenShooterRunning = false;
                    autoTriggeredThisSpin = false;
                    gateAutoOpenedThisSpin = false;
                    gateManualOverride = false;
                    if (!rightBumperEjectActive) {
                        robot.setPollenShooterVelocity(0);
                    }
                }
            }
            prevLeftBumper2 = gamepad2.left_bumper;
*/

            boolean pressed = gamepad2.left_bumper;
            if (pressed && !pressedLastIteration) {
                launcherOn = !launcherOn;
                robot.setPollenShooterVelocity(launcherOn ? HardwareClass.TARGET_TPS : 0);
            }
            pressedLastIteration = pressed;


            boolean atTargetSpeed = robot.isPollenShooterAtTargetVelocity();

            // Automatic open once when reaching target velocity
            if (pollenShooterRunning && !rightBumperEjectActive && !autoTriggeredThisSpin && atTargetSpeed) {
                autoTriggeredThisSpin = true;
                gateAutoOpenedThisSpin = true;
                gateManualOverride = false;
                robot.setPollenGatePosition(HardwareClass.GATE_OPEN_POSITION); // Open gate
                windowWasherManualOverride = false;
            }

            // Automatic close if velocity drops below threshold after having reached target speed
            if (pollenShooterRunning && !rightBumperEjectActive && gateAutoOpenedThisSpin && !atTargetSpeed && !gateManualOverride) {
                robot.setPollenGatePosition(HardwareClass.GATE_CLOSED_POSITION); // Close gate
                gateAutoOpenedThisSpin = false;
            }

            // Reset spin tracking when shooter is turned off
            if (!pollenShooterRunning) {
                autoTriggeredThisSpin = false;
                gateAutoOpenedThisSpin = false;
                gateManualOverride = false;
            }

            // Manual gate controls take explicit override
            if (gamepad2.a) {
                gateManualOverride = true;
                robot.setPollenGatePosition(HardwareClass.GATE_CLOSED_POSITION);
                telemetry.addData("Position", "Closed (0.6)");
            } else if (gamepad2.y) {
                gateManualOverride = true;
                robot.setPollenGatePosition(HardwareClass.GATE_OPEN_POSITION);
                telemetry.addData("Position", "Open (0.0)");
            }

            // Manual or trigger controls take explicit ownership of windowWasher and intakebob
            double desiredWindowWasherPower;
            if (gamepad2.right_trigger > 0.1) {
                windowWasherManualOverride = true;
                robot.setIntakePower(-0.70);
                desiredWindowWasherPower = -0.5;
            } else if (gamepad2.left_trigger > 0.1) {
                windowWasherManualOverride = true;
                robot.setIntakePower(0.70);
                desiredWindowWasherPower = 0.5;
            } else if (gamepad2.dpad_down) {
                windowWasherManualOverride = true;
                if (!gamepad2.dpad_left && !gamepad2.dpad_right) {
                    robot.setIntakePower(0);
                }
                desiredWindowWasherPower = -0.5;
            } else if (gamepad2.dpad_up) {
                windowWasherManualOverride = true;
                if (!gamepad2.dpad_left && !gamepad2.dpad_right) {
                    robot.setIntakePower(0);
                }
                desiredWindowWasherPower = 0.5;
            } else {
                // Intake manual control when triggers are not held
                if (gamepad2.dpad_left) {
                    robot.setIntakePower(-0.70);
                } else if (gamepad2.dpad_right) {
                    robot.setIntakePower(0.70);
                } else {
                    robot.setIntakePower(0);
                }

                if (windowWasherManualOverride) {
                    // Release manual override once D-pad/triggers are released
                    windowWasherManualOverride = false;
                    desiredWindowWasherPower = 0.0;
                } else if (autoTriggeredThisSpin && pollenShooterRunning && !rightBumperEjectActive) {
                    desiredWindowWasherPower = HardwareClass.WINDOW_WASHER_AUTO_POWER;
                } else {
                    desiredWindowWasherPower = 0.0;
                }
            }

            robot.setWindowWasherPower(desiredWindowWasherPower);

            // Tell the driver what we see, and what to do.
            if (targetFound) {
                telemetry.addData("\n>", "HOLD Left-Bumper to Drive to Target\n");
                telemetry.addData("Found", "ID %d (%s)", targetID, targetName);
                telemetry.addData("Range", "%5.1f inches", targetRange);
                telemetry.addData("Bearing", "%3.0f degrees", targetBearing);
                telemetry.addData("Yaw", "%3.0f degrees", targetYaw);
            } else {
                telemetry.addData("\n>", "Drive using joysticks to find valid target\n");
            }

            // If Left Bumper is being pressed, AND we have found the desired target, Drive to target Automatically .
            if (gamepad1.left_bumper && targetFound) {

                // Determine heading, range and Yaw (tag image rotation) error so we can use them to control the robot automatically.
                double  rangeError      = targetRange - HardwareClass.DESIRED_DISTANCE;
                double  headingError    = targetBearing;
                double  yawError        = targetYaw;

                // Use the speed and turn "gains" to calculate how we want the robot to move.
                drive  = Range.clip(rangeError * HardwareClass.SPEED_GAIN, -HardwareClass.MAX_AUTO_SPEED, HardwareClass.MAX_AUTO_SPEED);
                turn   = Range.clip(headingError * HardwareClass.TURN_GAIN, -HardwareClass.MAX_AUTO_TURN, HardwareClass.MAX_AUTO_TURN);
                strafe = Range.clip(-yawError * HardwareClass.STRAFE_GAIN, -HardwareClass.MAX_AUTO_STRAFE, HardwareClass.MAX_AUTO_STRAFE);

                telemetry.addData("Auto", "Drive %5.2f, Strafe %5.2f, Turn %5.2f ", drive, strafe, turn);
            } else {
                // drive using manual POV Joystick mode.  Slow things down to make the robot more controllable.
                drive  = -gamepad1.right_stick_y / 1.45 ;  // Reduce drive rate to 70%.
                strafe = -gamepad1.right_stick_x / 1.45 ;  // Reduce strafe rate to 70%.
                turn   = -gamepad1.left_stick_x  / 1.45;  // Reduce turn rate to 70%.
                telemetry.addData("Manual","Drive %5.2f, Strafe %5.2f, Turn %5.2f ", drive, strafe, turn);
            }
            telemetry.update();

            // Apply desired axes motions to the drivetrain.
            robot.moveRobot(drive, strafe, turn);
            sleep(10);
        }
    }
}