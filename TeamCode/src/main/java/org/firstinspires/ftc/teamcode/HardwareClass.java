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

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.*;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Collections;
import java.util.List;
import java.util.concurrent.TimeUnit;

/*
 * Shared hardware and vision configuration class for FTC OpModes.
 * Abstracts motor, servo, and AprilTag camera objects as private fields so OpModes
 * interact through helper methods and shared constants.
 */
@Config
public class HardwareClass {
    // Adjust these numbers to suit your robot.

    //  Set the GAIN constants to control the relationship between the measured position error, and how much power is
    //  applied to the drive motors to correct the error.
    //  Drive = Error * Gain    Make these values smaller for smoother control, or larger for a more aggressive response.
    public static double SPEED_GAIN = 0.02;   //  Forward Speed Control "Gain". e.g. Ramp up to 50% power at a 25-inch error.   (0.50 / 25.0)
    public static double DESIRED_DISTANCE = 64.8; //  this is how close the camera should get to the target (inches)
    public static double STRAFE_GAIN = 0.015;   //  Strafe Speed Control "Gain".  e.g. Ramp up to 37% power at a 25 degree Yaw error.   (0.375 / 25.0)
    public static double TURN_GAIN = 0.01;   //  Turn Control "Gain".  e.g. Ramp up to 25% power at a 25 degree error. (0.25 / 25.0)

    public static double MAX_AUTO_SPEED = 0.5;    //  Clip the approach speed to this max value (adjust for your robot)
    public static double MAX_AUTO_STRAFE = 0.5;    //  Clip the strafing speed to this max value (adjust for your robot)
    public static double MAX_AUTO_TURN = 0.3;    //  Clip the turn speed to this max value (adjust for your robot)

    public static int TARGET_RPM = 2300;  // Adjust launcher speed.
    public static int TARGET_TPS = (TARGET_RPM * 28) / 60;
    public static double VELOCITY_TOLERANCE = 50.0; // Adjust ticks/sec tolerance as needed
    public static double WINDOW_WASHER_AUTO_POWER = 0.5;
    public static double GATE_OPEN_POSITION = 0.0;
    public static double GATE_CLOSED_POSITION = 0.6;

    public static boolean USE_WEBCAM = true;  // Set true to use a webcam, or false for a phone camera
    public static int CAMERA_EXPOSURE_MS = 6;
    public static int CAMERA_GAIN = 250;
    public static int APRILTAG_DECIMATION = 3;

    private DcMotorEx frontLeftDrive = null;  //  Used to control the left front drive wheel
    private DcMotorEx frontRightDrive = null; //  Used to control the right front drive wheel
    private DcMotorEx backLeftDrive = null;   //  Used to control the left back drive wheel
    private DcMotorEx backRightDrive = null;  //  Used to control the right back drive wheel

    // private DcMotor nectarShooterSwag;
    private DcMotorEx pollenShooterSwag;
    private DcMotor intakebob;
    private DcMotor windowWasher;
    private Servo pollenGate;

    private VisionPortal visionPortal;               // Used to manage the video source.
    private AprilTagProcessor aprilTag;              // Used for managing the AprilTag detection process.

    public void init(HardwareMap hardwareMap, Telemetry telemetry, LinearOpMode opMode) {
        // Initialize the Apriltag Detection process
        initAprilTag(hardwareMap);

        // Initialize the hardware variables. Note that the strings used here as parameters
        // to 'get' must match the names assigned during the robot configuration.
        // step (using the FTC Robot Controller app on the phone).
        frontLeftDrive = (DcMotorEx) hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = (DcMotorEx) hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = (DcMotorEx) hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = (DcMotorEx) hardwareMap.get(DcMotor.class, "back_right_drive");

        // To drive forward, most robots need the motor on one side to be reversed, because the axles point in opposite directions.
        // When run, this OpMode should start both motors driving forward. So adjust these two lines based on your first test drive.
        // Note: The settings here assume direct drive on left and right wheels.  Gear Reduction or 90 Deg drives may require direction flips
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // nectarShooterSwag = hardwareMap.get(DcMotor.class, "nectar_shooter_swag");
        pollenShooterSwag = (DcMotorEx) hardwareMap.get(DcMotor.class, "pollen_shooter_swag");
        intakebob = hardwareMap.get(DcMotor.class, "intakebob");
        windowWasher = hardwareMap.get(DcMotor.class, "window_washer");
        pollenGate = hardwareMap.get(Servo.class, "pollen_gate");

        pollenShooterSwag.setDirection(DcMotorEx.Direction.REVERSE);
        pollenShooterSwag.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pollenGate.setPosition(GATE_CLOSED_POSITION); // Closed
        PIDFCoefficients pidf = new PIDFCoefficients(2.0, 0.2, 0, 13.0);
        pollenShooterSwag.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        pollenShooterSwag.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        if (USE_WEBCAM) {
            setManualExposure(CAMERA_EXPOSURE_MS, CAMERA_GAIN, telemetry, opMode);  // Use low exposure time to reduce motion blur
        }
    }

    /**
     * Move robot according to desired axes motions
     * Positive X is forward
     * Positive Y is strafe left
     * Positive Yaw is counter-clockwise
     */
    public void moveRobot(double x, double y, double yaw) {
        // Calculate wheel powers.
        double frontLeftPower    =  x - y - yaw;
        double frontRightPower   =  x + y + yaw;
        double backLeftPower     =  x + y - yaw;
        double backRightPower    =  x - y + yaw;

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

    public int[] getDriveEncoderPositions() {
        return new int[]{
                frontLeftDrive.getCurrentPosition(),
                frontRightDrive.getCurrentPosition(),
                backLeftDrive.getCurrentPosition(),
                backRightDrive.getCurrentPosition()
        };
    }

    public double[] getDriveWheelVelocitiesTps() {
        return new double[]{
                frontLeftDrive.getVelocity(),
                frontRightDrive.getVelocity(),
                backLeftDrive.getVelocity(),
                backRightDrive.getVelocity(),
                pollenShooterSwag.getVelocity()
        };
    }

    public double getPollenShooterRpm() {
        return (pollenShooterSwag.getCurrentPosition());
    }

    public void setPollenShooterVelocity(double ticksPerSecond) {
        pollenShooterSwag.setVelocity(ticksPerSecond);
    }

    public double getPollenShooterVelocity() {
        return pollenShooterSwag.getVelocity();
    }

    public double getPollenShooterAbsVelocity() {
        return Math.abs(pollenShooterSwag.getVelocity());
    }

    public boolean isPollenShooterAtTargetVelocity() {
        return getPollenShooterAbsVelocity() >= (TARGET_TPS - VELOCITY_TOLERANCE);
    }

    public void setPollenGatePosition(double position) {
        pollenGate.setPosition(Range.clip(position, 0.0, 0.6));
    }

    public double getPollenGatePosition() {
        return pollenGate.getPosition();
    }

    public void setIntakePower(double power) {
        intakebob.setPower(power);
    }

    public void setWindowWasherPower(double power) {
        windowWasher.setPower(power);
    }

    public void stopAllActuators() {
        moveRobot(0, 0, 0);
        pollenGate.setPosition(GATE_CLOSED_POSITION);
        pollenShooterSwag.setVelocity(0);
        intakebob.setPower(0);
        windowWasher.setPower(0);
        FtcDashboard.getInstance().stopCameraStream();
        visionPortal.close();
    }

    public List<AprilTagDetection> getAprilTagDetections() {
        return aprilTag != null ? aprilTag.getDetections() : Collections.emptyList();
    }

    /**
     * Initialize the AprilTag processor.
     */
    private void initAprilTag(HardwareMap hardwareMap) {
        // Create the AprilTag processor by using a builder.
        aprilTag = new AprilTagProcessor.Builder().build();

        // Adjust Image Decimation to trade-off detection-range for detection-rate.
        // e.g. Some typical detection data using a Logitech C920 WebCam
        // Decimation = 1 ..  Detect 2" Tag from 10 feet away at 10 Frames per second
        // Decimation = 2 ..  Detect 2" Tag from 6  feet away at 22 Frames per second
        // Decimation = 3 ..  Detect 2" Tag from 4  feet away at 30 Frames Per Second
        // Decimation = 3 ..  Detect 5" Tag from 10 feet away at 30 Frames Per Second
        // Note: Decimation can be changed on-the-fly to adapt during a match.
        aprilTag.setDecimation(APRILTAG_DECIMATION);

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
        FtcDashboard.getInstance().startCameraStream(visionPortal, 0);
    }

    /*
     Manually set the camera gain and exposure.
     This can only be called AFTER calling initAprilTag(), and only works for Webcams;
    */
    private void setManualExposure(int exposureMS, int gain, Telemetry telemetry, LinearOpMode opMode) {
        // Wait for the camera to be open, then use the controls

        if (visionPortal == null) {
            return;
        }

        // Make sure camera is streaming before we try to set the exposure controls
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Camera", "Waiting");
            telemetry.update();
            while (!opMode.isStopRequested() && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)) {
                opMode.sleep(20);
            }
            telemetry.addData("Camera", "Ready");
            telemetry.update();
        }

        // Set camera controls unless we are stopping.
        if (!opMode.isStopRequested()) {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
                opMode.sleep(50);
            }
            exposureControl.setExposure((long) exposureMS, TimeUnit.MILLISECONDS);
            opMode.sleep(20);
            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            gainControl.setGain(gain);
            opMode.sleep(20);
        }
    }
}