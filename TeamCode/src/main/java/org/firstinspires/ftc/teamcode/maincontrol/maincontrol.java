/* Copyright (c) 2021 FIRST. All rights reserved.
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

package org.firstinspires.ftc.teamcode.maincontrol;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;


@TeleOp(name="Main control", group="Linear OpMode")
public class maincontrol extends LinearOpMode {

    // Declare OpMode members for each of the 4 motors.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor collectorOne = null;
    private Servo gate = null;
    private DcMotorEx defensiveArm = null;
    private DcMotorEx lift = null;
    private Follower follower;
    private int turnOnShooter = -1;
    private int turnOnCollector = -1;
    private int liftPosition = -1;
    private int motorPower = 0;

    private int wallUp = -1;

    public int convertRpm(int rpm) {
        int conversion;
        conversion = (rpm * 28) / 60;
        return conversion;
    }

    @Override
    public void runOpMode() {
        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeft");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backLeft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRight");
        backRightDrive = hardwareMap.get(DcMotor.class, "backRight");
        collectorOne = hardwareMap.get(DcMotor.class, "collector1");
        defensiveArm = hardwareMap.get(DcMotorEx.class, "defenseArm");
        gate = hardwareMap.get(Servo.class, "gate");
        lift = hardwareMap.get(DcMotorEx.class, "lift");

        follower = Constants.create(hardwareMap);


        /* !!! WARNING, NEW CHANGES HAVE NOT BEEN TESTED !!! */


        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        collectorOne.setDirection(DcMotor.Direction.REVERSE);

        defensiveArm.setTargetPosition(0);

        defensiveArm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        defensiveArm.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        defensiveArm.setPower(0.4);
        lift.setTargetPosition(0);
        lift.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        lift.setPower(0.5);
        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            double max;

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value. wait  is this because the stick is still inverted??
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  -gamepad1.right_stick_x;

            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            //collectors
            if (gamepad1.aWasPressed()) {
                turnOnCollector *= -1;
            }
            switch (turnOnCollector) {
                case -1:
                    collectorOne.setPower(0);
                    break;
                case 0:
                    collectorOne.setPower(1);
                    break;
                case 1:
                    collectorOne.setPower(-1);
                    break;
            }
            if (gamepad1.right_trigger_pressed) {
                turnOnCollector = 0;
            } else if (gamepad1.rightTriggerWasReleased()) {
                turnOnCollector = -1;
            }

            if (motorPower < 0) {
                motorPower = 0;
            } else if (motorPower > 6000) {
                motorPower = 6000;
            }

            if (gamepad1.dpadRightWasPressed()) {
                wallUp *= -1;
            }

            switch (wallUp) {
                case -1:
                    defensiveArm.setTargetPosition(-3);
                    break;
                case 1:
                    defensiveArm.setTargetPosition(-142);
                    break;
            }

            if (gamepad1.x) {

                gate.setPosition(1);
            } else {
                gate.setPosition(0);
            }

            if (gamepad1.bWasPressed() && wallUp == 1) {
                liftPosition *= -1;
            }

            switch (liftPosition) {
                case -1:
                    lift.setTargetPosition(0);
                    break;
                case 1:
                    lift.setTargetPosition(-3793);
                    break;
            }

            // Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            telemetry.addData("Shooter is on?", turnOnShooter);
            telemetry.addData("Collectors are on?", turnOnCollector);
            telemetry.addData("pinpoint X",follower.pose().x());
            telemetry.addData("pinpoint Y",follower.pose().y());
            telemetry.addData("motor power", motorPower);
            telemetry.addData("dpadRight", gamepad1.dpad_right);
            telemetry.addData("blocker ticks", defensiveArm.getCurrentPosition());
            telemetry.update();

            follower.update(); 
        }
    }}
