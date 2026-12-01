package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "PatitoJuan")
public class PatitoJuan extends LinearOpMode {

    private DcMotor MotorRightAD;
    private DcMotor MotorLeftBC;

    private boolean seqA = false;
    private boolean seqB = false;
    private boolean lastAPressed = false;
    private boolean lastBPressed = false;

    private ElapsedTime totalTime = new ElapsedTime();
    private ElapsedTime stateTimerA = new ElapsedTime();
    private ElapsedTime stateTimerB = new ElapsedTime();

    private boolean motorAOn = false;
    private boolean motorBOn = false;

    private boolean sharedTimerRunning = false;

    @Override
    public void runOpMode() {
        MotorRightAD = hardwareMap.get(DcMotor.class, "MotorRightAD");
        MotorLeftBC = hardwareMap.get(DcMotor.class, "MotorRightAT");
        MotorLeftBC.setDirection(DcMotor.Direction.REVERSE);

        waitForStart();

        while (opModeIsActive()) {
            boolean aPressed = gamepad1.a;
            if (aPressed && !lastAPressed) {
                if (!seqA) {
                    seqA = true;
                    stateTimerA.reset();
                    motorAOn = true;
                    MotorRightAD.setPower(1);
                    sharedTimerRunning = true;
                    totalTime.reset();
                } else {
                    stopA();
                }
            }
            lastAPressed = aPressed;

            boolean bPressed = gamepad1.b;
            if (bPressed && !lastBPressed) {
                if (!seqB) {
                    seqB = true;
                    stateTimerB.reset();
                    motorBOn = true;
                    MotorLeftBC.setPower(1);
                    sharedTimerRunning = true;
                    totalTime.reset();
                } else {
                    stopB();
                }
            }
            lastBPressed = bPressed;

            if (sharedTimerRunning && totalTime.seconds() > 10.0 && seqA && seqB) {
                stopAll();
            }

            if (seqA) {
                if (motorAOn && stateTimerA.seconds() > 5.0) {
                    MotorRightAD.setPower(0);
                    motorAOn = false;
                    stateTimerA.reset();
                } else if (!motorAOn && stateTimerA.seconds() > 1.0) {
                    MotorRightAD.setPower(1);
                    motorAOn = true;
                    stateTimerA.reset();
                }
            }

            if (seqB) {
                if (motorBOn && stateTimerB.seconds() > 5.0) {
                    MotorLeftBC.setPower(0);
                    motorBOn = false;
                    stateTimerB.reset();
                } else if (!motorBOn && stateTimerB.seconds() > 1.0) {
                    MotorLeftBC.setPower(1);
                    motorBOn = true;
                    stateTimerB.reset();
                }
            }

            telemetry.addData("Seq A running?", seqA);
            telemetry.addData("Seq B running?", seqB);
            telemetry.addData("Motor A power", MotorRightAD.getPower());
            telemetry.addData("Motor B power", MotorLeftBC.getPower());
            telemetry.addData("Shared time", "%.1f", totalTime.seconds());
            telemetry.update();
        }
    }

    private void stopA() {
        seqA = false;
        MotorRightAD.setPower(0);
        motorAOn = false;
        if (!seqB) sharedTimerRunning = false;
    }

    private void stopB() {
        seqB = false;
        MotorLeftBC.setPower(0);
        motorBOn = false;
        if (!seqA) sharedTimerRunning = false;
    }

    private void stopAll() {
        stopA();
        stopB();
        sharedTimerRunning = false;
    }
}
