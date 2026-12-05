package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.configuration.ServoFlavor;
import com.qualcomm.robotcore.hardware.configuration.annotations.ServoType;

/*
gamepad1:
left stick for directional driving, right for pivoting

gamepad2:
right/left bumper = intake
dpad left/right = turret
left trigger - right trigger = shooter power
a/b = ramp motor
x = stop shooter
 */


@TeleOp(name="bioTeleOp")
public class bioTeleOp extends LinearOpMode {

    private DcMotorEx BL;
    private DcMotorEx BR;
    private DcMotorEx FL;
    private DcMotorEx FR;
    private DcMotorEx ramp;

    private DcMotor turret; //2.75 rotations per full rotation of turret gear. 979.75625 per quarter rotation
    //1425.1 pulses per revolution 3919.025 pulses per full rottaion of turret gesr



    private DcMotorEx intakemotor;

    private DcMotorEx launcher;

    //for stopping motor seamlessly









    @Override
    public void runOpMode() {

        BL = hardwareMap.get(DcMotorEx.class, "drive_back_left");
        BR = hardwareMap.get(DcMotorEx.class, "drive_back_right");
        FL = hardwareMap.get(DcMotorEx.class, "drive_front_left");
        FR = hardwareMap.get(DcMotorEx.class, "drive_front_right");
        intakemotor = hardwareMap.get(DcMotorEx.class, "intake");
        //CRservo fro continuous rotation
        turret = hardwareMap.get(DcMotor.class, "turret");
        launcher = hardwareMap.get(DcMotorEx.class, "flywheel" );
        ramp = hardwareMap.get(DcMotorEx.class, "ramp");






        BL.setDirection(REVERSE);
        FL.setDirection(REVERSE);
        //BR.setDirection(REVERSE);
        //FR.setDirection(REVERSE);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        waitForStart();
        if (opModeIsActive()) {
            while (opModeIsActive()) {
                //for turret
                int currentTurret = 0;



                double y = -gamepad1.left_stick_y; // Remember, Y stick value is reversed
                double x = gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
                double rx = gamepad1.right_stick_x;






                double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
                double frontLeftPow = (y + x + rx) / denominator;
                double backLeftPow = (y - x + rx) / denominator;
                double frontRightPow = (y - x - rx) / denominator;
                double backRightPow = (y + x - rx) / denominator;

                launcher.setPower(-(.5*(gamepad2.left_trigger - gamepad2.right_trigger)));

                FL.setPower(frontLeftPow);
                FR.setPower(frontRightPow);
                BL.setPower(backLeftPow);
                BR.setPower(backRightPow);


                if (gamepad2.rightBumperWasPressed()) {
                    intakemotor.setPower(1);
                }
                if (gamepad2.leftBumperWasPressed()) {
                    intakemotor.setPower(-1);
                }
                if (gamepad2.rightBumperWasReleased() || gamepad2.leftBumperWasReleased()) {
                    intakemotor.setPower(0);
                }

                if (gamepad2.dpadLeftWasPressed()) {
                    //turret.setTargetPosition(currentTurret - 240);
                    //currentTurret += 240;
                    //turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    turret.setPower(.25);

                }
                if (gamepad2.dpadRightWasPressed()) {
                    //turret.setTargetPosition(currentTurret + 240);
                    //currentTurret += 240;
                    //turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    turret.setPower(-.25);

                }
                if (gamepad2.dpadLeftWasReleased() || gamepad2.dpadRightWasReleased()) {
                    turret.setPower(0);
                }

                if (gamepad2.xWasPressed()) {
                    launcher.setPower(0);

                }
                //if (gamepad1.leftBumperWasPressed()) {
                    //launcher.setPower(launcher.getPower());
                //}
                //if (gamepad1.leftBumperWasReleased()) {
                    //launcher.setPower(0);
                //}
                if (gamepad2.aWasPressed()) {
                    ramp.setPower(1);
                }
                if (gamepad2.bWasPressed()) {
                    ramp.setPower(-1);
                }
                if (gamepad2.aWasReleased() || gamepad2.bWasReleased()) {
                    ramp.setPower(0);
                }
                
                // timing of the controls; seamless connection
                telemetry.addData("launcher", gamepad2.left_trigger - gamepad2.right_trigger);
                telemetry.addData("turret", turret.getCurrentPosition());
                telemetry.update();




            }
        }
    }
}


                
