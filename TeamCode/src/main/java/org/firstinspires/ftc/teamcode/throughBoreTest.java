package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="throughBoreTest")
public class throughBoreTest extends LinearOpMode {

    private DcMotor encoder;

    @Override
    public void runOpMode()  {
        encoder = hardwareMap.get(DcMotor.class, "encoder");
        waitForStart();
        if (opModeIsActive()) {
            while (opModeIsActive()) {
                telemetry.addData("encoder position", encoder.getCurrentPosition());
                telemetry.update();
            }
        }
    }
}
