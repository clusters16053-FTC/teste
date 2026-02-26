package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "SliderTest")
public class SliderTest extends LinearOpMode {

    private DcMotor motor6;

    @Override
    public void runOpMode() {

        motor6 = hardwareMap.get(DcMotor.class, "motor6");




        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.a) {
                motor6.setPower(1.0); // Liga o motor
            } else {
                motor6.setPower(0.0); // Desliga o motor
            }

        }
    }
}
