package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.*;


@TeleOp(name = "larissaleslei", group = "Vision")
public class larissaleslei extends LinearOpMode {

    @Override
    public void runOpMode() {

        MecanumDrive drive = new MecanumDrive(hardwareMap);
        AprilTagAligner aligner = new AprilTagAligner(hardwareMap, telemetry);
        ShooterSystem shooter = new ShooterSystem(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1;
            double rx = gamepad1.right_stick_x;

            if (gamepad1.left_bumper) {
                rx = aligner.getTurnCorrection();
            }

            drive.drive(y, x, rx);

            shooter.toggle(gamepad2.y);
            shooter.feed(gamepad2.a);
            shooter.updateShooter(-1); // distância pode ser integrada depois

            telemetry.update();
        }

        aligner.close();
    }
}



