package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Teste Mecanum Odometria", group = "Odometry")
public class OdometryTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        MecanumOdometry odo = new MecanumOdometry(hardwareMap);

        telemetry.addLine("Inicializado. Use os joysticks para mover.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            odo.updatePose();


            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;
            odo.driveFieldCentric(x, y, rx);


            Pose2d pose = odo.currentPose;

            telemetry.addData("X", "%.2f in", pose.x);
            telemetry.addData("Y", "%.2f in", pose.y);
            telemetry.addData("H", "%.1f deg", Math.toDegrees(pose.heading));
            telemetry.update();
        }
    }
}