package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "Goto Position Odometria", group = "Auto")
public class MecanumAutoRed extends LinearOpMode {

    MecanumOdometry odometry;

    // ===== SHOOTER =====
    DcMotorEx shooterMotor;
    Servo shooterServo;

    // Tolerâncias
    private static final double DIST_TOLERANCE = 10.0;
    private static final double HEAD_TOLERANCE = Math.toRadians(20);

    // Ganhos
    private static final double KP_DIST = 0.12;
    private static final double KP_HEAD = 0.35;

    // Potências
    private static final double MAX_DRIVE = 0.6;
    private static final double MIN_DRIVE = 0.08;
    private static final double MAX_ROTATE = 0.5;

    @Override
    public void runOpMode() {

        odometry = new MecanumOdometry(hardwareMap);

        // ===== HARDWARE SHOOTER =====
        shooterMotor = hardwareMap.get(DcMotorEx.class, "motor5");
        shooterServo = hardwareMap.get(Servo.class, "servo1");

        shooterMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        shooterServo.setPosition(0); // fechado

        telemetry.addLine("Pronto");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // ======= 1º ALVO =======
        telemetry.addLine("Indo para o primeiro alvo...");
        telemetry.update();
        goToPosition(3.78, -6.5, Math.toRadians(45.2));


        telemetry.addLine("Atirando...");
        telemetry.update();
        atirarNoDavid();


        telemetry.addLine("Indo para o segundo alvo...");
        telemetry.update();
        goToPosition(8.89, -27.85, 0.1); // Assumindo que 1.1 já está em radianos


        telemetry.addLine("Chegou no destino final!");
        telemetry.update();

        sleep(2000);
    }


    // ============================================
    // FUNÇÃO DE MOVIMENTO (Limpa e Reutilizável)
    // ============================================
    private void goToPosition(double targetX, double targetY, double targetHeading) {
        while (opModeIsActive()) {

            odometry.updatePose();

            double currentX = odometry.currentPose.x;
            double currentY = odometry.currentPose.y;
            double currentHeading = odometry.currentPose.heading;

            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;

            double distance = Math.hypot(deltaX, deltaY);
            double angleToTarget = Math.atan2(deltaY, deltaX);

            double headingError = targetHeading - currentHeading;

            while (headingError > Math.PI) headingError -= 2 * Math.PI;
            while (headingError < -Math.PI) headingError += 2 * Math.PI;

            if (distance < DIST_TOLERANCE && Math.abs(headingError) < HEAD_TOLERANCE) {
                break; // Chegou no alvo!
            }

            double drivePower = distance * KP_DIST;
            drivePower = Math.min(drivePower, MAX_DRIVE);

            if (drivePower < MIN_DRIVE && distance > DIST_TOLERANCE) {
                drivePower = MIN_DRIVE;
            }

            double driveX = drivePower * Math.cos(angleToTarget);
            double driveY = drivePower * Math.sin(angleToTarget);

            double rotatePower = headingError * KP_HEAD;
            rotatePower = Math.max(-MAX_ROTATE, Math.min(MAX_ROTATE, rotatePower));

            odometry.driveFieldCentric(driveX, driveY, rotatePower);

            telemetry.addData("Alvo Atual", "X: %.2f | Y: %.2f", targetX, targetY);
            telemetry.addData("X", currentX);
            telemetry.addData("Y", currentY);
            telemetry.addData("Heading", Math.toDegrees(currentHeading));
            telemetry.addData("Dist", distance);
            telemetry.update();
        }

        // Para totalmente quando sair do loop (chegou no alvo)
        odometry.driveFieldCentric(0, 0, 0);
    }


    // ============================================
    // FUNÇÃO DE TIRO
    // ============================================
    private void atirarNoDavid() {
        double targetVelocity = 2200; // Alvo do shooter

        // Liga o shooter
        shooterMotor.setVelocity(targetVelocity);

        for(int i = 0; i < 3; i++) {

            while (opModeIsActive() && Math.abs(targetVelocity - shooterMotor.getVelocity()) >= 190) {
                telemetry.addData("Status", "Aguardando velocidade do shooter...");
                telemetry.addData("Velocidade Atual", shooterMotor.getVelocity());
                telemetry.update();
            }

            // Quando sair do while acima, significa que chegou na velocidade!
            // Abre o servo
            shooterServo.setPosition(0.60);

            // Mantém aberto por 400 ms
            sleep(400);

            // Fecha o servo
            shooterServo.setPosition(0);

            // Um tempo bem curto apenas para garantir que o servo voltou fisicamente
            sleep(100);
        }

        // Desliga o motor após os 3 tiros
        shooterMotor.setVelocity(0);
    }

}
