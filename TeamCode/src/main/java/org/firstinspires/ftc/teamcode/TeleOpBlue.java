package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

@TeleOp(name = "TeleOpAzul", group = "Final")
public class TeleOpBlue extends LinearOpMode {

    // Shooter
    private DcMotorEx motor5, motor6;
    private Servo servo1;

    // Drive
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private IMU imu;

    // Vision
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private static final int ID_CESTA = 20;

    // States & Toggles
    private boolean shooterLigado = false;
    private boolean lastY = false; // Toggle Shooter

    private boolean isFieldCentric = false; // Começa em Field Centric por padrão
    private boolean lastBack = false; // Toggle Drive Mode

    public static double shooterF = 13.0;
    public static double shooterP = 20.0;
    public static double shooterI = 0.0;
    public static double shooterD = 0.0;


    private static final double TURN_P = 0.08;
    private static final double TURN_D = 0.0002;
    private double lastTurnError = 0;
    private ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {

        // ===== MAP =====
        motor5 = hardwareMap.get(DcMotorEx.class, "motor5");
        motor6 = hardwareMap.get(DcMotorEx.class, "motor6");
        servo1 = hardwareMap.get(Servo.class, "servo1");

        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

        // ===== DIREÇÕES =====
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        motor5.setDirection(DcMotorEx.Direction.FORWARD);
        motor6.setDirection(DcMotorEx.Direction.REVERSE);

        // ===== DRIVE MODE =====
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // ===== SHOOTER PIDF =====
        motor5.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor6.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        motor5.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor6.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients pidf = new PIDFCoefficients(shooterP, shooterI, shooterD, shooterF);
        motor5.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        motor6.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        motor5.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor6.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // ===== IMU CONFIG =====
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));

        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                .build();

        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                aprilTag
        );

        telemetry.addLine("TeleOp Híbrido Pronto");
        telemetry.addLine("Aperte START (Options) para Resetar IMU");
        telemetry.addLine("Aperte BACK (Share) para trocar o modo de pilotagem");
        telemetry.addLine("Segure LEFT BUMPER para Alinhamento Automático");
        telemetry.update();

        waitForStart();
        timer.reset(); // Reseta o timer do PD de alinhamento

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            // 1. Visão AprilTag (Movido para cima para alimentar o alinhamento e o shooter)
            double distancia = -1;
            boolean tagDetectada = false;
            AprilTagDetection targetTag = null;

            for (AprilTagDetection tag : aprilTag.getDetections()) {
                if (tag.metadata != null && tag.id == ID_CESTA) {
                    distancia = tag.ftcPose.range;
                    tagDetectada = true;
                    targetTag = tag;
                    break;
                }
            }


            if (gamepad1.options) {
                imu.resetYaw();
            }

// david gostosiznho
            if (gamepad1.back && !lastBack) {
                isFieldCentric = !isFieldCentric;
            }
            lastBack = gamepad1.back;


            double y = gamepad1.left_stick_y; // Invertido (Cima é positivo)
            double x = -gamepad1.left_stick_x * 1.1; // Correção de strafe
            double rx = gamepad1.right_stick_x;


            if (gamepad1.left_bumper && targetTag != null) {
                double turnError = targetTag.ftcPose.bearing;

                double dt = timer.seconds();
                if (dt < 0.01) dt = 0.01;
                timer.reset();

                double turnD = (turnError - lastTurnError) / dt;
                double turn = (turnError * TURN_P + turnD * TURN_D);
                turn = clamp(turn, -0.5, 0.5); // Limita a velocidade do giro

                lastTurnError = turnError;


                y = 0;
                x = 0;
                rx = turn;
            } else {
                // Reseta os valores do PD quando não estiver alinhando
                lastTurnError = 0;
                timer.reset();
            }



            if (isFieldCentric) {
                double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

                double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
                double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

                x = rotX;
                y = rotY;
            }

            
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;

            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            // 7. Toggle e Alvo do Shooter
            if (gamepad2.y && !lastY) shooterLigado = !shooterLigado;
            lastY = gamepad2.y;

            double velocidadeAlvo;
            if (!tagDetectada) velocidadeAlvo = 1800;
            else if (distancia < 0.5) velocidadeAlvo = 700;
            else if (distancia < 1.0) velocidadeAlvo = 1200;
            else if (distancia < 1.5) velocidadeAlvo = 1450;
            else if (distancia < 2.0) velocidadeAlvo = 1700;
            else if (distancia < 2.5) velocidadeAlvo = 1800;
            else if (distancia < 2.8) velocidadeAlvo = 2100;
            else velocidadeAlvo = 2150;

            // 8. Servo
            servo1.setPosition(gamepad2.a ? 0.35 : 0.0);

            // 9. Set Shooter Power
            if (shooterLigado) {
                motor5.setVelocity(velocidadeAlvo);
                motor6.setVelocity(velocidadeAlvo);
            } else {
                motor5.setVelocity(0);
                motor6.setVelocity(0); // Adicionei a parada pro motor6 por segurança
            }

            // 10. Telemetry
            telemetry.addData("PILOTAGEM", isFieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
            if (targetTag != null) {
                telemetry.addData("Alinhamento Auto", gamepad1.left_bumper ? "ATIVO" : "PRONTO");
                telemetry.addData("Erro Giro (Bearing)", "%.1f", targetTag.ftcPose.bearing);
            }
            telemetry.addData("Shooter Alvo", velocidadeAlvo);
            telemetry.addData("Shooter Real", motor5.getVelocity());

            double erro = velocidadeAlvo - motor5.getVelocity();
            telemetry.addData("STATUS",
                    shooterLigado && Math.abs(erro) < 100 ? "PRONTO PARA DISPARO" : "RECUPERANDO");

            telemetry.update();
        }

        visionPortal.close();
    }


    private double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}