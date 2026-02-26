package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients; // IMPORTANTE: Importar PIDF
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.IMU;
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

@TeleOp(name = "TeleOpAzul_PID_Shooter", group = "Final")
public class TeleOpAzul extends LinearOpMode {

    private DcMotorEx motor5;
    private DcMotorEx motor6;
    private Servo servo1;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    private boolean shooterLigado = false;
    private boolean lastY = false;
    private static final int ID_CESTA = 20;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private IMU imu;

    // --- VARIÁVEIS DO PID DO DRIVE (ROBÔ) ---
    private double targetHeading = 0;
    private double integralSum = 0;
    private double lastError = 0;
    private ElapsedTime pidTimer = new ElapsedTime();
    public static double driveKp = 1.5;
    public static double driveKi = 0.0;
    public static double driveKd = 0.1;

    // --- NOVO: VARIÁVEIS DO PIDF DO SHOOTER ---
    // Estes valores precisam ser testados.
    // F (Feedforward): Mantém a velocidade.
    // P (Proporcional): Recupera a velocidade após o disparo.
    public static double shooterF = 22.0;  // Comece com 11 a 14 para motores GoBilda/Rev
    public static double shooterP = 0.0;    // Comece baixo (10) e suba até recuperar rápido sem oscilar
    public static double shooterI = 0.0;   // Geralmente 0 para shooters
    public static double shooterD = 0.0;   // Geralmente 0 para shooters

    @Override
    public void runOpMode() throws InterruptedException {

        // Mapeamento
        motor5 = hardwareMap.get(DcMotorEx.class, "motor5");
        motor6 = hardwareMap.get(DcMotorEx.class, "motor6");
        servo1 = hardwareMap.get(Servo.class, "servo1");

        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

        // Direções
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        motor5.setDirection(DcMotorEx.Direction.FORWARD);
        motor6.setDirection(DcMotorEx.Direction.REVERSE);

        // Modos Drive
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // --- NOVO: CONFIGURAÇÃO DO PIDF DO SHOOTER ---
        motor5.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor6.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // É essencial usar RUN_USING_ENCODER para que o setVelocity use o PID interno
        motor5.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor6.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Cria os coeficientes novos
        PIDFCoefficients pidfNew = new PIDFCoefficients(shooterP, shooterI, shooterD, shooterF);

        // Aplica aos motores
        motor5.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfNew);
        motor6.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfNew);

        // Comportamento Zero Power (Float é melhor para shooters, frear gera calor desnecessário)
        motor5.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor6.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );
        imu.initialize(parameters);

        servo1.setDirection(Servo.Direction.FORWARD);

        // Vision
        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                .build();

        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                aprilTag
        );

        telemetry.addLine("Pronto. PIDF do Shooter Configurado.");
        telemetry.update();

        waitForStart();

        imu.resetYaw();
        targetHeading = 0;
        pidTimer.reset();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            // --- DRIVE PID (MANTIDO IGUAL) ---
            if (gamepad1.options) {
                imu.resetYaw();
                targetHeading = 0;
            }

            double currentHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double y  = gamepad1.left_stick_y;
            double x  = gamepad1.left_stick_x * 1.1;
            double rx;
            double manualTurn = gamepad1.right_stick_x;

            if (Math.abs(manualTurn) > 0.05) {
                rx = manualTurn;
                targetHeading = currentHeading;
                integralSum = 0;
                lastError = 0;
            } else {
                double error = targetHeading - currentHeading;
                while (error > Math.PI)  error -= 2 * Math.PI;
                while (error <= -Math.PI) error += 2 * Math.PI;

                double timerSeconds = pidTimer.seconds();
                pidTimer.reset();

                double pTerm = error * driveKp;
                if(Math.abs(error) < 0.5) {
                    integralSum += error * timerSeconds;
                } else {
                    integralSum = 0;
                }
                double iTerm = integralSum * driveKi;
                double dTerm = (timerSeconds > 0) ? (error - lastError) / timerSeconds : 0;
                lastError = error;

                rx = pTerm + iTerm + (dTerm * driveKd);
                rx = Range.clip(rx, -1.0, 1.0);
            }

            double rotX = x * Math.cos(-currentHeading) - y * Math.sin(-currentHeading);
            double rotY = x * Math.sin(-currentHeading) + y * Math.cos(-currentHeading);
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

            frontLeft.setPower((rotY + rotX + rx) / denominator);
            backLeft.setPower((rotY - rotX + rx) / denominator);
            frontRight.setPower((rotY - rotX - rx) / denominator);
            backRight.setPower((rotY + rotX - rx) / denominator);

            // --- SHOOTER LOGIC ---
            if (gamepad2.y && !lastY) {
                shooterLigado = !shooterLigado;
            }
            lastY = gamepad2.y;

            double distancia = -1;
            boolean tagDetectada = false;

            List<AprilTagDetection> detections = aprilTag.getDetections();
            for (AprilTagDetection tag : detections) {
                if (tag.metadata != null && tag.id == ID_CESTA) {
                    distancia = tag.ftcPose.range;
                    tagDetectada = true;
                    break;
                }
            }

            double velocidadeAlvo;
            // Se não ver a tag, usa uma velocidade padrão de segurança ou a última conhecida
            if (!tagDetectada) {
                velocidadeAlvo = 1800;
            } else if (distancia < 0.5) {
                velocidadeAlvo = 700;
            } else if (distancia < 1.0) {
                velocidadeAlvo = 1200;
            } else if (distancia < 1.5) {
                velocidadeAlvo = 1450;
            } else if (distancia < 2.0) {
                velocidadeAlvo = 1700;
            } else if (distancia < 2.5) {
                velocidadeAlvo = 2300;
            } else if (distancia < 3.0) {
                velocidadeAlvo = 2300;
            } else {
                velocidadeAlvo = 2300;
            }

            // Servo de alimentação
            if (gamepad2.a) {
                servo1.setPosition(0.35);
            } else {
                servo1.setPosition(0.0);
            }

            // Aplica a velocidade (O PIDF interno configurado fará a mágica aqui)
            if (shooterLigado) {
                motor5.setVelocity(velocidadeAlvo);
                motor6.setVelocity(velocidadeAlvo);
            } else {
                motor5.setVelocity(0);
                motor6.setVelocity(0);
            }

            // --- TELEMETRIA DE TUNING ---
            telemetry.addData("Modo", "PIDF Shooter Ativo");
            telemetry.addData("Shooter Alvo", velocidadeAlvo);
            // Monitorar a velocidade real ajuda a ver se o P está baixo (demora a subir) ou alto (oscila)
            telemetry.addData("Shooter Real", motor5.getVelocity());

            // Verifica se a velocidade caiu muito (útil para o piloto saber se pode atirar)
            double erroVelocidade = velocidadeAlvo - motor5.getVelocity();
            if (shooterLigado && Math.abs(erroVelocidade) < 100) {
                telemetry.addData("STATUS", "PRONTO PARA DISPARO");
            } else if (shooterLigado) {
                telemetry.addData("STATUS", "RECUPERANDO...");
            }

            telemetry.update();
        }

        visionPortal.close();
    }
}