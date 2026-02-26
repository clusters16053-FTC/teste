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

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "TeleOpFinal", group = "Final")
public class TesteSTADO extends LinearOpMode {

    
    private DcMotorEx motor5, motor6;
    private Servo servo1;

  
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private IMU imu;

   
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private static final int ID_CESTA = 24;

    
    private boolean shooterLigado = false;
    private boolean lastY = false;

    private boolean isFieldCentric = false;
    private boolean lastBack = false;

    
    public static double shooterF = 13.0;
    public static double shooterP = 20.0;
    public static double shooterI = 0.0;
    public static double shooterD = 0.0;

    private static final double TURN_P = 0.08;
    private static final double TURN_D = 0.0002;
    private double lastTurnError = 0;
    private ElapsedTime alignTimer = new ElapsedTime();

    
    private ElapsedTime lockTimer = new ElapsedTime();
    private boolean isLocked = false;

    
    private enum ShooterState {
        IDLE,
        WAIT_RPM,
        SHOOT,
        RESET
    }

    private ShooterState shooterState = ShooterState.IDLE;
    private int tirosRestantes = 0;
    private ElapsedTime shooterTimer = new ElapsedTime();

    @Override
    public void runOpMode() {

      
        motor5 = hardwareMap.get(DcMotorEx.class, "motor5");
        motor6 = hardwareMap.get(DcMotorEx.class, "motor6");
        servo1 = hardwareMap.get(Servo.class, "servo1");

        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

       
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

       
        motor5.setDirection(DcMotorEx.Direction.FORWARD);
        motor6.setDirection(DcMotorEx.Direction.REVERSE);

        motor5.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor6.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        motor5.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor6.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients pidf = new PIDFCoefficients(shooterP, shooterI, shooterD, shooterF);
        motor5.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        motor6.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        motor5.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor6.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        servo1.setPosition(0.0);

       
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

        telemetry.addLine("TeleOp Híbrido Pronto (Drive + Auto Shoot Completo)");
        telemetry.addLine("Aperte START (Options) para Resetar IMU");
        telemetry.addLine("Aperte BACK (Share) para trocar o modo de pilotagem");
        telemetry.addLine("Aperte Y no Gamepad 1 para ligar/desligar o Shooter");
        telemetry.addLine("Segure LEFT BUMPER (Gamepad 1) para Alinhar e Atirar");
        telemetry.update();

        waitForStart();
        alignTimer.reset();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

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

           
            if (gamepad1.options) imu.resetYaw();

            if (gamepad1.back && !lastBack) {
                isFieldCentric = !isFieldCentric;
            }
            lastBack = gamepad1.back;

            double y = gamepad1.left_stick_y; // Joystick y invertido
            double x = -gamepad1.left_stick_x * 1.1; // Correção de strafe
            double rx = gamepad1.right_stick_x;

           
            if (gamepad1.y && !lastY) shooterLigado = !shooterLigado;
            lastY = gamepad1.y;

            double velocidadeAlvo;
            if (!tagDetectada) velocidadeAlvo = 1800;
            else if (distancia < 0.5) velocidadeAlvo = 700;
            else if (distancia < 1.0) velocidadeAlvo = 1200;
            else if (distancia < 1.5) velocidadeAlvo = 1450;
            else if (distancia < 2.0) velocidadeAlvo = 1700;
            else if (distancia < 2.5) velocidadeAlvo = 1800;
            else if (distancia < 2.8) velocidadeAlvo = 2100;
            else velocidadeAlvo = 2100;

            if (shooterLigado) {
                motor5.setVelocity(velocidadeAlvo);
                motor6.setVelocity(velocidadeAlvo);
            } else {
                motor5.setVelocity(0);
                motor6.setVelocity(0);
            }

      
            if (gamepad1.left_bumper && targetTag != null) {
                double turnError = targetTag.ftcPose.bearing;

                double dt = alignTimer.seconds();
                if (dt < 0.01) dt = 0.01;
                alignTimer.reset();

                double turnD = (turnError - lastTurnError) / dt;
                double turn = (turnError * TURN_P + turnD * TURN_D);
                turn = clamp(turn, -0.5, 0.5); 

                lastTurnError = turnError;

                y = 0; 
                x = 0;
                rx = turn;

                
                if (Math.abs(turnError) < 1.5) {
                    if (!isLocked) {
                        isLocked = true;
                        lockTimer.reset(); 
                    } else if (lockTimer.milliseconds() > 500) {
                       
                        if (shooterState == ShooterState.IDLE && shooterLigado) {
                            tirosRestantes = 3;
                            shooterState = ShooterState.WAIT_RPM;
                            shooterTimer.reset();
                        }
                    }
                } else {
                   
                    isLocked = false;
                }

            } else {
                
                lastTurnError = 0;
                alignTimer.reset();
                isLocked = false;
            }

            
            if (isFieldCentric) {
                double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

                double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
                double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

                x = rotX;
                y = rotY;
            }

            
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            frontLeft.setPower((y + x + rx) / denominator);
            backLeft.setPower((y - x + rx) / denominator);
            frontRight.setPower((y - x - rx) / denominator);
            backRight.setPower((y + x - rx) / denominator);

           
            switch (shooterState) {

                case IDLE:
                    
                    break;

                case WAIT_RPM:
                    if (shooterLigado && Math.abs(velocidadeAlvo - motor5.getVelocity()) < 150) {
                        if (shooterTimer.milliseconds() > 150) {
                            servo1.setPosition(0.35); // Empurra
                            shooterTimer.reset();
                            shooterState = ShooterState.SHOOT;
                        }
                    } else {
                        shooterTimer.reset();
                    }
                    break;

                case SHOOT:
                    if (shooterTimer.milliseconds() > 350) {
                        servo1.setPosition(0.0); // Retorna o servo
                        shooterTimer.reset();
                        shooterState = ShooterState.RESET;
                    }
                    break;

                case RESET:
                    if (shooterTimer.milliseconds() > 600) {
                        tirosRestantes--;

                        if (tirosRestantes > 0) {
                            shooterTimer.reset();
                            shooterState = ShooterState.WAIT_RPM;
                        } else {
                            shooterState = ShooterState.IDLE;
                        }
                    }
                    break;
            }

            telemetry.addData("PILOTAGEM", isFieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
            if (targetTag != null) {
                telemetry.addData("Alinhamento Auto", gamepad1.left_bumper ? "ATIVO" : "PRONTO");
                telemetry.addData("Erro Giro (Bearing)", "%.1f", targetTag.ftcPose.bearing);

                if (gamepad1.left_bumper) {
                    telemetry.addData("Mira", isLocked ? "TRAVADA (Aguardando estabilizar)" : "Buscando centro...");
                }
            }

            telemetry.addLine("--- SHOOTER ---");
            telemetry.addData("Shooter Alvo", velocidadeAlvo);
            telemetry.addData("Shooter Real", motor5.getVelocity());
            telemetry.addData("Estado Disparo", shooterState);
            telemetry.addData("Tiros Restantes", tirosRestantes);

            double erro = velocidadeAlvo - motor5.getVelocity();
            telemetry.addData("STATUS SHOOTER",
                    shooterLigado && Math.abs(erro) < 150 ? "PRONTO PARA DISPARO" : "RECUPERANDO");

            telemetry.update();
        }

        visionPortal.close();
    }

    private double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}