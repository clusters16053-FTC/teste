package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

// Importações para a câmera e AprilTag adicionadas do TeleOp
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous(name = "autolongeRed", group = "Autonomous")
public class AutonomoDavidAzul extends LinearOpMode {

    // ================= CHASSI =================
    private DcMotor fl, fr, bl, br;

    static final double TICKS_PER_REV = 560.0;
    static final double WHEEL_DIAMETER_IN = 75.0 / 25.4;
    static final double TICKS_PER_INCH =
            TICKS_PER_REV / (WHEEL_DIAMETER_IN * Math.PI);

    private DcMotorEx motor5, motor6;
    private Servo servo1;

    // ================= VISÃO E ALINHAMENTO =================
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private static final int ID_CESTA = 20;

    private static final double TURN_P = 0.08;
    private static final double TURN_D = 0.0002;

    @Override
    public void runOpMode() {

        // --------- MAPEAMENTO CHASSI ---------
        fl = hardwareMap.get(DcMotor.class, "frontLeft");
        fr = hardwareMap.get(DcMotor.class, "frontRight");
        bl = hardwareMap.get(DcMotor.class, "backLeft");
        br = hardwareMap.get(DcMotor.class, "backRight");

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        resetEncoders();

        motor5 = hardwareMap.get(DcMotorEx.class, "motor5");
        motor6 = hardwareMap.get(DcMotorEx.class, "motor6");
        servo1 = hardwareMap.get(Servo.class, "servo1");

        motor5.setDirection(DcMotorSimple.Direction.FORWARD);
        motor6.setDirection(DcMotorSimple.Direction.REVERSE);

        motor5.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor6.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        servo1.setPosition(0.0);

        // --------- INICIALIZAÇÃO DA CÂMERA ---------
        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                .build();

        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                aprilTag
        );

        telemetry.addLine("AUTO RESERVA PRONTO");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {

            // 1️ Anda pra frente
            driveDistance(-15.0 / 2.54, 0.5);

            // 2️ Giro por tempo (Aproximação)
            turnWithSleep(260, 0.5);

            // [NOVO] Alinhamento fino com AprilTag para corrigir o giro
            // Ficará tentando alinhar por no máximo 2 segundos para não travar o autônomo
            alignWithAprilTag(2.0);

            // 3️ Atira
            atirarNoDavid(1980);

            // 4 Anda pra trás
            driveDistance(-30.0 / 2.54, 0.5);
        }

        visionPortal.close();
    }

    // ================= ALINHAMENTO APRILTAG =================
    private void alignWithAprilTag(double timeoutSeconds) {
        ElapsedTime totalTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        double lastTurnError = 0;

        // Desliga os encoders para o controle de giro pelo PID
        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        totalTimer.reset();
        loopTimer.reset();

        while (opModeIsActive() && totalTimer.seconds() < timeoutSeconds) {
            AprilTagDetection targetTag = null;

            // Procura a Tag correta
            for (AprilTagDetection tag : aprilTag.getDetections()) {
                if (tag.metadata != null && tag.id == ID_CESTA) {
                    targetTag = tag;
                    break;
                }
            }

            if (targetTag != null) {
                double turnError = targetTag.ftcPose.bearing;

                // Telemetria para ver o erro
                telemetry.addData("Turn Error (deg)", turnError);
                telemetry.addData("Target ID", targetTag.id);
                telemetry.update();

                // Se o erro for menor que 1.5 graus, consideramos alinhado e saímos do loop
                if (Math.abs(turnError) < 1.5) {
                    break;
                }

                double dt = loopTimer.seconds();
                if (dt < 0.01) dt = 0.01;
                loopTimer.reset();

                double turnD = (turnError - lastTurnError) / dt;
                double turn = (turnError * TURN_P + turnD * TURN_D);
                turn = clamp(turn, -0.5, 0.5);

                lastTurnError = turnError;

                // Aplica a rotação nos motores (Equivalente ao `rx` do TeleOp)
                fl.setPower(turn);
                bl.setPower(turn);
                fr.setPower(-turn);
                br.setPower(-turn);

            } else {
                // Se a câmera perder a Tag de vista, para o movimento
                fl.setPower(0);
                bl.setPower(0);
                fr.setPower(0);
                br.setPower(0);
            }
        }

        stopMotors();
        resetEncoders();
    }

    private double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    // ================= SHOOT =================
    private void atirarNoDavid(double rpm) {

        motor5.setVelocity(rpm);
        motor6.setVelocity(rpm);

        sleep(1200);

        for (int i = 0; i < 1 && opModeIsActive(); i++)
        {
            sleep(4300);
            servo1.setPosition(0.60);
            sleep(200);
            servo1.setPosition(0.0);
            sleep(2500);
            servo1.setPosition(0.60);
            sleep(200);
            servo1.setPosition(0.0);
            sleep(2500);
            servo1.setPosition(0.60);
            sleep(200);
            servo1.setPosition(0.0);

        }

        motor5.setVelocity(0);
        motor6.setVelocity(0);
    }

    // ================= DRIVE NORMAL =================
    private void driveDistance(double inches, double power) {

        int ticks = (int) (inches * TICKS_PER_INCH);

        fl.setTargetPosition(fl.getCurrentPosition() + ticks);
        fr.setTargetPosition(fr.getCurrentPosition() + ticks);
        bl.setTargetPosition(bl.getCurrentPosition() + ticks);
        br.setTargetPosition(br.getCurrentPosition() + ticks);

        fl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        fr.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        br.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        fl.setPower(power);
        fr.setPower(power);
        bl.setPower(power);
        br.setPower(power);

        while (opModeIsActive() &&
                (fl.isBusy() || fr.isBusy() || bl.isBusy() || br.isBusy())) {
        }

        stopMotors();
        resetEncoders();
    }

    // ================= GIRO COM SLEEP =================
    private void turnWithSleep(long timeMs, double power) {

        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Gira para esquerda
        fl.setPower(-power);
        bl.setPower(-power);
        fr.setPower(power);
        br.setPower(power);

        sleep(timeMs);

        stopMotors();
        resetEncoders();
    }

    private void stopMotors() {
        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
        sleep(150);
    }

    private void resetEncoders() {
        fl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        fr.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        br.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}
