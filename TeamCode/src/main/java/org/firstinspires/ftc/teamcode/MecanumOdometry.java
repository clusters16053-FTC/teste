package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class MecanumOdometry {

    private static final double TICKS_PER_REV = 560;
    private static final double WHEEL_DIAMETER_IN = 75.0/25.4;
    private static final double TICKS_PER_INCH = TICKS_PER_REV / (WHEEL_DIAMETER_IN * Math.PI);
    private static final double STRAFE_SLIP_FACTOR = 1.15;

    // Hardware
    private DcMotor fl, fr, bl, br;
    private IMU imu;

    // Estado
    public Pose2d currentPose = new Pose2d(0, 0, 0);
    private double lastFl, lastFr, lastBl, lastBr;

    public MecanumOdometry(HardwareMap hardwareMap) {
        // Inicialização dos motores
        fl = hardwareMap.get(DcMotor.class, "frontLeft");
        fr = hardwareMap.get(DcMotor.class, "frontRight");
        bl = hardwareMap.get(DcMotor.class, "backLeft");
        br = hardwareMap.get(DcMotor.class, "backRight");

        fl.setDirection(DcMotor.Direction.REVERSE);
        bl.setDirection(DcMotor.Direction.REVERSE);
        fr.setDirection(DcMotor.Direction.FORWARD);
        br.setDirection(DcMotor.Direction.FORWARD);

        setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Inicialização do IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);
        imu.resetYaw();
    }

    private void setMode(DcMotor.RunMode mode) {
        fl.setMode(mode); fr.setMode(mode);
        bl.setMode(mode); br.setMode(mode);
    }

    public void updatePose() {
        double currentFl = fl.getCurrentPosition();
        double currentFr = fr.getCurrentPosition();
        double currentBl = bl.getCurrentPosition();
        double currentBr = br.getCurrentPosition();
        double currentHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        double dFl = currentFl - lastFl;
        double dFr = currentFr - lastFr;
        double dBl = currentBl - lastBl;
        double dBr = currentBr - lastBr;

        lastFl = currentFl; lastFr = currentFr;
        lastBl = currentBl; lastBr = currentBr;

        // Cálculo Cinemática Inversa Mecanum
        double deltaY_ticks = (dFl + dFr + dBl + dBr) / 4.0;

        // 🔥 CORREÇÃO APLICADA: Diagonal FL+BR menos a diagonal BL+FR
        double deltaX_ticks = ((dFl + dBr) - (dBl + dFr)) / 4.0 * STRAFE_SLIP_FACTOR;

        double deltaX_in = deltaX_ticks / TICKS_PER_INCH;
        double deltaY_in = deltaY_ticks / TICKS_PER_INCH;

        // Rotação para coordenadas globais
        double sinTheta = Math.sin(currentHeading);
        double cosTheta = Math.cos(currentHeading);

        double globalDeltaX = deltaX_in * cosTheta - deltaY_in * sinTheta;
        double globalDeltaY = deltaX_in * sinTheta + deltaY_in * cosTheta;

        currentPose.x += globalDeltaX;
        currentPose.y += globalDeltaY;
        currentPose.heading = currentHeading;
    }

    public void driveFieldCentric(double x, double y, double rx) {
        double botHeading = currentPose.heading;
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

        fl.setPower((rotY + rotX + rx) / denominator);
        bl.setPower((rotY - rotX + rx) / denominator);
        fr.setPower((rotY - rotX - rx) / denominator);
        br.setPower((rotY + rotX - rx) / denominator);
    }
}