package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class ShooterSystem {

    private DcMotorEx motor;
    private Servo servo;

    private boolean ligado = false;
    private boolean lastY = false;

    // reducao
    private static final double TICKS_PER_REV = 140.0; // HD Hex 5:1
    private static final double MAX_RPM = 6000.0;

    //David
    private static final double kP = 0.002;
    private static final double kI = 0.0;
    private static final double kD = 0.0001;
    private static final double kF = 1.0 / ((MAX_RPM * TICKS_PER_REV) / 60.0);

    public ShooterSystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "motor5");
        servo = hardwareMap.get(Servo.class, "servo1");

        servo.setDirection(Servo.Direction.REVERSE);

        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        motor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(kP, kI, kD, kF)
        );
    }


    public void toggle(boolean y) {
        if (y && !lastY) {
            ligado = !ligado;
        }
        lastY = y;
    }


    public void updateShooter(double distancia) {

        double targetRPM;


        if (distancia < 0)          targetRPM = 1800;
        else if (distancia < 0.5)   targetRPM = 700;
        else if (distancia < 1.0)   targetRPM = 1200;
        else if (distancia < 1.5)   targetRPM = 1600;
        else if (distancia < 2.0)   targetRPM = 1900;
        else if (distancia < 2.5)   targetRPM = 2300;
        else if (distancia < 3.0)   targetRPM = 2450;
        else                        targetRPM = 2550;

        if (!ligado) {
            motor.setVelocity(0);
            return;
        }


        double targetTicksPerSecond = (targetRPM * TICKS_PER_REV) / 60.0;

        motor.setVelocity(targetTicksPerSecond);
    }


    public void feed(boolean a) {
        servo.setPosition(a ? 0.0 : 0.35);
    }
}


