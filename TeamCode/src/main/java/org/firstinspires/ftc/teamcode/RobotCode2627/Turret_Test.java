package org.firstinspires.ftc.teamcode.RobotCode2627;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp

public class Turret_Test extends OpMode{

    private DcMotorEx FlywheelLeft;
    private DcMotorEx FlywheelRight;

    double MotorGearRatio = 3;

    public void handle_gamepad(){
        if (gamepad1.a) {
            FlywheelLeft.setVelocity(500 * MotorGearRatio);
            FlywheelRight.setVelocity(500 * MotorGearRatio);
        } else if (gamepad1.b) {
            FlywheelLeft.setVelocity(2000 * MotorGearRatio);
            FlywheelRight.setVelocity(2000 * MotorGearRatio);
        } else if (gamepad1.y) {
            FlywheelLeft.setVelocity(1500 * MotorGearRatio);
            FlywheelLeft.setVelocity(1500 * MotorGearRatio);
        } else if (gamepad1.x) {
            FlywheelRight.setVelocity(1000 * MotorGearRatio);
            FlywheelRight.setVelocity(1000 * MotorGearRatio);
        } else if (gamepad1.dpad_down) {
            FlywheelRight.setVelocity(250 * MotorGearRatio);
            FlywheelRight.setVelocity(250 * MotorGearRatio);
        } else if (gamepad1.dpad_left) {
            FlywheelRight.setVelocity(750 * MotorGearRatio);
            FlywheelRight.setVelocity(750 * MotorGearRatio);
        } else if (gamepad1.dpad_up) {
            FlywheelRight.setVelocity(1250 * MotorGearRatio);
            FlywheelRight.setVelocity(1250 * MotorGearRatio);
        } else if (gamepad1.dpad_right) {
            FlywheelRight.setVelocity(1750 * MotorGearRatio);
            FlywheelRight.setVelocity(1750 * MotorGearRatio);

        }


    }

    @Override
    public void init() {
        FlywheelLeft = hardwareMap.get(DcMotorEx.class, "FlywheelLeft");
        FlywheelRight = hardwareMap.get(DcMotorEx.class, "FlywheelRight");
        FlywheelLeft.setDirection(DcMotorEx.Direction.FORWARD);
        FlywheelRight.setDirection(DcMotorEx.Direction.REVERSE);
        FlywheelLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FlywheelRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addLine("Joel stop looking at telemetry and get back to testing");
    }

    @Override
    public void loop() {
        handle_gamepad();
        telemetry.addData("Current Flywheel Velocity", FlywheelLeft.getVelocity());
    }


}

