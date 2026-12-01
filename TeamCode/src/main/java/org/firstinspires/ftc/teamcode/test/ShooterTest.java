package org.firstinspires.ftc.teamcode.test;
//fix whatevers here for the stuff youre testing, all the pid constanats should be fine and 1700 tps is approx. max tps we need

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Shooter Test", group = "Linear Opmode")
@SuppressWarnings("unused")
public class ShooterTest extends LinearOpMode {

    static double KS=0.15;
    static double KV=0.00033;
    static double KP=0.0025;
    double shooterTargetTps=1700;
    private GamepadEx gamepad;

    @Override
    public void runOpMode() {
        gamepad=new GamepadEx(gamepad1);
        MotorEx motor = new MotorEx(hardwareMap, "TestMotor",Motor.GoBILDA.BARE);

        motor.setInverted(true);
        motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        motor.setRunMode(MotorEx.RunMode.RawPower);

        waitForStart();

        while (opModeIsActive()) {
            if(gamepad1.dpadUpWasPressed()){increaseKV();}
            if(gamepad1.dpadDownWasPressed()){decreaseKV();}
            if(gamepad1.dpadLeftWasPressed()){decreaseKP();}
            if(gamepad1.dpadRightWasPressed()){increaseKP();}


            double output = 0;
            output += KS * Math.signum(shooterTargetTps);
            output += KV * shooterTargetTps;
            output += KP * (shooterTargetTps-motor.getVelocity());
            output = Range.clip(output, -1.0, 1.0);
            motor.set(output);
            telemetry.addData("Velocity: ", motor.getVelocity());
            telemetry.addData("Error: ", motor.getVelocity()-shooterTargetTps);
            telemetry.addData("KV: ",KV*1000);
            telemetry.addData("KP: ",KP);
            telemetry.update();
        }
    }
    private void increaseKV(){
        KV+=0.00001;
    }
    private void decreaseKV(){
        KV-=0.00001;
    }
    private void decreaseKP(){
        KP-=0.001;
    }
    private void increaseKP(){KP+=0.001;}
}
