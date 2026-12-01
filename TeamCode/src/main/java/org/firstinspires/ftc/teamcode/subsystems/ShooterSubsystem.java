package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.teamcode.tooling.HardwareMapNames;

//at begining of opmode stop and reset encodre and then run withut encoder -Arjun
public class ShooterSubsystem extends SubsystemBase{
    private final MotorEx turretMotor;
    private final MotorEx shooterMotor;
    private ShooterMotorState shooterMotorState;
    private TurretMotorState turretMotorState;

    public static final double SHOOTER_KS=0.15;
    public static final double SHOOTER_KV=0.00033;
    public static final double SHOOTER_KP=0.0025;

    public static final double SHOOTER_IDLE_POWER=0.2;

    public static final double TURRET_KP=0.0;
    public static final double TURRET_KD=0.0;
    public static final double TURRET_KS=0.0;
    private static final double TICKS_PER_REV=28.0;
    private static final double TURRET_GEAR_RATIO=30.0/90.0;
    private static final double TURRET_DEAD_ZONE_DEGREES=10.0;
    private static final double TURRET_MAX_DEGREES=360.0-TURRET_DEAD_ZONE_DEGREES;

    private double shooterTargetTps;
    private double turretTargetDegrees;

    private boolean SHOOTER_INVERTED=true;
    private boolean TURRET_INVERTED=false;


    private enum ShooterMotorState{
        ACTIVE,
        IDLE,
        UNPOWERED
    }
    private enum TurretMotorState{
        ACTIVE
    }

    public ShooterSubsystem(HardwareMap hardwareMap){
        shooterMotor=new MotorEx(hardwareMap, HardwareMapNames.SHOOTER_MOTOR,MotorEx.GoBILDA.BARE);
        shooterMotor.setRunMode(MotorEx.RunMode.RawPower);
        shooterMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setInverted(SHOOTER_INVERTED);

        turretMotor=new MotorEx(hardwareMap,HardwareMapNames.TURRET_MOTOR,MotorEx.GoBILDA.BARE);
        turretMotor.setRunMode(MotorEx.RunMode.RawPower);
        turretMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        turretMotor.setInverted(TURRET_INVERTED);//L/R

        shooterTargetTps=0;
        turretTargetDegrees=0;//may not b neeedded

    }
    @Override
    public void periodic(){
        if(shooterMotorState==ShooterMotorState.ACTIVE){
            double output = 0;
            output += SHOOTER_KS * Math.signum(shooterTargetTps);
            output += SHOOTER_KV * shooterTargetTps;
            output += SHOOTER_KP * getShooterError();
            output = Range.clip(output, -1.0, 1.0);
            shooterMotor.set(output);
        }
        else if(shooterMotorState==ShooterMotorState.IDLE){
            shooterMotor.set(SHOOTER_IDLE_POWER);
        }
        else if(shooterMotorState==ShooterMotorState.UNPOWERED){
            shooterMotor.set(0);
        }

        if(turretMotorState==TurretMotorState.ACTIVE){
            double output=0;
            output+=TURRET_KS*Math.signum(getTurretError());
            output+=TURRET_KP*getTurretError();//CHANGE SO TURRET DOESNT KILL ITSELF
            output-=TURRET_KD*getTurretDegreesPerSec();
            output=Range.clip(output,-1.0,1.0);
            turretMotor.set(output);
        }

    }
    public void setShooterTargetTps(double targetTps){this.shooterTargetTps=targetTps;}

    /**
     *
     * @param targetDegrees degrees (MUST BE <=360,>=0)
     */
    public void setTurretTargetDegrees(double targetDegrees){
        if(targetDegrees>=(TURRET_DEAD_ZONE_DEGREES/2)+TURRET_MAX_DEGREES){this.turretTargetDegrees=0;}
        else{this.turretTargetDegrees=Range.clip(targetDegrees,0,TURRET_MAX_DEGREES);}
    }
    public void setShooterMotorState(ShooterMotorState shooterMotorState){this.shooterMotorState=shooterMotorState;}
    public void setTurretMotorState(TurretMotorState turretMotorState){this.turretMotorState=turretMotorState;}
    private double ticksToDegrees(double ticks){return (ticks/TICKS_PER_REV)*TURRET_GEAR_RATIO*360.0;}
    private double getTurretMotorTicks(){return turretMotor.getCurrentPosition();}//add somethng?
    private double getShooterTps(){return shooterMotor.getVelocity();}
    private double getTurretDegrees(){return ticksToDegrees(getTurretMotorTicks());}
    private double getTurretDegreesPerSec(){return (turretMotor.getVelocity()/TICKS_PER_REV)*TURRET_GEAR_RATIO*360.0;}
    private double getShooterError(){return shooterTargetTps-getShooterTps();}
    private double getTurretError(){return turretTargetDegrees-getTurretDegrees();}//CHANGE SO TURRET DOESNT KILL ITSELF

}
