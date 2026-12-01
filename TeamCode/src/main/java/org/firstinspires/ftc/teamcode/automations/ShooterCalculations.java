package org.firstinspires.ftc.teamcode.automations;

import com.seattlesolvers.solverslib.util.InterpLUT;

public class ShooterCalculations {
    private static final InterpLUT speedILUT = new InterpLUT();

    public static double getSpeed(double dist) {
        return speedILUT.get(dist);
    }

    static {
        // X MUST BE INCREASING ORDER WHEN ADDING
        // otherwise it literally crashes the entire robot with no error message so dont do it
        speedILUT.add(30, 1250);
        speedILUT.add(40, 1350);
        speedILUT.add(50, 1450);
        speedILUT.add(60, 1550);
        speedILUT.add(67, 1550);
        speedILUT.add(70, 1600);
        speedILUT.add(80, 1650);
        speedILUT.add(90, 1750);
        speedILUT.createLUT();
    }
}
