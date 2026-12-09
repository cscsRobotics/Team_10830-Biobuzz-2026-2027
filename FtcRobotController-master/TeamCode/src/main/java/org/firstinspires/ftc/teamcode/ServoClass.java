package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;



public class ServoClass {

    Servo blockServo;

    public void init(HardwareMap hardwareMap) {

        blockServo = hardwareMap.get(Servo.class, "block_servo");

    }

}


