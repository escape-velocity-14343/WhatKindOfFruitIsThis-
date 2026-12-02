package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

@TeleOp(name = "VisionTest2")
public class VisionTest2 extends LinearOpMode {
    VisionSubsystem vision = new VisionSubsystem(hardwareMap, new PinpointSubsystem(hardwareMap), telemetry);

    @Override
    public void runOpMode() {
        telemetry.addData("redHiveState", vision.aprilTag.redHiveState);
        telemetry.update();
    }
}
