package org.firstinspires.ftc.teamcode;

import static android.provider.SyncStateContract.Helpers.update;
import static org.firstinspires.ftc.onbotjava.OnBotJavaManager.initialize;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem2;

import java.security.acl.Group;

@TeleOp(group="Test")
@Config
public class ShooterTest extends LinearOpMode {
    public static double power = 0.0;
    public ShooterSubsystem2 shooter;
    @Override
    public void runOpMode() throws InterruptedException{
        initialize();
        ShooterSubsystem2 shooter = new ShooterSubsystem2(hardwareMap);
        GamepadEx controller = new GamepadEx(gamepad1);
        //controller.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(new InstantCommand(() -> shooter.on_left()));
        waitForStart();
        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();
            shooter.setPower(power);
            //telemetry.addData("Left Current", shooter.get_left_current());
            telemetry.addData("Right Current", shooter.get_right_current());
            telemetry.update();
        }
    }
}
