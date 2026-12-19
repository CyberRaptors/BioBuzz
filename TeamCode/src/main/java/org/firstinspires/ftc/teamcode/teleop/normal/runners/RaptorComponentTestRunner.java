package org.firstinspires.ftc.teamcode.teleop.normal.runners;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.robot.RaptorRobot;
import lib8812.common.robot.IRobot;
import lib8812.common.teleop.ITeleOpRunner;

public class RaptorComponentTestRunner extends ITeleOpRunner {
    private final RaptorRobot robot;

    public RaptorComponentTestRunner(RaptorRobot robot, LinearOpMode opMode) {
        super();
        this.robot = robot;
    }

    @Override
    protected void internalRun() {
        // Drive base test
        telemetry.addLine("Testing drive base...");
        telemetry.update();
        robot.driverControl.applyDrivePower(0.5, 0.5, 0.5);
        sleep(5000);
        robot.driverControl.applyDrivePower(0, 0, 0);
        telemetry.addLine("Drive base test complete.");
        telemetry.update();

        // Intake and transfer motor test
        telemetry.addLine("Testing intake and transfer motor (forward)...");
        telemetry.update();
        robot.driverControl.setIntakePower(1.0);
        sleep(3000);
        telemetry.addLine("Testing intake and transfer motor (reverse)...");
        telemetry.update();
        robot.driverControl.setIntakePower(-1.0);
        sleep(3000);
        robot.driverControl.setIntakePower(0);
        telemetry.addLine("Intake/Transfer motor test complete.");
        telemetry.update();

        // Shooter test
        telemetry.addLine("Testing shooter (forward)...");
        telemetry.update();
        robot.driverControl.setShooterVelocity(robot.SHOOTER_VELO_FOR_CLOSE_SHOT);
        ElapsedTime timer = new ElapsedTime();
        while(opMode.opModeIsActive() && timer.seconds() < 3.0) {
            telemetry.addData("Shooter Velo", robot.shooter.getVelocity());
            telemetry.update();
            sleep(50);
        }

        telemetry.addLine("Testing shooter (reverse)...");
        telemetry.update();
        robot.driverControl.setShooterVelocity(-robot.SHOOTER_VELO_FOR_CLOSE_SHOT);
        timer.reset();
        while(opMode.opModeIsActive() && timer.seconds() < 3.0) {
            telemetry.addData("Shooter Velo", robot.shooter.getVelocity());
            telemetry.update();
            sleep(50);
        }

        robot.driverControl.setShooterOff();
        telemetry.addLine("Shooter test complete.");
        telemetry.update();

        telemetry.addLine("All tests complete.");
        telemetry.update();
        sleep(2000);
    }

    @Override
    protected IRobot getBot() {
        return robot;
    }
}
