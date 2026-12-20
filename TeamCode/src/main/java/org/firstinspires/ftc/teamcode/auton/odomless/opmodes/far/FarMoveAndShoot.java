package org.firstinspires.ftc.teamcode.auton.odomless.opmodes.far;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.auton.odomless.runners.far.FarMoveAndShootRunner;

@Autonomous(name = "ColorAgnostic Far Move and Shoot", group = "MoveAndShoot")
public class FarMoveAndShoot extends LinearOpMode {
	@Override
	public void runOpMode() throws InterruptedException {
		new FarMoveAndShootRunner().run(this);
	}
}
