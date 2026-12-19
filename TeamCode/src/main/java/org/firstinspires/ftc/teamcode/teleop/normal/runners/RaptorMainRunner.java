/* RaptorMain - Main TeleOp OpMode for Raptor Series Bots

List of Controls

DRIVER A
	LEFT STICK (Y) - Move forward (+) and backward (-)
	LEFT STICK (X) - Strafe right (+) and left (-)
	RIGHT STICK (X) - Turn clockwise (+) and counterclockwise (-)

	X - Enable/disable verbose mode
	B - Globally cancel all macros

DRIVER B
	RIGHT TRIGGER - Run intake/transfer forwards
	LEFT TRIGGER - Run intake/transfer in reverse

	DPAD UP - Increase shooter preset velocity
	DPAD DOWN - Decrease shooter preset velocity
	DPAD RIGHT - Increase shooter velocity (+30 ticks/sec)
	DPAD LEFT - Decrease shooter velocity (-30 ticks/sec)

	A - Enable/disable shooter
	Y - Toggle shooter direction (Forward / Reverse)
	X - Execute shooting sequence macro
	B - Globally cancel all macros
 */

package org.firstinspires.ftc.teamcode.teleop.normal.runners;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.robot.ActionableRaptorRobot;

import lib8812.common.robot.IRobot;
import lib8812.common.teleop.ITeleOpRunner;

@Config
public class RaptorMainRunner extends ITeleOpRunner {
	public RaptorMainRunner(boolean blueTeam) {
		bot = new ActionableRaptorRobot(blueTeam);
		shooterTargetVelo = bot.SHOOTER_VELO_FOR_MID_SHOT;
	}

	final ActionableRaptorRobot bot;

	boolean shooterEnabled = false;
	boolean shooterReversed = false;
	boolean verbose = false;

	double shooterTargetVelo;

	void toggleShooterEnabled() {
		shooterEnabled = !shooterEnabled;
		if (!shooterEnabled) {
			bot.driverControl.setShooterOff();
		}
	}

	void toggleShooterDirection() {
		shooterReversed = !shooterReversed;
	}

	void runShooter() {
		if (!shooterEnabled) {
			bot.driverControl.setShooterOff();
			return;
		}

		double effectiveVelo = shooterReversed ? -shooterTargetVelo : shooterTargetVelo;
		bot.driverControl.setShooterVelocity(effectiveVelo);
	}

	void incrementVeloPreset() {
		double absVelo = Math.abs(shooterTargetVelo);
		for (int i = 0; i < bot.SHOOTER_VELO_PRESETS.length - 1; i++) {
			if (absVelo <= bot.SHOOTER_VELO_PRESETS[i]) {
				shooterTargetVelo = bot.SHOOTER_VELO_PRESETS[i + 1];
				return;
			}
		}

		shooterTargetVelo = bot.SHOOTER_VELO_PRESETS[bot.SHOOTER_VELO_PRESETS.length - 1];
	}

	void decrementVeloPreset() {
		double absVelo = Math.abs(shooterTargetVelo);
		for (int i = bot.SHOOTER_VELO_PRESETS.length - 2; i >= 0; i--) {
			if (absVelo >= bot.SHOOTER_VELO_PRESETS[i + 1]) {
				shooterTargetVelo = bot.SHOOTER_VELO_PRESETS[i];
				return;
			}
		}

		shooterTargetVelo = bot.SHOOTER_VELO_PRESETS[0];
	}

	@Override
	protected void internalRun() {
		Runnable cancelMacros = () -> {
			actions.clear();
			bot.releaseAllDevices();
		};

		// GAMEPAD 1 ------------------------------------------------------------------------------------

		keybinder.bind("b").of(gamepad1).to(cancelMacros);
		keybinder.bind("x").of(gamepad1).to(() -> verbose = !verbose);

		// GAMEPAD 2 ------------------------------------------------------------------------------------

		keybinder.bind("dpad_up").of(gamepad2).to(this::incrementVeloPreset);
		keybinder.bind("dpad_down").of(gamepad2).to(this::decrementVeloPreset);

		keybinder.bind("a").of(gamepad2).to(this::toggleShooterEnabled);
		keybinder.bind("y").of(gamepad2).to(this::toggleShooterDirection);
		keybinder.bind("b").of(gamepad2).to(cancelMacros);
		keybinder.bind("x").of(gamepad2).to(() -> {
			double effectiveVelo = shooterReversed ? -shooterTargetVelo : shooterTargetVelo;
			actions.scheduleAll(bot.shootThree(effectiveVelo));
		});

		keybinder.bind("dpad_left").of(gamepad2).to(() -> shooterTargetVelo = Math.max(0, shooterTargetVelo - 30));
		keybinder.bind("dpad_right").of(gamepad2).to(() -> shooterTargetVelo += 30);

		while (opModeIsActive()) {
			/* DRIVE CONTROL */

			Vector2d linearVel = new Vector2d(-gamepad1.inner.left_stick_y, -gamepad1.inner.left_stick_x);
			double angVel = -gamepad1.inner.right_stick_x;

			bot.driverControl.applyDrivePower(linearVel.x, linearVel.y, angVel);

			/* END DRIVE CONTROL */

			/* INTAKE / TRANSFER MOTOR CONTROL (Reversible via triggers) */
			bot.driverControl.setIntakePower(gamepad2.inner.right_trigger - gamepad2.inner.left_trigger);

			runShooter();

			bot.drive.localizer.update();

			keybinder.executeActions();
			actions.execute();

			if (verbose) {
				telemetry.addData(
						"wheels",
						"rightFront (%.2f) leftFront (%.2f) rightBack (%.2f) leftBack (%.2f)",
						bot.rightFront.getPower(),
						bot.leftFront.getPower(),
						bot.rightBack.getPower(),
						bot.leftBack.getPower()
				);

				telemetry.addData("linearVel set", "x (%.2f) y (%.2f)", linearVel.x, linearVel.y);
				telemetry.addData("angVel set", "%.2f", angVel);
			}

			double intakePower = bot.intake.getPower();
			telemetry.addData(
					"intake/transfer",
					"power (%.2f) [%s]",
					intakePower,
					intakePower > 0 ? "FORWARD" : (intakePower < 0 ? "REVERSE" : "OFF")
			);

			double effectiveTargetVelo = shooterReversed ? -shooterTargetVelo : shooterTargetVelo;
			double currentVelo = bot.shooter.getVelocity();

			if (shooterEnabled) {
				double error = Math.abs(currentVelo - effectiveTargetVelo);
				boolean canShoot = error <= 20;

				telemetry.addData(
						"shooter",
						"target velo (%.2f) actual velo (%.2f) dir (%s) shot type (%s) %s",
						effectiveTargetVelo,
						currentVelo,
						shooterReversed ? "REVERSE" : "FORWARD",
						bot.getShooterVelocityPresetLabel(shooterTargetVelo),
						canShoot ? "READY TO SHOOT" : ""
				);
			} else {
				telemetry.addData(
						"shooter",
						"DISABLED | target velo (%.2f) actual velo (%.2f) dir (%s) shot type (%s)",
						effectiveTargetVelo,
						currentVelo,
						shooterReversed ? "REVERSE" : "FORWARD",
						bot.getShooterVelocityPresetLabel(shooterTargetVelo)
				);
			}

			Pose2d botPose = bot.drive.localizer.getPose();
			telemetry.addData("current position", "x: %.2f in, y: %.2f in, heading: %.2f deg", botPose.position.x, botPose.position.y, Math.toDegrees(botPose.heading.toDouble()));

			telemetry.update();
		}
	}

	@Override
	protected IRobot getBot() {
		return bot;
	}
}
