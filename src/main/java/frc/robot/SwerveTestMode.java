package frc.robot;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveControlParameters;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Swerve checks that only run in TEST mode (pick "Test" in the Driver Station, then Enable).
 * PUT THE ROBOT ON BLOCKS FIRST. Hold a button to run a check; let go to stop.
 *
 *   A          All wheels point straight forward (checks encoder offsets)
 *   B          Wheels turn to the "spin" pose, an O / diamond (checks module positions)
 *   X          Spin slowly counterclockwise in place (the move that was fighting)
 *   Y          Drive slowly forward, robot-relative
 *   Back       All wheels angle 45 deg toward FRONT-LEFT, like "\" seen from above (checks steering isn't mirrored)
 *   D-pad up   Spin ONLY Front Left wheel forward
 *   D-pad right  Spin ONLY Front Right wheel forward
 *   D-pad down   Spin ONLY Back Right wheel forward
 *   D-pad left   Spin ONLY Back Left wheel forward
 *
 * The sticks still drive normally when no test button is held.
 * Watch "Test/Active" and "Test/Expect" on the dashboard; also see "Swerve/..." from Telemetry.
 */
public final class SwerveTestMode {
    private static final double TEST_DRIVE_MPS = 0.3;          // slow wheel speed for tests
    private static final double TEST_SPIN_RAD_PER_SEC = 0.5;   // ~29 deg/s

    // Module order matches TunerConstants.createDrivetrain()
    private static final int FL = 0, FR = 1, BL = 2, BR = 3;

    private static final String INSTRUCTIONS =
        "ON BLOCKS. Hold: A=wheels straight, B=spin pose, X=spin slowly CCW, Y=forward slowly, Back=wheels at 45 deg front-left (\\ from above), "
        + "D-pad up=FL only, right=FR only, down=BR only, left=BL only";

    private SwerveTestMode() {}

    public static void configure(CommandXboxController controller, CommandSwerveDrivetrain drivetrain) {
        SmartDashboard.putString("Test/Instructions", INSTRUCTIONS);
        show("none", "Hold a button (Test mode only)");

        Trigger test = RobotModeTriggers.test();

        bind(test.and(controller.a()), drivetrain, ModuleTestRequest.straight(),
            "A: wheels straight",
            "All 4 wheels point straight forward and line up. A wheel that's crooked = bad encoder offset for that module.");

        bind(test.and(controller.b()), drivetrain, ModuleTestRequest.spinPose(),
            "B: spin pose",
            "Wheels form an O / diamond around the center (each at 45 deg). Wheels making an X (pointing at the center) = steering is mirrored; run the Back test to see which modules.");

        bind(test.and(controller.x()), drivetrain,
            new SwerveRequest.RobotCentric()
                .withRotationalRate(TEST_SPIN_RAD_PER_SEC)
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage),
            "X: spin CCW slowly",
            "Viewed from above, robot turns counterclockwise smoothly. Check Swerve/<module>/Fighting: any 'true' module is the problem.");

        bind(test.and(controller.y()), drivetrain,
            new SwerveRequest.RobotCentric()
                .withVelocityX(TEST_DRIVE_MPS)
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage),
            "Y: forward slowly",
            "All 4 wheels point forward and roll toward the robot's front.");

        bind(test.and(controller.back()), drivetrain, ModuleTestRequest.pointFrontLeft45(),
            "Back: wheels 45 deg front-left",
            "Standing behind the robot looking down, every wheel should lean like \\ (front of wheel toward front-LEFT). "
            + "Any wheel leaning like / is MIRRORED: straight looks fine but spinning fights.");

        bind(test.and(controller.povUp()), drivetrain, ModuleTestRequest.single(FL),
            "D-pad up: FRONT LEFT only",
            "Only the FRONT LEFT wheel spins, rolling forward. If a different wheel moves, the IDs for FL are wrong.");
        bind(test.and(controller.povRight()), drivetrain, ModuleTestRequest.single(FR),
            "D-pad right: FRONT RIGHT only",
            "Only the FRONT RIGHT wheel spins, rolling forward. If a different wheel moves, the IDs for FR are wrong.");
        bind(test.and(controller.povDown()), drivetrain, ModuleTestRequest.single(BR),
            "D-pad down: BACK RIGHT only",
            "Only the BACK RIGHT wheel spins, rolling forward. If a different wheel moves, the IDs for BR are wrong.");
        bind(test.and(controller.povLeft()), drivetrain, ModuleTestRequest.single(BL),
            "D-pad left: BACK LEFT only",
            "Only the BACK LEFT wheel spins, rolling forward. If a different wheel moves, the IDs for BL are wrong.");
    }

    private static void bind(Trigger trigger, CommandSwerveDrivetrain drivetrain, SwerveRequest request,
                             String active, String expect) {
        trigger.whileTrue(
            drivetrain.applyRequest(() -> request)
                .beforeStarting(() -> show(active, expect))
                .finallyDo(() -> show("none", "Hold a button (Test mode only)"))
        );
    }

    private static void show(String active, String expect) {
        SmartDashboard.putString("Test/Active", active);
        SmartDashboard.putString("Test/Expect", expect);
    }

    /** Sends a fixed angle/speed to each module, bypassing the normal chassis math. */
    private static final class ModuleTestRequest implements SwerveRequest {
        private enum Mode { STRAIGHT, SPIN_POSE, SINGLE, FRONT_LEFT_45 }

        private final Mode mode;
        private final int onlyModule;
        private final SwerveModule.ModuleRequest moduleRequest = new SwerveModule.ModuleRequest()
            .withDriveRequest(DriveRequestType.OpenLoopVoltage);

        private ModuleTestRequest(Mode mode, int onlyModule) {
            this.mode = mode;
            this.onlyModule = onlyModule;
        }

        static ModuleTestRequest straight() { return new ModuleTestRequest(Mode.STRAIGHT, -1); }
        static ModuleTestRequest spinPose() { return new ModuleTestRequest(Mode.SPIN_POSE, -1); }
        static ModuleTestRequest pointFrontLeft45() { return new ModuleTestRequest(Mode.FRONT_LEFT_45, -1); }
        static ModuleTestRequest single(int module) { return new ModuleTestRequest(Mode.SINGLE, module); }

        @Override
        public StatusCode apply(SwerveControlParameters parameters, SwerveModule<?, ?, ?>... modules) {
            for (int i = 0; i < modules.length; ++i) {
                SwerveModuleState state = switch (mode) {
                    // Tangent to the circle around the robot center = the angle used when spinning CCW
                    case SPIN_POSE -> new SwerveModuleState(0,
                        parameters.moduleLocations[i].getAngle().plus(Rotation2d.fromDegrees(90)));
                    case SINGLE -> new SwerveModuleState(i == onlyModule ? TEST_DRIVE_MPS : 0, Rotation2d.kZero);
                    case STRAIGHT -> new SwerveModuleState(0, Rotation2d.kZero);
                    case FRONT_LEFT_45 -> new SwerveModuleState(0, Rotation2d.fromDegrees(45));
                };
                modules[i].apply(moduleRequest.withState(state));
            }
            return StatusCode.OK;
        }
    }
}
