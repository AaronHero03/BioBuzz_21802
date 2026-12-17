package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Flower;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.RobotAutoAim;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utils.Clock;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.ConstantsPP;

@Autonomous(name = "AutoRojo48Pts", group = "Toluca")
public class AutoRojo48Pts extends OpMode {
    // --- SUBSISTEMAS ---
    private Hardware robot;
    private Shooter shooterSubsystem;
    private Turret turretSubsystem;
    private Intake intakeSubsystem;
    private RobotAutoAim poseCalibrator;

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final ElapsedTime initTimer = new ElapsedTime();
    private boolean poseInitialized = false;
    private Pose lastValidPose;
    private String currentPath = "INIT";

    private Command markPath(String name) {
        return Commands.instant(() -> currentPath = name);
    }

    // --- POSICIONES QUE USAMOS EN EL AUTONOMO ---
    private final Pose shooterPose = poseFactory.of(58, 8.9, 90);
    private final Pose control1 = poseFactory.of(37.28, 25.46, 0.0);
    private final Pose caminoGarden = poseFactory.of(7.5, 14, 270);
    private final Pose garden = poseFactory.of(7.5, 11.5, 270);
    private final Pose control2 = poseFactory.of(35.75, 24.57, 0);
    private final Pose caminoFlower1 = poseFactory.of(18, 47, 180);
    private final Pose flower1 = poseFactory.of(17.38, 47, 180);
    private final Pose control3 = poseFactory.of(29.47, 91.48, 0);
    private final Pose caminoFlower2 = poseFactory.of(47, 119, 90);
    private final Pose flower2 = poseFactory.of(47, 124, 90);
    private final Pose control4 = poseFactory.of(36.25, 123.22, 0);
    private final Pose park = poseFactory.of(10, 120, 0);

    // --- CAMINOS QUE VAMOS A USAR EN EL AUTONOMO ---
    private Path caminoGardenPath() {
        return curve(shooterPose, control1, caminoGarden).linear(shooterPose, caminoGarden);
    }

    private Path gardenPath() {
        return line(caminoGarden, garden).constant(garden);
    }

    private Path shooterPath() {
        return curve(garden, control2, shooterPose).linear(garden, shooterPose);
    }

    private Path caminoFlower1Path() {
        return line(shooterPose, caminoFlower1).linear(shooterPose, caminoFlower1);
    }

    private Path flower1Path() {
        return line(caminoFlower1, flower1).constant(flower1);
    }

    private Path caminoFlower2Path() {
        return curve(flower1, control3 ,caminoFlower2).linear(flower1, caminoFlower2);
    }

    private Path flower2Path() {
        return line(caminoFlower2, flower2).constant(flower2);
    }

    private Path parkPath() {
        return curve(flower2, control4, park).linear(flower2, park);
    }

    // --- SECUENCIA PRINCIPAL DEL AUTONOMO (construida en start() cuando todo ya está inicializado) ---
    private Command autoRoutine() {
        Command gardenCmd = race(
                parallel(follow(follower, gardenPath()),
                        intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.ON)),
                Clock.Espera(1000)
        );
        Command scoreCmd = parallel(
                follow(follower, shooterPath()),
                intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.OFF)
        );
        Command caminoFlower1Cmd = parallel(
                follow(follower, caminoFlower1Path()),
                intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.ON),Flower.FlowerDown()
        );
        Command flower1Cmd = race(parallel(
                follow(follower, flower1Path()),
                intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.ON)
        ), Clock.Espera(1800));
        Command caminoFlower2Cmd = parallel(
                follow(follower, caminoFlower2Path()),
                sequential(Clock.Espera((long) Constants.FLOWER_UP_DELAY_MS), Flower.FlowerUp()),
                turretSubsystem.setFixedAngleCommand(Constants.AUTO_FLOWER2_TURRET_DEG)
        );
        Command flower2Cmd = parallel(
                follow(follower, flower2Path()),
                intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.ON)
        );
        Command flower2AndShootCmd = sequential(
                Flower.FlowerDown(),
                markPath("Flower2"),
                flower2Cmd,
                markPath("Espera Flower2 (1500ms)"),
                Clock.Espera(1500),
                intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.OFF),
                markPath("Disparo 4 (Flower2)"),
                turretSubsystem.waitUntilAimedCommand(),
                shooterSubsystem.fireShotsCommand()
        );
        Command parkCmd = parallel(
                follow(follower, parkPath()),
                intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.OFF),
                sequential(Clock.Espera((long) Constants.FLOWER_UP_DELAY_MS), Flower.FlowerUp())
        );

        return sequential(
                markPath("Disparo 1 (Inicio)"),
                intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.OFF),
                turretSubsystem.waitUntilAimedCommand(),
                shooterSubsystem.fireShotsCommand(),
                markPath("CaminoGarden"),
                follow(follower, caminoGardenPath()),
                markPath("Garden"),
                gardenCmd,
                markPath("Espera Garden (1000ms)"),
                Clock.Espera(1000),
                markPath("Score (Regreso Shooter)"),
                scoreCmd,
                markPath("Disparo 2 (Score)"),
                turretSubsystem.waitUntilAimedCommand(),
                shooterSubsystem.fireShotsCommand(),
                markPath("CaminoFlower1"),
                caminoFlower1Cmd,
                markPath("Flower1"),
                flower1Cmd,
                Clock.Espera(2000),
                intakeSubsystem.setIntakeStateCommand(Intake.IntakeState.OFF),
                markPath("CaminoFlower2"),
                caminoFlower2Cmd,
                markPath("Disparo 3 (CaminoFlower2)"),
                turretSubsystem.waitUntilAimedCommand(),
                shooterSubsystem.fireShotsCommand(),
                flower2AndShootCmd,
                markPath("Park"),
                parkCmd,
                markPath("COMPLETADO")
        );
    }

    // --- INICIALIZAMOS EL PROGRAMA ---
    @Override
    public void init() {
        Scheduler.reset();
        PoseStorage.resetToDefault();

        robot = new Hardware();
        shooterSubsystem = new Shooter();
        turretSubsystem = new Turret();
        intakeSubsystem = new Intake();
        poseCalibrator = new RobotAutoAim();

        robot.init(hardwareMap);
        shooterSubsystem.init(robot);
        intakeSubsystem.init(robot);
        Flower.init(robot);

        // Crear Follower ANTES de inicializar Turret y poseCalibrator
        follower = ConstantsPP.create(hardwareMap);
        turretSubsystem.init(robot, follower);
        poseCalibrator.init(follower);

        turretSubsystem.zeroHere();
        turretSubsystem.setTarget(Constants.LOW_RED_X, Constants.LOW_RED_Y);
        turretSubsystem.setState(Turret.TurretState.AUTO_AIM);

        lastValidPose = shooterPose;
        poseInitialized = false;
        initTimer.reset();

        telemetry.addLine("Calibrando IMU de Pinpoint (espera 1s antes de PLAY)...");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (!poseInitialized && initTimer.milliseconds() >= 1000.0) {
            poseCalibrator.applyPoseReliably(shooterPose);
            poseInitialized = true;
        }

        if (poseInitialized) {
            follower.update();
            Pose p = follower.pose();
            if (!PoseStorage.isZeroPose(p)) {
                lastValidPose = p;
            }
            telemetry.addLine("LISTO - Intake, Torreta, Shooter y Follower");
            telemetry.addData("Pose inicial", "(%.2f, %.2f, %.1f°)",
                    p.x(), p.y(), Math.toDegrees(p.heading()));
        } else {
            telemetry.addLine("Calibrando IMU de Pinpoint (NO mover el robot)...");
            telemetry.addData("Tiempo", "%.1f / 1.0 s", initTimer.seconds());
        }
        telemetry.update();
    }

    // --- EMPEZAMOS CON LA RUTINA DEL AUTONOMO ---
    @Override
    public void start() {
        if (!poseInitialized || PoseStorage.isZeroPose(follower.pose())) {
            poseCalibrator.applyPoseReliably(shooterPose);
            poseInitialized = true;
        }
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        // --- ACTUALIZAMOS LA POSICION Y EJECUTAMOS EL RESTO DE LA RUTA ---
        follower.update();
        Pose currentPose = follower.pose();
        if (!PoseStorage.isZeroPose(currentPose)) {
            lastValidPose = currentPose;
        }

        Scheduler.execute();

        shooterSubsystem.update(Constants.SHOOTER_TARGET_TICKS_PER_SEC);
        if (!shooterSubsystem.isBusy()) {
            intakeSubsystem.update();
        }
        turretSubsystem.update();

        // --- INGRESAMOS DATOS EN LA TELEMETRIA ---
        telemetry.addData("Path Actual", currentPath);
        telemetry.addData("X", "%.2f", currentPose.x());
        telemetry.addData("Y", "%.2f", currentPose.y());
        telemetry.addData("Heading", "%.1f°", Math.toDegrees(currentPose.heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Turret Angle / Goal", "%.1f° / %.1f°",
                turretSubsystem.turretAngle, turretSubsystem.goalAngle);
        telemetry.addData("Shooter State", shooterSubsystem.shooterState);
        telemetry.addData("Intake State", intakeSubsystem.intakeState);
        telemetry.update();
    }

    @Override
    public void stop() {
        PoseStorage.saveAutoEndPose(lastValidPose, turretSubsystem.turretAngle);
        Scheduler.reset();
    }
}
