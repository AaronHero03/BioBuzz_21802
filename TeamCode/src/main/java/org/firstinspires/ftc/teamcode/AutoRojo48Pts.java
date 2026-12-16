package org.firstinspires.ftc.teamcode;

import static android.os.SystemClock.sleep;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Curve;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Flower;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utils.Clock;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.ConstantsPP;

@Autonomous
public class AutoRojo48Pts extends OpMode {
    // --- LLAMAMOS LOS SUBSISTEMAS ---
    Hardware robot;
    Shooter Shooter;
    Turret Turret;
    Intake Intake;

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // --- POSICIONES QUE USAMOS EN EL AUTONOMO ---
    private final Pose shooter = poseFactory.of(57.8, 8.9, 90);
    private final Pose control1 = poseFactory.of(41.95, 21.02, 0.0);
    private final Pose caminoGarden = poseFactory.of(48, 48, 270);
    private final Pose garden = poseFactory.of(72, 48, 270);
    private final Pose control2 = poseFactory.of(35.75, 24.57,0);
    private final Pose caminoFlower1 = poseFactory.of(15.98, 47, 180);
    private final Pose flower1 = poseFactory.of(12.68, 47, 180);
    private final Pose caminoFlower2 = poseFactory.of(47, 125.5, 90);
    private final Pose flower2 = poseFactory.of(47, 128.8, 90);
    private final Pose control3 = poseFactory.of(36.25, 123.22, 0);
    private final Pose park = poseFactory.of(9, 123, 0);

    // --- CAMINOS QUE VAMOS A USAR EN EL AUTONOMO ---
    private Path CaminoGarden() {
        return curve(shooter, control1,caminoGarden).linear(shooter, caminoGarden);
    }
    private Path Garden(){
        return line(caminoGarden, garden).constant(garden);
    }
    private Path Shooter(){
        return curve(garden, control2, shooter).linear(garden, shooter);
    }
    private Path CaminoFlower1(){
        return line(shooter, caminoFlower1).linear(shooter, caminoFlower1);
    }
    private Path Flower1(){
        return line(caminoFlower1, flower1).constant(flower1);
    }
    private Path CaminoFlower2(){
        return line(flower1, caminoFlower2).linear(flower1, caminoFlower2);
    }
    private Path Flower2(){
        return line(caminoFlower2, flower2).constant(flower2);
    }
    private Path Park(){
        return curve(flower2, control3, park).linear(flower2, park);
    }

    // --- COMANDOS PARA EL AUTONOMO ESPECIALIZADOS ---
    Command Garden = parallel(follow(follower, Garden()), Intake.setIntakeState(Intake.intakeState.ON));
    Command Score = parallel(follow(follower, Shooter()), Intake.setIntakeState(Intake.intakeState.OFF));
    Command CaminoFlower1 = parallel(follow(follower, CaminoFlower1()), Flower.FlowerDown());
    Command CaminoFlower2 = parallel(follow(follower, CaminoFlower2()), Flower.FlowerUp(), Turret.setTarget(57.8,82.3));
    Command Flower1 = parallel(follow(follower, Flower1()), Intake.setIntakeState(Intake.intakeState.ON));
    Command Flower2 = parallel(follow(follower, Flower2()), Intake.setIntakeState(Intake.intakeState.ON));
    Command Park = parallel(follow(follower, Park()), Intake.setIntakeState(Intake.intakeState.OFF), Flower.FlowerUp());
    // --- SECUENCIA PRINCIPAL DEL AUTONOMO ---
    private Command autoRoutine() {
        return sequential(
                Shooter.fireShots(),
                follow(follower, CaminoGarden()),
                Garden,
                Clock.Espera(500),
                Score,
                Shooter.fireShots(),
                CaminoFlower1,
                Flower1,
                Intake.setIntakeState(Intake.intakeState.OFF),
                CaminoFlower2,
                Shooter.fireShots(),
                Flower.FlowerDown(),
                Flower2,
                Clock.Espera(1500),
                Shooter.fireShots(),
                Park
        );
    }

    // --- INICIALIZAMOS EL PROGRAMA ---
    @Override
    public void init() {
        Scheduler.reset();

        robot.init(hardwareMap);
        Shooter.init(robot);
        Turret.init(robot, follower);
        Intake.init(robot);

        Turret.setTarget(57.8,56.17);
        Turret.setState(org.firstinspires.ftc.teamcode.Subsystems.Turret.TurretState.AUTO_AIM);

        follower = ConstantsPP.create(hardwareMap);
        follower.setPose(shooter);
        follower.update();

        telemetry.addLine("Intake, Torreta, Shooter y Follower Listos");
    }

    // --- EMPEZAMOS CON LA RUTINA DEL AUTONOMO ---
    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        // --- ACTUALIZAMOS LA POSICION Y EJECUTAMOS EL RESTO DE LA RUTA ---
        Shooter.update(Constants.SHOOTER_TARGET_TICKS_PER_SEC);
        Intake.update();
        Turret.update();
        follower.update();
        Scheduler.execute();

        // --- INGRESAMOS DATOS EN LA TELEMETRIA ---
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop(){
        PoseStorage.saveAutoEndPose(follower.pose());
    }
}