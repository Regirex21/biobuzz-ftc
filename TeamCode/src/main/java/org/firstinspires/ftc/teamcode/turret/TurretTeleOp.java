package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Arrays;
import java.util.List;

/**
 * Torreta con tracking de AprilTag (Limelight 3A) y limites por cables.
 * Todos los valores se ajustan en TurretConfig.java, no aqui.
 *
 * Gamepad 1 (chasis mecanum):
 *   Stick izquierdo = avanzar y moverse de lado
 *   Stick derecho   = girar
 *   R1 (mantener)   = modo lento
 *
 * Gamepad 2 en INIT:
 *   Dpad izquierda = alianza AZUL (tags de BLUE_TAG_IDS)
 *   Dpad derecha   = alianza ROJA (tags de RED_TAG_IDS)
 *
 * Gamepad 2 en el partido (control de PlayStation):
 *   Equis (X)     = tracking automatico
 *   Circulo (O)   = control manual (stick derecho)
 *   Cuadrado      = regresar al frente
 *
 * IMPORTANTE: al dar INIT la torreta debe estar al frente y con los cables sin torcer.
 */
@TeleOp(name = "Torreta + Chasis", group = "Turret")
public class TurretTeleOp extends LinearOpMode {

    // =====================================================================
    // 1. VARIABLES
    // =====================================================================

    private DcMotorEx turretMotor;
    private DcMotor leftFront, leftBack, rightFront, rightBack;
    private Limelight3A limelight;

    private double ticksPerDegree;      // se calcula en init con los valores de TurretConfig
    private double targetDegrees = 0;   // a donde quiere ir la torreta
    private boolean autoAim = true;     // true = tracking, false = manual
    private boolean isBlue = true;      // alianza: true = azul, false = roja

    private boolean seesTag = false;
    private int tagsSeen = 0;           // cuantos tags de la hive ve ahorita
    private int lockedTagId = -1;       // el tag que esta siguiendo (-1 = ninguno)
    private String rawTagsText = "ninguno"; // diagnostico: todo lo que ve la camara, sin filtros
    private double lastFrameTimestamp = -1;  // para saber si la camara mando una foto nueva
    private boolean newCameraFrame = false;  // true solo en el loop en que llega una foto nueva

    // Diagnostico de la camara
    private final ElapsedTime fpsTimer = new ElapsedTime();
    private int framesThisSecond = 0;
    private int cameraFps = 0;          // fotos nuevas por segundo que llegan al robot
    private int tagLosses = 0;          // cuantas veces dejo de ver los tags
    private boolean settled = false;         // true = ya llego y esta detenida
    private double lastPower = 0;            // potencia del loop anterior (para la rampa)

    // Proteccion contra atascos
    private final ElapsedTime stallTimer = new ElapsedTime();  // cuanto lleva empujando sin moverse
    private final ElapsedTime restTimer = new ElapsedTime();   // descanso despues de un atasco
    private int stallCount = 0;
    private double tagTx = 0;           // grados del tag seguido respecto a la camara

    private double cameraLatencySec = 0; // que tan viejo es el dato de la camara (segundos)
    private List<LynxModule> hubs;      // Control Hub (y Expansion Hub si hay)

    // Para el control
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;          // duracion del ultimo loop (para telemetria)
    private double integralSum = 0;     // error acumulado (para KI)
    private double lastError = 0;

    // =====================================================================
    // 2. PROGRAMA PRINCIPAL
    // =====================================================================

    @Override
    public void runOpMode() {
        initHubs();
        initDrive();
        initTurret();
        initCamera();

        chooseAlliance(); // se queda aqui hasta que den START
        loopTimer.reset();

        while (opModeIsActive()) {
            clearHubCache();        // lee todos los sensores de una vez (loop mas rapido)
            drive();
            readButtons();
            readCamera();

            if (autoAim) {
                trackTag();
            } else {
                manualControl();
            }

            updateTurret();
            showTelemetry();
        }

        stopDrive();
        turretMotor.setPower(0);
        limelight.stop();
    }

    // =====================================================================
    // 3. INICIALIZACION
    // =====================================================================

    /**
     * Bulk reading: el Control Hub manda todos los encoders en una sola lectura
     * en lugar de una por cada getCurrentPosition(). Hace el loop mucho mas rapido.
     */
    private void initHubs() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    private void clearHubCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    private void initDrive() {
        leftFront = initDriveMotor(TurretConfig.LEFT_FRONT_NAME, TurretConfig.REVERSE_LEFT_FRONT);
        leftBack = initDriveMotor(TurretConfig.LEFT_BACK_NAME, TurretConfig.REVERSE_LEFT_BACK);
        rightFront = initDriveMotor(TurretConfig.RIGHT_FRONT_NAME, TurretConfig.REVERSE_RIGHT_FRONT);
        rightBack = initDriveMotor(TurretConfig.RIGHT_BACK_NAME, TurretConfig.REVERSE_RIGHT_BACK);
    }

    private DcMotor initDriveMotor(String name, boolean reverse) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return motor;
    }

    private void initTurret() {
        turretMotor = hardwareMap.get(DcMotorEx.class, TurretConfig.MOTOR_NAME);

        if (TurretConfig.REVERSE_MOTOR) {
            turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        ticksPerDegree = TurretConfig.TICKS_PER_MOTOR_REV * TurretConfig.GEAR_RATIO / 360.0;
    }

    private void initCamera() {
        limelight = hardwareMap.get(Limelight3A.class, TurretConfig.CAMERA_NAME);
        limelight.pipelineSwitch(TurretConfig.PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    /** Durante INIT: elegir alianza con el dpad del gamepad 2. */
    private void chooseAlliance() {
        while (opModeInInit()) {
            if (gamepad2.dpad_left) isBlue = true;
            if (gamepad2.dpad_right) isBlue = false;

            telemetry.addLine("Torreta al frente y cables sin torcer");
            telemetry.addLine("Gamepad 2: dpad izq = AZUL, dpad der = ROJA");
            telemetry.addData("Alianza", isBlue ? "AZUL" : "ROJA");
            telemetry.addData("Tags que sigue", Arrays.toString(ourTagIds()));
            telemetry.update();
        }
    }

    // =====================================================================
    // CHASIS MECANUM (gamepad 1)
    // =====================================================================

    /** Manejo mecanum relativo al robot. */
    private void drive() {
        double forward = -gamepad1.left_stick_y;     // adelante / atras
        double strafe = gamepad1.left_stick_x;       // izquierda / derecha
        double turn = gamepad1.right_stick_x;        // girar

        double lf = forward + strafe + turn;
        double lb = forward - strafe + turn;
        double rf = forward - strafe - turn;
        double rb = forward + strafe - turn;

        // Si alguna pasa de 1, se reducen todas igual para no perder la direccion
        double biggest = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(lb)),
                                                Math.max(Math.abs(rf), Math.abs(rb))));

        double speed = gamepad1.right_bumper ? TurretConfig.DRIVE_SLOW_POWER : TurretConfig.DRIVE_MAX_POWER;

        leftFront.setPower(lf / biggest * speed);
        leftBack.setPower(lb / biggest * speed);
        rightFront.setPower(rf / biggest * speed);
        rightBack.setPower(rb / biggest * speed);
    }

    private void stopDrive() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
    }

    // =====================================================================
    // 4. ENTRADAS (gamepad y camara)
    // =====================================================================

    private void readButtons() {
        if (gamepad2.cross) autoAim = true;     // Equis: automatico
        if (gamepad2.circle) autoAim = false;   // Circulo: manual
        if (gamepad2.square) {                  // Cuadrado: regresar al frente
            autoAim = false;
            targetDegrees = 0; // regresa al frente y desenreda cables
        }
    }

    /**
     * Actualiza seesTag y tagTx con lo que ve la Limelight.
     *
     * Se engancha a UN solo tag de la hive y lo sigue mientras lo vea. Asi funciona
     * igual si ve 1 tag o 4: no depende de cuantos aparezcan o desaparezcan.
     *  - Si el tag enganchado sigue a la vista, lo sigue usando.
     *  - Si otro tag se ve mucho mas grande (mas de frente), cambia a ese.
     *  - Si pierde el tag enganchado, se engancha al mas grande que vea.
     */
    private void readCamera() {
        boolean sawTagBefore = seesTag;
        newCameraFrame = false;

        LLResult result = limelight.getLatestResult();
        if (result == null) {
            markNoTags("sin datos de la camara");
            return;
        }
        if (result.getStaleness() > TurretConfig.MAX_DATA_AGE_MS) {
            markNoTags("datos viejos (" + result.getStaleness() + " ms)");
            return;
        }

        // El loop (7 ms) es mas rapido que la camara: muchas veces es la misma foto.
        // Cada foto se procesa una sola vez; mientras no llegue otra, se mantiene lo anterior.
        if (result.getTimestamp() == lastFrameTimestamp) return;
        lastFrameTimestamp = result.getTimestamp();
        newCameraFrame = true;
        countFrame();

        if (!result.isValid()) {
            markNoTags("ninguno");
            return;
        }

        seesTag = false;
        tagsSeen = 0;
        rawTagsText = describeTags(result.getFiducialResults());

        // Tiempo total desde que la camara tomo la foto hasta ahora
        double latencyMs = result.getCaptureLatency() + result.getTargetingLatency()
                + result.getStaleness();
        cameraLatencySec = latencyMs / 1000.0;

        LLResultTypes.FiducialResult lockedTag = null;   // el que veniamos siguiendo
        LLResultTypes.FiducialResult biggestTag = null;  // el mas grande de esta foto

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        for (LLResultTypes.FiducialResult tag : tags) {
            if (!isOurAllianceTag(tag.getFiducialId())) continue;
            if (tag.getTargetArea() < TurretConfig.MIN_TAG_AREA) continue;

            tagsSeen++;
            if (tag.getFiducialId() == lockedTagId) lockedTag = tag;
            if (biggestTag == null || tag.getTargetArea() > biggestTag.getTargetArea()) {
                biggestTag = tag;
            }
        }

        if (biggestTag == null) {   // no ve ningun tag util
            if (sawTagBefore) tagLosses++;
            return;
        }

        LLResultTypes.FiducialResult chosen = chooseTag(lockedTag, biggestTag);
        boolean switchedTag = chosen.getFiducialId() != lockedTagId;
        lockedTagId = chosen.getFiducialId();

        double rawTx = chosen.getTargetXDegrees();

        // Filtro: mezcla la lectura nueva con la anterior para quitar ruido.
        // Si acaba de encontrar o cambiar de tag, usa la lectura nueva directo.
        if (sawTagBefore && !switchedTag) {
            tagTx = TurretConfig.TX_SMOOTHING * tagTx + (1 - TurretConfig.TX_SMOOTHING) * rawTx;
        } else {
            tagTx = rawTx;
        }
        seesTag = true;
    }

    /** Cuenta cuantas fotos nuevas llegan por segundo. */
    private void countFrame() {
        framesThisSecond++;
        if (fpsTimer.seconds() >= 1.0) {
            cameraFps = framesThisSecond;
            framesThisSecond = 0;
            fpsTimer.reset();
        }
    }

    private void markNoTags(String reason) {
        if (seesTag) tagLosses++;
        seesTag = false;
        tagsSeen = 0;
        rawTagsText = reason;
    }

    /** Diagnostico: "ID(area%)" de cada tag que ve la camara, antes de filtrar. */
    private String describeTags(List<LLResultTypes.FiducialResult> tags) {
        if (tags.isEmpty()) return "ninguno";
        StringBuilder text = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : tags) {
            text.append(tag.getFiducialId())
                .append("(").append(String.format("%.3f", tag.getTargetArea())).append("%) ");
        }
        return text.toString();
    }

    /** Decide si seguir con el tag enganchado o cambiar al mas grande. */
    private LLResultTypes.FiducialResult chooseTag(LLResultTypes.FiducialResult lockedTag,
                                                   LLResultTypes.FiducialResult biggestTag) {
        if (lockedTag == null) return biggestTag; // perdio el suyo: engancharse al mas grande

        boolean otherIsMuchBigger =
                biggestTag.getTargetArea() > lockedTag.getTargetArea() * TurretConfig.TAG_SWITCH_RATIO;
        return otherIsMuchBigger ? biggestTag : lockedTag;
    }

    /** Los IDs que sigue nuestra alianza. */
    private int[] ourTagIds() {
        return isBlue ? TurretConfig.BLUE_TAG_IDS : TurretConfig.RED_TAG_IDS;
    }

    /** true si el ID es uno de los 4 tags de nuestra hive. */
    private boolean isOurAllianceTag(int id) {
        for (int ourId : ourTagIds()) {
            if (id == ourId) return true;
        }
        return false;
    }

    // =====================================================================
    // 5. MODOS (automatico y manual)
    // =====================================================================

    /**
     * Tracking automatico con la camara:
     *  - Si ve los tags, apunta hacia ellos.
     *  - Si no los ve, se queda donde esta.
     */
    private void trackTag() {
        if (!seesTag) return;

        // Solo recalcular cuando llega una foto nueva; entre fotos el objetivo no cambia
        if (!newCameraFrame) return;

        // La camara ve con retraso: calcular donde estaba la torreta al tomar la foto
        double angleWhenPhotoTaken = getAngle();
        if (TurretConfig.LATENCY_COMPENSATION) {
            angleWhenPhotoTaken -= getVelocity() * cameraLatencySec;
        }

        double direction = angleWhenPhotoTaken + TurretConfig.TX_SIGN * tagTx;

        // Si ya esta casi centrada, no mover: evita vibrar por el ruido de la camara
        if (Math.abs(tagTx) > TurretConfig.TX_DEADBAND_DEGREES) {
            aimAt(direction);
        }
    }

    /** El stick mueve el objetivo. En los limites se detiene. */
    private void manualControl() {
        double delta = -gamepad2.right_stick_x * TurretConfig.MANUAL_DEGREES_PER_LOOP;
        targetDegrees = Range.clip(targetDegrees + delta,
                TurretConfig.MIN_DEGREES, TurretConfig.MAX_DEGREES);
    }

    // =====================================================================
    // 6. TORRETA (angulo, limites y control del motor)
    // =====================================================================

    /** Angulo actual en grados. Cuenta vueltas, puede pasar de 360. */
    private double getAngle() {
        return turretMotor.getCurrentPosition() / ticksPerDegree;
    }

    /** Velocidad actual en grados por segundo (la calcula el Control Hub). */
    private double getVelocity() {
        return turretMotor.getVelocity() / ticksPerDegree;
    }

    /**
     * Apunta a una direccion por el camino mas corto.
     * Si ese camino se pasa del limite de los cables, da la vuelta por el otro lado.
     */
    private void aimAt(double directionDegrees) {
        double current = getAngle();

        // Mismo punto, expresado lo mas cerca posible del angulo actual
        double target = current + wrapTo180(directionDegrees - current);

        // Si se pasa del limite, ir por el otro lado
        if (target > TurretConfig.MAX_DEGREES) target -= 360;
        if (target < TurretConfig.MIN_DEGREES) target += 360;

        targetDegrees = Range.clip(target, TurretConfig.MIN_DEGREES, TurretConfig.MAX_DEGREES);
    }

    /** Calcula la potencia y la manda al motor. Una vez por loop. */
    private void updateTurret() {
        double angle = getAngle();
        double error = targetDegrees - angle;
        double dt = loopTimer.seconds();
        loopTimer.reset();
        loopMs = dt * 1000;

        updateIntegral(error, dt);

        // Con histeresis: se detiene al entrar en TOLERANCE y no arranca de nuevo
        // hasta que el error pase de RESTART. Asi no tiembla prendiendo y apagando.
        if (Math.abs(error) <= TurretConfig.TOLERANCE_DEGREES) settled = true;
        if (Math.abs(error) > TurretConfig.RESTART_DEGREES) settled = false;

        double power = 0;
        if (!settled) {
            double p = TurretConfig.KP * error;                 // proporcional al error
            double i = TurretConfig.KI * integralSum;           // crece si se queda atorada
            double d = -TurretConfig.KD * getVelocity();        // frena segun la velocidad
            double s = Math.signum(error) * TurretConfig.KS;    // vence la friccion
            power = p + i + d + s;
        }
        power = Range.clip(power, -TurretConfig.MAX_POWER, TurretConfig.MAX_POWER);

        // Rampa: la potencia cambia poco a poco, sin tirones al arrancar, frenar o cambiar de lado
        double maxChange = TurretConfig.POWER_RAMP_PER_LOOP;
        power = Range.clip(power, lastPower - maxChange, lastPower + maxChange);

        power = protectFromStall(power);

        // Seguridad: nunca empujar fuera de los limites (esto si es inmediato)
        if (angle >= TurretConfig.MAX_DEGREES && power > 0) power = 0;
        if (angle <= TurretConfig.MIN_DEGREES && power < 0) power = 0;

        turretMotor.setPower(power);
        lastPower = power;
    }

    /**
     * Si el motor empuja pero la torreta no se mueve, esta atorada: gasta mucha
     * bateria sin hacer nada. En ese caso corta la potencia un momento.
     */
    private double protectFromStall(double power) {
        if (restTimer.milliseconds() < TurretConfig.STALL_REST_MS) {
            integralSum = 0;
            return 0;   // descansando despues de un atasco
        }

        boolean pushing = Math.abs(power) > TurretConfig.STALL_MIN_POWER;
        boolean notMoving = Math.abs(getVelocity()) < TurretConfig.STALL_MAX_VELOCITY;
        if (!(pushing && notMoving)) {
            stallTimer.reset();
            return power;
        }

        if (stallTimer.milliseconds() > TurretConfig.STALL_TIME_MS) {
            stallCount++;
            stallTimer.reset();
            restTimer.reset();
            integralSum = 0;
            return 0;
        }
        return power;
    }

    /**
     * Acumula el error solo cuando ya esta cerca del objetivo.
     * Se reinicia al llegar, al alejarse o si se pasa del objetivo.
     */
    private void updateIntegral(double error, double dt) {
        boolean nearTarget = Math.abs(error) < TurretConfig.I_ZONE_DEGREES;
        boolean arrived = Math.abs(error) <= TurretConfig.TOLERANCE_DEGREES;
        boolean crossedTarget = Math.signum(error) != Math.signum(lastError);
        lastError = error;

        if (!nearTarget || arrived || crossedTarget) {
            integralSum = 0;
            return;
        }

        integralSum += error * dt;

        // Tope para que no acumule de mas
        double maxSum = TurretConfig.MAX_I_POWER / TurretConfig.KI;
        integralSum = Range.clip(integralSum, -maxSum, maxSum);
    }

    private boolean atTarget() {
        return Math.abs(targetDegrees - getAngle()) <= TurretConfig.TOLERANCE_DEGREES;
    }

    /** Convierte cualquier angulo al rango de -180 a 180. */
    private static double wrapTo180(double degrees) {
        double wrapped = degrees % 360;
        if (wrapped > 180) wrapped -= 360;
        if (wrapped < -180) wrapped += 360;
        return wrapped;
    }

    // =====================================================================
    // 7. TELEMETRIA
    // =====================================================================

    private void showTelemetry() {
        telemetry.addData("Alianza", isBlue ? "AZUL" : "ROJA");
        telemetry.addData("Modo", autoAim ? "AUTO" : "MANUAL");
        telemetry.addData("FPS camara", cameraFps);
        telemetry.addData("Veces que perdio los tags", tagLosses);
        telemetry.addData("Apuntando con", seesTag ? "CAMARA" : "SIN TAGS (quieta)");
        telemetry.addData("Camara ve (ID y area)", rawTagsText);
        telemetry.addData("Tags de mi alianza", tagsSeen);
        telemetry.addData("Siguiendo tag", lockedTagId);
        telemetry.addData("Tag tx", "%.1f", tagTx);
        telemetry.addData("Angulo", "%.1f", getAngle());
        telemetry.addData("Objetivo", "%.1f", targetDegrees);
        telemetry.addData("Error", "%.1f", targetDegrees - getAngle());
        telemetry.addData("Velocidad", "%.0f grados/s", getVelocity());
        telemetry.addData("Potencia", "%.2f", turretMotor.getPower());
        telemetry.addData("Corriente torreta", "%.1f A", turretMotor.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Atascos", stallCount);
        telemetry.addData("En objetivo", atTarget());
        telemetry.addData("Latencia camara", "%.0f ms", cameraLatencySec * 1000);
        telemetry.addData("Loop", "%.0f ms", loopMs);
        telemetry.update();
    }
}
