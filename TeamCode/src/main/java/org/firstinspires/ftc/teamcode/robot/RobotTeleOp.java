package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Arrays;
import java.util.List;

/**
 * TELEOP COMPLETO
 * Todos los valores se ajustan en RobotConfig.java, no aqui.
 *
 * GAMEPAD 1 (piloto): solo chasis
 *   Stick izquierdo = avanzar y moverse de lado
 *   Stick derecho   = girar
 *   R1 (mantener)   = modo lento
 *
 * GAMEPAD 2 (operador), en INIT:
 *   Dpad izquierda  = alianza AZUL
 *   Dpad derecha    = alianza ROJA
 *
 * GAMEPAD 2 (operador), en el partido:
 *   Equis (X)       = modo AUTOMATICO (la camara apunta y calcula las rpm)
 *   Circulo (O)     = modo MANUAL, plan B (stick derecho mueve la torreta)
 *   Cuadrado        = torreta al frente (pasa a manual)
 *   R1 (mantener)   = disparar
 *   L1 (mantener)   = solo acelerar el shooter, sin disparar
 *   R2 / L2         = intake meter / sacar (a potencia completa)
 *   Dpad abajo      = bajar pala (mientras se mantiene)
 *   Dpad arriba     = subir pala (mientras se mantiene)
 *   Dpad izq / der  = ajustar rpm del shooter (- / +)
 *
 * MODO AUTOMATICO: mientras R1 este presionado, la camara mide la distancia a la
 * hive y de ahi salen las rpm. Si esta en rango y la torreta apunta, se quita el
 * tope; en cuanto el shooter llega a las rpm, el intake empuja las flowers solo.
 * Fuera de rango o sin ver la hive, no dispara.
 *
 * MODO MANUAL (plan B, si la camara no encuentra la hive): la camara no hace nada.
 * El operador apunta con el stick, el shooter va a rpm fijas (MANUAL_RPM) y al
 * mantener R1 dispara en cuanto llega a esas rpm.
 *
 * AL DAR INIT: torreta al frente con cables sin torcer.
 */
@TeleOp(name = "TeleOp BioBuzz", group = "Robot")
public class RobotTeleOp extends LinearOpMode {

    // =====================================================================
    // 1. VARIABLES
    // =====================================================================

    // Hardware
    private List<LynxModule> hubs;
    private DcMotor leftFront, leftBack, rightFront, rightBack;
    private DcMotorEx turretMotor, shooter, intake, scoop;
    private Servo gate;
    private Limelight3A limelight;

    private boolean isBlue = true;      // alianza: true = azul, false = roja

    // Camara
    private boolean seesTag = false;
    private boolean newCameraFrame = false;   // true solo en el loop en que llega una foto nueva
    private double lastFrameTimestamp = -1;
    private int lockedTagId = -1;             // el tag que esta siguiendo (-1 = ninguno)
    private double tagTx = 0;                 // grados del tag a la izquierda/derecha
    private double tagTy = 0;                 // grados del tag arriba/abajo
    private double distanceCm = Double.NaN;   // distancia a la hive (NaN = desconocida)
    private double cameraLatencySec = 0;
    private String cameraStatus = "sin datos";  // diagnostico: que esta viendo la camara

    // Torreta
    private double ticksPerDegree;
    private double targetDegrees = 0;
    private boolean autoAim = true;
    private boolean settled = false;
    private double lastPower = 0;
    private double integralSum = 0;
    private double lastError = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;
    private double compensationDps = 0;      // grados/s que la torreta gira para compensar al chasis
    private final ElapsedTime compensationTimer = new ElapsedTime();

    // Ultimo valor mandado a cada mecanismo: solo se vuelve a mandar si cambia.
    // Cada envio al Control Hub tarda ~1-2 ms; asi el loop es mas rapido y la torreta mas estable.
    private double lastGatePosition = -1;
    private double lastIntakePower = 99;
    private double lastShooterPower = 99;
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime restTimer = new ElapsedTime();

    // Shooter y disparo
    private boolean shooterOn = false;
    private double baseRpm;              // rpm segun la distancia (tabla)
    private double rpmTrim = 0;          // ajuste manual del operador
    private double targetRpm;
    private double currentRpm = 0;
    private boolean gateOpen = false;
    private boolean feeding = false;
    private String shotStatus = "APAGADO";
    private final ElapsedTime rpmOkTimer = new ElapsedTime();      // cuanto lleva en rpm
    private final ElapsedTime canShootTimer = new ElapsedTime();   // desde la ultima vez que pudo tirar
    private final ElapsedTime gateOpenTimer = new ElapsedTime();   // desde que se quito el tope
    private boolean lastDpadLeft = false, lastDpadRight = false;

    // Pala
    private String scoopState = "QUIETA";
    private double lastScoopPower = 99;

    // =====================================================================
    // 2. PROGRAMA PRINCIPAL
    // =====================================================================

    @Override
    public void runOpMode() {
        initHubs();
        initDrive();
        initTurret();
        initCamera();
        initShooter();
        initIntakeAndGate();
        initScoop();

        chooseAlliance();   // se queda aqui hasta que den START
        startMechanisms();  // nada se mueve antes de START

        while (opModeIsActive()) {
            clearHubCache();      // lee todos los sensores de una vez

            drive();              // gamepad 1
            readCamera();
            updateTurret();       // torreta: automatica o manual
            updateShooting();     // shooter, tope e intake
            updateScoop();        // pala

            showTelemetry();
        }

        stopAll();
    }

    // =====================================================================
    // 3. INICIALIZACION
    // =====================================================================

    /** Bulk reading: todos los encoders en una sola lectura por loop. */
    private void initHubs() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    private void clearHubCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    private void initDrive() {
        leftFront = initDriveMotor(RobotConfig.LEFT_FRONT_NAME, RobotConfig.REVERSE_LEFT_FRONT);
        leftBack = initDriveMotor(RobotConfig.LEFT_BACK_NAME, RobotConfig.REVERSE_LEFT_BACK);
        rightFront = initDriveMotor(RobotConfig.RIGHT_FRONT_NAME, RobotConfig.REVERSE_RIGHT_FRONT);
        rightBack = initDriveMotor(RobotConfig.RIGHT_BACK_NAME, RobotConfig.REVERSE_RIGHT_BACK);
    }

    private DcMotor initDriveMotor(String name, boolean reverse) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction(reverse));
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return motor;
    }

    private void initTurret() {
        turretMotor = hardwareMap.get(DcMotorEx.class, RobotConfig.TURRET_NAME);
        turretMotor.setDirection(direction(RobotConfig.REVERSE_TURRET));
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        ticksPerDegree = RobotConfig.TURRET_TICKS_PER_MOTOR_REV * RobotConfig.TURRET_GEAR_RATIO / 360.0;
    }

    private void initCamera() {
        limelight = hardwareMap.get(Limelight3A.class, RobotConfig.CAMERA_NAME);
        limelight.pipelineSwitch(RobotConfig.PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    private void initShooter() {
        shooter = hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER_NAME);
        shooter.setDirection(direction(RobotConfig.REVERSE_SHOOTER));
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // al apagar, frena solo
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        baseRpm = RobotConfig.SHOOTER_DEFAULT_RPM;
        targetRpm = baseRpm;
    }

    private void initIntakeAndGate() {
        intake = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_NAME);
        intake.setDirection(direction(RobotConfig.REVERSE_INTAKE));
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gate = hardwareMap.get(Servo.class, RobotConfig.GATE_NAME);
        if (RobotConfig.GATE_EXTENDED_RANGE && gate instanceof PwmControl) {
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    private void initScoop() {
        scoop = hardwareMap.get(DcMotorEx.class, RobotConfig.SCOOP_NAME);
        scoop.setDirection(direction(RobotConfig.REVERSE_SCOOP));
        scoop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);  // al soltar, se frena ahi
        scoop.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

    /** Al dar START: tope cerrado y pala sosteniendose arriba. */
    private void startMechanisms() {
        setGate(RobotConfig.GATE_CLOSED);
        loopTimer.reset();
        compensationTimer.reset();
    }

    private void stopAll() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
        turretMotor.setPower(0);
        setShooter(false);
        setIntake(0);
        scoop.setPower(0);
        limelight.stop();
    }

    private static DcMotorSimple.Direction direction(boolean reverse) {
        return reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    // =====================================================================
    // 4. CHASIS (gamepad 1)
    // =====================================================================

    private void drive() {
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        double lf = forward + strafe + turn;
        double lb = forward - strafe + turn;
        double rf = forward - strafe - turn;
        double rb = forward + strafe - turn;

        // Si alguna pasa de 1, se reducen todas igual para no perder la direccion
        double biggest = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(lb)),
                                                Math.max(Math.abs(rf), Math.abs(rb))));
        double speed = gamepad1.right_bumper ? RobotConfig.DRIVE_SLOW_POWER : RobotConfig.DRIVE_MAX_POWER;

        leftFront.setPower(lf / biggest * speed);
        leftBack.setPower(lb / biggest * speed);
        rightFront.setPower(rf / biggest * speed);
        rightBack.setPower(rb / biggest * speed);
    }

    // =====================================================================
    // 5. CAMARA (que tag sigue, donde esta y a que distancia)
    // =====================================================================

    /**
     * Se engancha a UN tag de la hive y lo sigue mientras lo vea.
     * Cada foto se procesa una sola vez (el loop es mas rapido que la camara).
     */
    private void readCamera() {
        boolean sawTagBefore = seesTag;
        newCameraFrame = false;

        LLResult result = limelight.getLatestResult();
        if (result == null) {
            cameraStatus = "SIN DATOS (revisar cable USB / nombre limelight)";
            seesTag = false;
            return;
        }
        if (result.getStaleness() > RobotConfig.MAX_DATA_AGE_MS) {
            cameraStatus = "DATOS VIEJOS (" + result.getStaleness() + " ms)";
            seesTag = false;
            return;
        }
        if (result.getTimestamp() == lastFrameTimestamp) return;  // misma foto
        lastFrameTimestamp = result.getTimestamp();
        newCameraFrame = true;

        seesTag = false;
        if (!result.isValid()) {
            cameraStatus = "no ve ningun tag (pipeline " + result.getPipelineIndex() + ")";
            return;
        }
        cameraStatus = "ve: " + listTagIds(result.getFiducialResults());

        cameraLatencySec = (result.getCaptureLatency() + result.getTargetingLatency()
                + result.getStaleness()) / 1000.0;

        LLResultTypes.FiducialResult lockedTag = null;
        LLResultTypes.FiducialResult biggestTag = null;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (!isOurTag(tag.getFiducialId())) continue;
            if (tag.getTargetArea() < RobotConfig.MIN_TAG_AREA) continue;
            if (tag.getFiducialId() == lockedTagId) lockedTag = tag;
            if (biggestTag == null || tag.getTargetArea() > biggestTag.getTargetArea()) biggestTag = tag;
        }
        if (biggestTag == null) return;

        LLResultTypes.FiducialResult chosen = chooseTag(lockedTag, biggestTag);
        boolean switchedTag = chosen.getFiducialId() != lockedTagId;
        lockedTagId = chosen.getFiducialId();

        // Filtro: mezcla la lectura nueva con la anterior para quitar ruido
        boolean smooth = sawTagBefore && !switchedTag;
        tagTx = smooth ? blend(tagTx, chosen.getTargetXDegrees()) : chosen.getTargetXDegrees();
        tagTy = smooth ? blend(tagTy, chosen.getTargetYDegrees()) : chosen.getTargetYDegrees();
        distanceCm = distanceFromTy(tagTy);
        seesTag = true;
    }

    /** Diagnostico: IDs de todos los tags que ve la camara, de cualquier alianza. */
    private String listTagIds(List<LLResultTypes.FiducialResult> tags) {
        if (tags.isEmpty()) return "ninguno";
        StringBuilder text = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : tags) text.append(tag.getFiducialId()).append(" ");
        return text.toString();
    }

    private double blend(double oldValue, double newValue) {
        return RobotConfig.TX_SMOOTHING * oldValue + (1 - RobotConfig.TX_SMOOTHING) * newValue;
    }

    /** Distancia horizontal a la hive con trigonometria. NaN si no se puede calcular. */
    private double distanceFromTy(double ty) {
        double angle = Math.toRadians(RobotConfig.CAMERA_PITCH_DEG + ty);
        double tan = Math.tan(angle);
        if (Math.abs(tan) < 0.01) return Double.NaN;
        double distance = (RobotConfig.TAG_HEIGHT_CM - RobotConfig.CAMERA_HEIGHT_CM) / tan;
        return distance > 0 ? distance : Double.NaN;
    }

    /** Sigue con el tag enganchado, salvo que otro se vea mucho mas grande. */
    private LLResultTypes.FiducialResult chooseTag(LLResultTypes.FiducialResult lockedTag,
                                                   LLResultTypes.FiducialResult biggestTag) {
        if (lockedTag == null) return biggestTag;
        boolean otherIsMuchBigger =
                biggestTag.getTargetArea() > lockedTag.getTargetArea() * RobotConfig.TAG_SWITCH_RATIO;
        return otherIsMuchBigger ? biggestTag : lockedTag;
    }

    private int[] ourTagIds() {
        return isBlue ? RobotConfig.BLUE_TAG_IDS : RobotConfig.RED_TAG_IDS;
    }

    private boolean isOurTag(int id) {
        for (int ourId : ourTagIds()) if (id == ourId) return true;
        return false;
    }

    // =====================================================================
    // 6. TORRETA
    // =====================================================================

    private void updateTurret() {
        if (gamepad2.cross) autoAim = true;
        if (gamepad2.circle) autoAim = false;
        if (gamepad2.square) {
            autoAim = false;
            targetDegrees = 0;   // al frente, desenreda cables
        }

        if (autoAim) {
            compensateChassisTurn();
            trackTag();
        } else {
            compensationDps = 0;
            double delta = -gamepad2.right_stick_x * RobotConfig.MANUAL_DEGREES_PER_LOOP;
            targetDegrees = Range.clip(targetDegrees + delta,
                    RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES);
        }

        driveTurretMotor();
    }

    /**
     * El piloto gira el chasis: la torreta gira al lado contrario a la misma velocidad,
     * moviendo su objetivo poco a poco. Asi no espera a que la camara note el cambio.
     */
    private void compensateChassisTurn() {
        double dt = compensationTimer.seconds();
        compensationTimer.reset();

        if (!RobotConfig.CHASSIS_TURN_COMPENSATION) {
            compensationDps = 0;
            return;
        }

        // Que tan rapido esta girando el chasis (mismo calculo que drive())
        double speed = gamepad1.right_bumper ? RobotConfig.DRIVE_SLOW_POWER : RobotConfig.DRIVE_MAX_POWER;
        double chassisTurnDps = gamepad1.right_stick_x * speed * RobotConfig.CHASSIS_MAX_TURN_DPS;

        // Chasis gira a la derecha (horario) -> torreta gira a la izquierda (antihorario, +)
        compensationDps = chassisTurnDps * RobotConfig.CHASSIS_TURN_SIGN;

        if (Math.abs(compensationDps) > 1) {
            targetDegrees = Range.clip(targetDegrees + compensationDps * dt,
                    RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES);
        }
    }

    /** Si ve el tag apunta hacia el; si no, se queda donde esta. */
    private void trackTag() {
        if (!seesTag || !newCameraFrame) return;

        // La camara ve con retraso: donde estaba la torreta al tomar la foto
        double angleWhenPhotoTaken = getTurretAngle();
        if (RobotConfig.LATENCY_COMPENSATION) {
            angleWhenPhotoTaken -= getTurretVelocity() * cameraLatencySec;
        }

        if (Math.abs(tagTx) > RobotConfig.TX_DEADBAND_DEGREES) {
            aimAt(angleWhenPhotoTaken + RobotConfig.TX_SIGN * tagTx);
        }
    }

    private double getTurretAngle() {
        return turretMotor.getCurrentPosition() / ticksPerDegree;
    }

    private double getTurretVelocity() {
        return turretMotor.getVelocity() / ticksPerDegree;
    }

    /** Camino mas corto; si se pasa del limite de cables, va por el otro lado. */
    private void aimAt(double directionDegrees) {
        double current = getTurretAngle();
        double target = current + wrapTo180(directionDegrees - current);
        if (target > RobotConfig.TURRET_MAX_DEGREES) target -= 360;
        if (target < RobotConfig.TURRET_MIN_DEGREES) target += 360;
        targetDegrees = Range.clip(target, RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES);
    }

    /** Control PID + KS con histeresis, rampa, proteccion de atasco y limites. */
    private void driveTurretMotor() {
        double angle = getTurretAngle();
        double error = targetDegrees - angle;
        double dt = loopTimer.seconds();
        loopTimer.reset();
        loopMs = dt * 1000;

        updateIntegral(error, dt);

        boolean compensating = Math.abs(compensationDps) > 1;
        if (Math.abs(error) <= RobotConfig.TOLERANCE_DEGREES && !compensating) settled = true;
        if (Math.abs(error) > RobotConfig.RESTART_DEGREES || compensating) settled = false;

        double power = 0;
        if (!settled) {
            power = RobotConfig.KP * error
                    + RobotConfig.KI * integralSum
                    - RobotConfig.KD * (getTurretVelocity() - compensationDps)  // frena solo lo que sobra
                    + Math.signum(error) * RobotConfig.KS
                    + RobotConfig.TURRET_KV * compensationDps;                   // feedforward del giro
        }
        power = Range.clip(power, -RobotConfig.TURRET_MAX_POWER, RobotConfig.TURRET_MAX_POWER);
        power = Range.clip(power, lastPower - RobotConfig.POWER_RAMP_PER_LOOP,
                                  lastPower + RobotConfig.POWER_RAMP_PER_LOOP);
        power = protectFromStall(power);

        // Nunca empujar fuera de los limites de los cables
        if (angle >= RobotConfig.TURRET_MAX_DEGREES && power > 0) power = 0;
        if (angle <= RobotConfig.TURRET_MIN_DEGREES && power < 0) power = 0;

        turretMotor.setPower(power);
        lastPower = power;
    }

    private void updateIntegral(double error, double dt) {
        boolean nearTarget = Math.abs(error) < RobotConfig.I_ZONE_DEGREES;
        boolean arrived = Math.abs(error) <= RobotConfig.TOLERANCE_DEGREES;
        boolean crossedTarget = Math.signum(error) != Math.signum(lastError);
        lastError = error;

        if (!nearTarget || arrived || crossedTarget) {
            integralSum = 0;
            return;
        }
        integralSum += error * dt;
        double maxSum = RobotConfig.MAX_I_POWER / RobotConfig.KI;
        integralSum = Range.clip(integralSum, -maxSum, maxSum);
    }

    /** Si empuja pero no se mueve, esta atorada: corta la potencia un momento. */
    private double protectFromStall(double power) {
        if (restTimer.milliseconds() < RobotConfig.STALL_REST_MS) {
            integralSum = 0;
            return 0;
        }
        boolean pushing = Math.abs(power) > RobotConfig.STALL_MIN_POWER;
        boolean notMoving = Math.abs(getTurretVelocity()) < RobotConfig.STALL_MAX_VELOCITY;
        if (!(pushing && notMoving)) {
            stallTimer.reset();
            return power;
        }
        if (stallTimer.milliseconds() > RobotConfig.STALL_TIME_MS) {
            stallTimer.reset();
            restTimer.reset();
            integralSum = 0;
            return 0;
        }
        return power;
    }

    private static double wrapTo180(double degrees) {
        double wrapped = degrees % 360;
        if (wrapped > 180) wrapped -= 360;
        if (wrapped < -180) wrapped += 360;
        return wrapped;
    }

    // =====================================================================
    // 7. SHOOTER, TOPE E INTAKE (disparo automatico)
    // =====================================================================

    private void updateShooting() {
        // --- Botones: el shooter gira solo mientras se mantiene R1 o L1 ---
        boolean wantShoot = gamepad2.right_bumper;                 // R1: disparar
        boolean wantSpin = wantShoot || gamepad2.left_bumper;      // L1: solo acelerar
        if (wantSpin != shooterOn) setShooter(wantSpin);
        boolean manualMode = !autoAim;

        // Ajuste fino de rpm (un toque = un paso)
        if (gamepad2.dpad_right && !lastDpadRight) rpmTrim += RobotConfig.RPM_TRIM_STEP;
        if (gamepad2.dpad_left && !lastDpadLeft) rpmTrim -= RobotConfig.RPM_TRIM_STEP;
        lastDpadRight = gamepad2.dpad_right;
        lastDpadLeft = gamepad2.dpad_left;

        // --- RPM: en automatico segun la distancia, en manual fijas ---
        boolean inRange = seesTag && isInShotRange(distanceCm);
        if (manualMode) {
            baseRpm = RobotConfig.MANUAL_RPM;
        } else if (inRange) {
            baseRpm = rpmForDistance(distanceCm);
        }
        targetRpm = baseRpm + rpmTrim;
        currentRpm = shooter.getVelocity() * 60.0 / RobotConfig.SHOOTER_TICKS_PER_REV;
        if (shooterOn) setShooterPower(shooterPowerFor(targetRpm, currentRpm));

        // --- Esta listo? ---
        boolean rpmOk = shooterOn && Math.abs(currentRpm - targetRpm) <= RobotConfig.RPM_TOLERANCE;
        if (!rpmOk) rpmOkTimer.reset();
        boolean rpmReady = rpmOk && rpmOkTimer.milliseconds() >= RobotConfig.READY_TIME_MS;

        // --- Disparo a mano (AUTO_FEED = false): con R1 se quita el tope y el
        //     operador mueve los rollers con R2 cuando ve que las rpm estan bien ---
        if (!RobotConfig.AUTO_FEED) {
            gateOpen = wantShoot;
            setGate(gateOpen ? RobotConfig.GATE_OPEN : RobotConfig.GATE_CLOSED);
            feeding = false;
            setIntake(manualIntakePower());
            if (!shooterOn) shotStatus = "APAGADO";
            else if (!wantShoot) shotStatus = "SOLO ACELERANDO (L1)";
            else shotStatus = rpmReady ? "LISTO: empuja con R2" : "ACELERANDO, espera";
            return;
        }

        // En automatico revisa rango y punteria; en manual decide el operador
        boolean aimed = seesTag && Math.abs(tagTx) <= RobotConfig.AIM_TOLERANCE_DEGREES;
        boolean canShoot = wantShoot && (manualMode || (inRange && aimed));
        if (canShoot) canShootTimer.reset();

        // --- Tope: se quita si puede tirar (con margen por si el tag parpadea) ---
        boolean openGate = wantShoot && canShootTimer.milliseconds() < RobotConfig.AIM_GRACE_MS;
        if (openGate && !gateOpen) gateOpenTimer.reset();
        gateOpen = openGate;
        setGate(gateOpen ? RobotConfig.GATE_OPEN : RobotConfig.GATE_CLOSED);

        // --- Intake: empuja solo si todo esta listo; si no, lo controla el operador ---
        boolean wasFeeding = feeding;
        feeding = gateOpen && canShoot && rpmReady
                && gateOpenTimer.milliseconds() >= RobotConfig.GATE_OPEN_TIME_MS;
        if (feeding && !wasFeeding) gamepad2.rumble(150);   // aviso: esta disparando

        if (gateOpen) {
            setIntake(feeding ? RobotConfig.FEED_POWER : 0);
        } else {
            setIntake(manualIntakePower());
        }

        shotStatus = describeShot(wantShoot, manualMode, inRange, aimed, rpmReady);
    }

    /** R2 = meter, L2 = sacar, a potencia completa (no depende de cuanto se apriete). */
    private double manualIntakePower() {
        if (gamepad2.right_trigger > 0.2) return RobotConfig.INTAKE_POWER;
        if (gamepad2.left_trigger > 0.2) return -RobotConfig.INTAKE_POWER;
        return 0;
    }

    private void setGate(double position) {
        if (position != lastGatePosition) {
            gate.setPosition(position);
            lastGatePosition = position;
        }
    }

    private void setIntake(double power) {
        if (Math.abs(power - lastIntakePower) > 0.02) {
            intake.setPower(power);
            lastIntakePower = power;
        }
    }

    /** Al apagar, deja de empujar y el shooter frena solo (FLOAT). */
    private void setShooter(boolean on) {
        shooterOn = on;
        if (!on) setShooterPower(0);
    }

    /**
     * Lejos del objetivo: potencia completa para acelerar rapido.
     * Cerca: potencia base segun las rpm (KF) + correccion segun el error (KP).
     */
    private double shooterPowerFor(double target, double current) {
        double error = target - current;
        if (error > RobotConfig.SHOOTER_BOOST_RPM) return 1.0;
        double power = RobotConfig.SHOOTER_KF * target + RobotConfig.SHOOTER_KP * error;
        return Range.clip(power, 0, 1);   // nunca en reversa: no frena de golpe
    }

    private void setShooterPower(double power) {
        if (Math.abs(power - lastShooterPower) > 0.01) {
            shooter.setPower(power);
            lastShooterPower = power;
        }
    }

    private boolean isInShotRange(double distance) {
        double[] d = RobotConfig.SHOT_DISTANCES_CM;
        return !Double.isNaN(distance) && distance >= d[0] && distance <= d[d.length - 1];
    }

    /** Interpola en la tabla: entre dos distancias, rpm proporcionales. */
    private double rpmForDistance(double distance) {
        double[] d = RobotConfig.SHOT_DISTANCES_CM;
        double[] r = RobotConfig.SHOT_RPMS;
        for (int i = 0; i < d.length - 1; i++) {
            if (distance <= d[i + 1]) {
                double fraction = (distance - d[i]) / (d[i + 1] - d[i]);
                return r[i] + fraction * (r[i + 1] - r[i]);
            }
        }
        return r[r.length - 1];
    }

    private String describeShot(boolean wantShoot, boolean manualMode, boolean inRange,
                                boolean aimed, boolean rpmReady) {
        if (!shooterOn) return "APAGADO";
        if (!wantShoot) return rpmReady ? "SHOOTER LISTO" : "ACELERANDO";
        if (!manualMode) {
            if (!seesTag) return "SIN TAGS (usar manual)";
            if (!inRange) return "FUERA DE RANGO";
            if (!aimed) return "APUNTANDO";
        }
        if (!rpmReady) return "ACELERANDO";
        return feeding ? "DISPARANDO" : "QUITANDO TOPE";
    }

    // =====================================================================
    // 8. PALA (Core Hex por potencia)
    // Se mueve solo mientras se mantiene el dpad; al soltar se frena (BRAKE).
    // =====================================================================

    private void updateScoop() {
        double power = 0;
        scoopState = "QUIETA";
        if (gamepad2.dpad_down) {
            power = RobotConfig.SCOOP_DOWN_POWER;
            scoopState = "BAJANDO";
        } else if (gamepad2.dpad_up) {
            power = -RobotConfig.SCOOP_UP_POWER;
            scoopState = "SUBIENDO";
        }

        if (power != lastScoopPower) {   // solo mandar si cambia
            scoop.setPower(power);
            lastScoopPower = power;
        }
    }

    // =====================================================================
    // 9. TELEMETRIA
    // =====================================================================

    private void showTelemetry() {
        telemetry.addData("Alianza", isBlue ? "AZUL" : "ROJA");
        telemetry.addData("Modo", autoAim ? "AUTOMATICO" : "MANUAL (plan B)");
        telemetry.addData("DISPARO", shotStatus);
        telemetry.addLine();
        telemetry.addData("Distancia", Double.isNaN(distanceCm) ? "--" : String.format("%.0f cm", distanceCm));
        telemetry.addData("RPM", "%.0f / %.0f  (ajuste %+.0f)", currentRpm, targetRpm, rpmTrim);
        telemetry.addData("Tope", gateOpen ? "QUITADO" : "TAPANDO");
        telemetry.addLine();
        telemetry.addData("Camara", cameraStatus);
        telemetry.addData("Tags de mi alianza", Arrays.toString(ourTagIds()));
        telemetry.addData("Tag", seesTag ? lockedTagId + "  tx " + String.format("%.1f", tagTx) : "no lo ve");
        telemetry.addData("Angulo / objetivo", "%.1f / %.1f", getTurretAngle(), targetDegrees);
        telemetry.addData("Pala", scoopState);
        telemetry.addData("Loop", "%.0f ms", loopMs);
        telemetry.update();
    }
}
