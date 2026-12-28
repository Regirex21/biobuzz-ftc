package org.firstinspires.ftc.teamcode.robot;

/**
 * CONFIGURACION DEL ROBOT
 *
 * Aqui van TODOS los valores que se calibran: chasis, torreta, camara,
 * shooter, intake, tope y pala. El programa (RobotTeleOp) los lee de aqui,
 * asi que para ajustar algo solo se cambia este archivo.
 */
public class RobotConfig {

    // =====================================================================
    // NOMBRES EN EL HARDWARE MAP
    // Deben ser iguales a los de la configuracion del Driver Station
    // =====================================================================
    public static String LEFT_FRONT_NAME = "lf";
    public static String LEFT_BACK_NAME = "lb";
    public static String RIGHT_FRONT_NAME = "rf";
    public static String RIGHT_BACK_NAME = "rb";
    public static String TURRET_NAME = "torreta";
    public static String CAMERA_NAME = "limelight";
    public static String SHOOTER_NAME = "shooter";
    public static String INTAKE_NAME = "intake";
    public static String GATE_NAME = "tope";        // servo del tope
    public static String SCOOP_NAME = "pala";       // Core Hex de la pala

    // =====================================================================
    // CHASIS MECANUM (gamepad 1)
    // =====================================================================

    // Igual que en pedro/Constants.java: izquierdos FORWARD, derechos REVERSE.
    // Si cambian alla, cambiar aqui tambien para que el TeleOp y Pedro coincidan.
    public static boolean REVERSE_LEFT_FRONT = false;
    public static boolean REVERSE_LEFT_BACK = false;
    public static boolean REVERSE_RIGHT_FRONT = true;
    public static boolean REVERSE_RIGHT_BACK = false;  // probado en el robot: con true giraba al reves

    public static double DRIVE_MAX_POWER = 1.0;   // velocidad maxima del chasis
    public static double DRIVE_SLOW_POWER = 0.4;  // velocidad con R1 presionado (para precision)

    // =====================================================================
    // TORRETA: MECANICA
    // =====================================================================

    // Ticks por vuelta del motor (REV HD Hex sin caja = 28)
    public static double TURRET_TICKS_PER_MOTOR_REV = 28;

    // Vueltas de motor por 1 vuelta de torreta.
    // Engranes: 9 vueltas de motor por vuelta. Cartucho UltraPlanetary "3:1" = 84/29 (2.897) real.
    // Total: 9 x 84/29 = 26.07
    public static double TURRET_GEAR_RATIO = 9.0 * 84.0 / 29.0;

    // true si con potencia positiva la torreta gira horario (hay que invertirla)
    public static boolean REVERSE_TURRET = false;

    // Limites por cables. 0 = al frente con cables sin torcer, positivo = antihorario.
    // El rango total (MAX - MIN) debe ser de al menos 360.
    public static double TURRET_MIN_DEGREES = -180;
    public static double TURRET_MAX_DEGREES = 180;

    // =====================================================================
    // TORRETA: CONTROL
    // Valores para la torreta CON el cartucho 3:1 (mas fuerza y ~0.5 grados por tick).
    // =====================================================================
    public static double KP = 0.03;        // fuerza segun el error. Si oscila, bajarlo
    public static double KI = 0.005;               // empuja mas mientras siga sin llegar
    public static double KD = 0.0011;      // freno segun la velocidad. Si oscila o rebota, subirlo
    public static double KS = 0.08;        // potencia minima para vencer friccion. Si oscila al llegar, bajarlo
    public static double I_ZONE_DEGREES = 45;     // KI solo actua cuando faltan menos de estos grados
    public static double MAX_I_POWER = 0.2;       // tope de lo que puede sumar KI
    public static double TURRET_MAX_POWER = 1.0;

    // Suavidad: cuanto puede cambiar la potencia en cada loop (~5 ms). 1.0 = sin suavizado.
    public static double POWER_RAMP_PER_LOOP = 0.1;

    public static double TOLERANCE_DEGREES = 1.0; // si el error es menor, se detiene
    public static double RESTART_DEGREES = 2.0;   // ya detenida, no se mueve hasta que el error pase de esto

    // Proteccion contra atascos: si empuja con al menos STALL_MIN_POWER pero se mueve
    // a menos de STALL_MAX_VELOCITY durante STALL_TIME_MS, corta la potencia STALL_REST_MS.
    public static double STALL_MIN_POWER = 0.25;
    public static double STALL_MAX_VELOCITY = 15;  // grados por segundo
    public static long STALL_TIME_MS = 250;
    public static long STALL_REST_MS = 300;

    public static double MANUAL_DEGREES_PER_LOOP = 8.0; // velocidad de la torreta con el stick

    // =====================================================================
    // TORRETA: COMPENSAR EL GIRO DEL CHASIS (modo automatico)
    // Cuando el piloto gira el chasis, la torreta gira al lado contrario al mismo
    // tiempo, sin esperar a que la camara vea que el tag se movio. La camara solo
    // corrige lo que falte.
    // =====================================================================
    public static boolean CHASSIS_TURN_COMPENSATION = true;

    // Grados por segundo que gira el chasis con el stick derecho a fondo (sin modo lento).
    // Si al girar el chasis la torreta se queda atras, subirlo. Si se adelanta, bajarlo.
    public static double CHASSIS_MAX_TURN_DPS = 300;

    // 1 o -1. Si al girar el chasis la torreta gira hacia el MISMO lado (en vez del contrario), cambiar el signo.
    public static double CHASSIS_TURN_SIGN = 1;

    // Potencia extra de la torreta por cada grado/s que tiene que girar (feedforward).
    // Torreta con cartucho: ~1380 grados/s a potencia 1, o sea ~0.0007 por grado/s.
    public static double TURRET_KV = 0.0007;

    // =====================================================================
    // VISION (LIMELIGHT)
    // =====================================================================
    public static int PIPELINE = 0;               // pipeline de AprilTags

    // Los 4 tags de la hive que sigue cada alianza (se elige en INIT con el gamepad 2)
    public static int[] BLUE_TAG_IDS = {42, 43, 44, 45};
    public static int[] RED_TAG_IDS = {34, 35, 36, 37};

    public static long MAX_DATA_AGE_MS = 250;     // ignora datos mas viejos que esto
    public static double TX_SIGN = -1;            // -1 normal; +1 si la torreta se aleja del tag
    public static boolean LATENCY_COMPENSATION = true;
    public static double TX_DEADBAND_DEGREES = 0.75;  // si el tag esta a menos de esto, no se mueve
    public static double TX_SMOOTHING = 0.2;      // 0 = sin filtro, 0.8 = muy suave
    public static double TAG_SWITCH_RATIO = 1.5;  // cuanto mas grande debe verse otro tag para cambiar a el
    public static double MIN_TAG_AREA = 0.0;      // ignora tags mas pequenos que esto (% de la imagen)

    // =====================================================================
    // DISTANCIA A LA HIVE (calculada con la camara)
    // distancia = (altura del tag - altura de la camara) / tan(inclinacion + ty)
    // Medir con cinta metrica. Verificar con la telemetria "Distancia".
    // =====================================================================
    public static double CAMERA_HEIGHT_CM = 30;   // del piso al centro del lente
    public static double CAMERA_PITCH_DEG = 20;   // inclinacion hacia arriba (0 = horizontal)
    public static double TAG_HEIGHT_CM = 75;      // del piso al centro de los tags de la hive

    // =====================================================================
    // SHOOTER (HD Hex sin reduccion, control de velocidad propio)
    // =====================================================================
    public static boolean REVERSE_SHOOTER = true;
    public static double SHOOTER_TICKS_PER_REV = 28;  // HD Hex sin caja

    // Control de velocidad:
    //  - Si va mas de SHOOTER_BOOST_RPM abajo del objetivo: potencia 1.0 (acelera al maximo).
    //    Sirve al arrancar y para recuperarse rapido despues de cada tiro.
    //  - Cerca del objetivo: potencia = KF x rpm objetivo + KP x (objetivo - actual).
    public static double SHOOTER_BOOST_RPM = 150;
    public static double SHOOTER_KF = 0.0002;  // potencia por rpm. Si se queda abajo del objetivo, subirlo
    public static double SHOOTER_KP = 0.002;    // potencia extra por rpm de error. Si oscila, bajarlo

    // Tabla de disparo: a cada distancia, las rpm que anotan.
    // Entre dos puntos se calcula la intermedia. Fuera de la tabla NO dispara.
    // Calibrar: pararse a cada distancia, ajustar rpm con el dpad izq/der del gamepad 2
    // hasta que anote, y anotar aqui la distancia y las rpm que marca la telemetria.
    // Distancias segun la telemetria del robot (calculadas con la camara).
    // Medido: 231 cm -> 1400 rpm, 296 cm -> 1400 rpm (punto mas lejano; mas lejos no dispara).
    // 100, 150 y 200 todavia sin medir: se quedan en 1400 hasta probarlos.
    public static double[] SHOT_DISTANCES_CM = {100, 150, 200, 250, 300};
    public static double[] SHOT_RPMS         = {3000, 3000, 3000, 3000, 3000};  // PRUEBA: 1400 se quedaba corto

    public static double SHOOTER_DEFAULT_RPM = 3000; // antes de ver los tags por primera vez
    public static double MANUAL_RPM = 3000;          // rpm fijas en modo manual (plan B)
    public static double RPM_TOLERANCE = 50;         // listo si esta a menos de esto del objetivo
    public static double RPM_TRIM_STEP = 25;         // cuanto ajusta cada toque del dpad izq/der

    // =====================================================================
    // DISPARO AUTOMATICO
    // =====================================================================
    // true  = al mantener R1, el intake empuja solo cuando las rpm estan listas.
    // false = al mantener R1 se quita el tope y el operador empuja con R2 (para pruebas).
    public static boolean AUTO_FEED = false;

    public static double AIM_TOLERANCE_DEGREES = 2.5; // apuntando si el tag esta a menos de esto
    public static long READY_TIME_MS = 100;    // las rpm deben estar bien este tiempo antes de disparar
    public static long GATE_OPEN_TIME_MS = 150; // tiempo para que el tope se quite antes de empujar
    public static long AIM_GRACE_MS = 200;     // si pierde el tag un instante, no cierra el tope

    // =====================================================================
    // TOPE (servo con engrane lineal)
    // Probar valores de 0.0 a 1.0 hasta que tape bien y se quite por completo.
    // =====================================================================
    public static double GATE_CLOSED = 1.0;   // tapando: intake guarda flowers
    public static double GATE_OPEN = 0.0;     // quitado: las flowers pasan al shooter

    // true = usa todo el recorrido del servo (pulso 500-2500 us en lugar de 600-2400).
    // Para servos de 270 grados (goBILDA, Axon) que no completan el movimiento.
    public static boolean GATE_EXTENDED_RANGE = true;

    // =====================================================================
    // INTAKE (UltraPlanetary)
    // =====================================================================
    public static boolean REVERSE_INTAKE = false;
    public static double INTAKE_POWER = 0.7;  // al presionar R2/L2 (siempre a esta potencia, no proporcional)
    public static double FEED_POWER = 0.7;    // al disparar, empujando flowers al shooter

    // =====================================================================
    // PALA (Core Hex, por potencia: se mueve solo mientras se mantiene el dpad)
    // =====================================================================
    public static boolean REVERSE_SCOOP = false;   // si con dpad abajo sube, cambiar a true
    public static double SCOOP_DOWN_POWER = 0.5;   // potencia al bajar (dpad abajo)
    public static double SCOOP_UP_POWER = 1.0;     // potencia al subir (dpad arriba)
}
