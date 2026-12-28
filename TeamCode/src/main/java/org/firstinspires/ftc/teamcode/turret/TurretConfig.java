package org.firstinspires.ftc.teamcode.turret;

/**
 * CONFIGURACION DE LA TORRETA
 *
 * Aqui van TODOS los valores que se calibran.
 * El programa (TurretTeleOp) los lee de aqui, asi que para ajustar algo
 * solo se cambia este archivo.
 */
public class TurretConfig {

    // =====================================================================
    // NOMBRES EN EL HARDWARE MAP
    // Deben ser iguales a los de la configuracion del Driver Station
    // =====================================================================
    public static String MOTOR_NAME = "torreta";
    public static String CAMERA_NAME = "limelight";

    // =====================================================================
    // MECANICA
    // =====================================================================

    // Ticks por vuelta del motor (REV HD Hex sin caja = 28)
    public static double TICKS_PER_MOTOR_REV = 28;

    // Cuantas vueltas da el motor por 1 vuelta de la torreta
    public static double GEAR_RATIO = 8.75; // 8 y 3/4 vueltas de motor = 1 vuelta de torreta

    // true si con potencia positiva la torreta gira horario (hay que invertirla)
    public static boolean REVERSE_MOTOR = false;

    // =====================================================================
    // LIMITES POR CABLES
    // 0 = torreta al frente con cables sin torcer
    // Positivo = antihorario visto desde arriba
    // El rango total (MAX - MIN) debe ser de al menos 360
    // =====================================================================
    public static double MIN_DEGREES = -180; // PRUEBAS: media vuelta. Subir en el paso 3 de calibracion
    public static double MAX_DEGREES = 180;  // PRUEBAS: media vuelta. Subir en el paso 3 de calibracion

    // =====================================================================
    // CONTROL DEL MOTOR
    // =====================================================================
    public static double KP = 0.045;        // fuerza segun el error. Si oscila, bajarlo
    public static double KI = 0.01;        // empuja mas mientras siga sin llegar
    public static double KD = 0.0003;      // freno: frena mas entre mas rapido llega. Si rebota, subirlo
    public static double I_ZONE_DEGREES = 45;     // KI solo actua cuando faltan menos de estos grados
    public static double MAX_I_POWER = 0.2;       // tope de lo que puede sumar KI
    public static double KS = 0.15;        // potencia minima para vencer friccion. Si vibra al llegar, bajarlo
    public static double MAX_POWER = 1.0;         // potencia maxima de la torreta

    // Proteccion contra atascos: si empuja con al menos STALL_MIN_POWER pero se mueve
    // a menos de STALL_MAX_VELOCITY durante STALL_TIME_MS, corta la potencia STALL_REST_MS.
    // Un motor atorado gasta muchisima bateria y se calienta sin mover nada.
    public static double STALL_MIN_POWER = 0.25;
    public static double STALL_MAX_VELOCITY = 15;  // grados por segundo
    public static long STALL_TIME_MS = 250;
    public static long STALL_REST_MS = 300;
    // Suavidad: cuanto puede cambiar la potencia en cada loop (~7 ms).
    // Mas bajo = arranques y frenados mas suaves (pero reacciona un poco mas lento).
    // 0.05 = de 0 a potencia maxima en unos 140 ms. 1.0 = sin suavizado.
    public static double POWER_RAMP_PER_LOOP = 0.1;
    public static double TOLERANCE_DEGREES = 2.0; // si el error es menor, se detiene (1 tick = 1.5 grados)
    public static double RESTART_DEGREES = 3.0;   // ya detenida, no se vuelve a mover hasta que el error pase de esto

    // =====================================================================
    // VISION (LIMELIGHT)
    // =====================================================================
    public static int PIPELINE = 0;              // pipeline de AprilTags

    // Los 4 tags de la hive que sigue cada alianza (se elige en INIT con el gamepad 2).
    // Cualquier otro tag se ignora. Se pueden poner los IDs que quieran.
    public static int[] BLUE_TAG_IDS = {42, 43, 44, 45};
    public static int[] RED_TAG_IDS = {34, 35, 36, 37};

    public static long MAX_DATA_AGE_MS = 250;    // ignora datos mas viejos que esto

    // -1 si con el tag a la derecha la torreta gira a la derecha (normal)
    // +1 si gira al lado contrario
    public static double TX_SIGN = -1;

    // true = corrige el retraso de la camara usando la velocidad de la torreta
    // (evita que se pase al perseguir el tag). Ponerlo en false para comparar.
    public static boolean LATENCY_COMPENSATION = true;

    // Si el centro de la hive esta a menos de estos grados, la torreta no se mueve.
    // Evita que vibre persiguiendo el ruido de la camara. Subirlo si vibra.
    public static double TX_DEADBAND_DEGREES = 1.0;

    // Suaviza la lectura de la camara. 0 = sin filtro (mas rapido, mas ruido),
    // 0.8 = muy suave (mas estable, mas lento). Subirlo si vibra, bajarlo si es lento.
    public static double TX_SMOOTHING = 0.2;

    // La torreta se "engancha" a un solo tag y lo sigue mientras lo vea.
    // Solo cambia a otro si ese otro se ve este numero de veces mas grande
    // (esta mas de frente o mas cerca). Subirlo si brinca entre tags.
    public static double TAG_SWITCH_RATIO = 1.5;

    // Ignora tags que se vean muy pequenos (% de la imagen): lejanos, cortados
    // en la orilla o muy de lado, que son los que mas fallan. 0 = no ignorar.
    public static double MIN_TAG_AREA = 0.0;

    // =====================================================================
    // CONTROL MANUAL
    // =====================================================================
    public static double MANUAL_DEGREES_PER_LOOP = 8.0; // velocidad con el stick

    // =====================================================================
    // CHASIS MECANUM (gamepad 1)
    // =====================================================================
    public static String LEFT_FRONT_NAME = "lf";
    public static String LEFT_BACK_NAME = "lb";
    public static String RIGHT_FRONT_NAME = "rf";
    public static String RIGHT_BACK_NAME = "rb";

    // Igual que en pedro/Constants.java: izquierdos FORWARD, derechos REVERSE.
    // Si cambian alla, cambiar aqui tambien para que el TeleOp y Pedro coincidan.
    // Prueba: stick izquierdo hacia adelante, las 4 llantas deben girar hacia adelante.
    public static boolean REVERSE_LEFT_FRONT = false;
    public static boolean REVERSE_LEFT_BACK = false;
    public static boolean REVERSE_RIGHT_FRONT = true;
    public static boolean REVERSE_RIGHT_BACK = true;

    public static double DRIVE_MAX_POWER = 1.0;   // velocidad maxima del chasis
    public static double DRIVE_SLOW_POWER = 0.4;  // velocidad con R1 presionado (para precision)
}
