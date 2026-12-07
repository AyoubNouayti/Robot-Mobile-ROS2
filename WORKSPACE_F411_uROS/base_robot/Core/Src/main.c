#include "main.h"
#include "motorCommand.h"
#include "quadEncoder.h"
#include "captDistIR.h"
#include "VL53L0X.h"
#include "groveLCD.h"

#include <stdlib.h>
#include <string.h>

#define ARRAY_LEN 100
#define SAMPLING_PERIOD_ms 5
#define FIND_MOTOR_INIT_POS 0

//################################################
// PARAMETRE A MODIFIER EN FONCTION DU N° ROBOT
#define ROS_DOMAIN_ID 10
//################################################

// Modes de fonctionnement
#define MODE_MANUEL 0
#define MODE_ALEATOIRE 1
#define MODE_SUIVI_CAMERA 2

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;

extern I2C_HandleTypeDef hi2c1;

//################### ASSERVISSEMENT (PI) #################
#define Te_L 5
#define tau_L 40
#define Ti_L (0.1*tau_L)
#define Ki_L (Te_L/Ti_L)
#define Kp_L 0.01

#define Te_R 5
#define tau_R 40
#define Ti_R  (0.1*tau_R)
#define Ki_R  (Te_R/Ti_R)
#define Kp_R  0.01

// PWM : 100 = repos, >100 avant, <100 arrière (période timer = 200)
#define DUTY_STOP 100
#define DUTY_SPAN 90            // saturation : duty dans [10 ; 190]

#define CONSIGNE_MAX 1000       // même plage que le slider de l'IHM

// Paramètres de détection d'obstacles
#define IR_THRESHOLD 2000
#define VL53_THRESHOLD 200

// Paramètres caméra : DOIVENT correspondre à la résolution publiée par camera_tracking (320x240)
#define w_cam 320
#define h_cam 240
#define CAM_DEADZONE 40         // demi-largeur (px) de la zone "cible centrée"
#define CAM_TIMEOUT_ms 500      // cible considérée perdue si pas de /camera/src_xy depuis 500 ms

// Mode aléatoire (durées en nombre de périodes de 5 ms)
#define RND_FWD_MIN   400       // 2 s
#define RND_FWD_MAX   1000      // 5 s
#define RND_TURN_MIN  100       // 0.5 s
#define RND_TURN_MAX  300       // 1.5 s
#define RND_BACK      120       // 0.6 s

// Courbe de vitesse (réponse indicielle) : 200 échantillons = 1 s
#define CURVE_LEN 200

//================================================================
// États du robot
//================================================================
typedef enum {
    AVANCER,
    TOURNER_GAUCHE,
    TOURNER_DROITE,
    RECULER,
    ARRET
} etat_t;

static const char* etat_names[] = {"AVANCE", "GAUCHE", "DROITE", "RECULE", "ARRET"};

//================================================================
// Données partagées entre tâches
//================================================================
struct SensorData {
    uint16_t vl53_distance;
    int ir_sensors[2];
    int motor_speeds[2];
    uint32_t timestamp;
};

// Écrite par robot_control_task (IR, vitesses) et sensor_data_collector_task (VL53)
// protégée par xDataMutex
static struct SensorData shared_sensor_data;
static SemaphoreHandle_t xDataMutex = NULL;

// Signal producteur -> consommateur : collector donne, analyzer prend
static SemaphoreHandle_t xNewDataSem = NULL;

// Bus I2C1 partagé entre le VL53L0X et l'écran LCD
static SemaphoreHandle_t xI2CMutex = NULL;

// Messages à publier préparés par collector/analyzer, publiés uniquement par microros_task
// (micro-ROS n'est pas thread-safe : un seul thread doit appeler rcl_publish)
static SemaphoreHandle_t xPubMutex = NULL;
static char pub_sensor_data_buf[ARRAY_LEN];
static volatile int pub_sensor_data_pending = 0;
static char pub_analysis_buf[ARRAY_LEN];
static volatile int pub_analysis_pending = 0;

//================================================================
// Variables globales (écrites par une seule tâche, lues par les autres)
//================================================================
volatile int obstacle_detected_avant = 0;
volatile int obstacle_detected_arriere = 0;

volatile int currentMode = MODE_MANUEL;
volatile etat_t etat_robot = ARRET;

// Commandes ROS
volatile char command_received = 's';

// Caméra
static float values_xy[2] = {0.0f, 0.0f};
static volatile uint32_t last_xy_tick = 0;

// Consigne globale (tr/min, contrôlable via ROS)
volatile int consigne_globale = 500;

// Vitesses mesurées
volatile int vitesse_mesuree = 0;
volatile int vitesse_L = 0;
volatile int vitesse_R = 0;

static int vl53_ok = 0;

int Left_first_index_reached = 0;
int Right_first_index_reached = 0;

// Courbe de vitesse : armée par la commande "c" sur /command/move,
// remplie au prochain démarrage en AVANCER, puis vidée sur UART2 par data_analyzer_task.
// Visible aussi dans Live Expressions (tab_speed_L / tab_speed_R / tab_cde).
int tab_speed_L[CURVE_LEN];
int tab_speed_R[CURVE_LEN];
int tab_cde[CURVE_LEN];
static volatile int curve_armed = 0;
static volatile int curve_recording = 0;
static volatile int curve_ready = 0;
static int curve_idx = 0;

// Déclarations des fonctions
void microros_task(void *argument);

//================================================================
// Parsing des messages
//================================================================
char process_command_data(const char* data) {
    if (data == NULL || strlen(data) == 0) {
        return '\0';
    }
    char first_char = data[0];
    if (first_char == 'f' || first_char == 'b' ||
        first_char == 'l' || first_char == 'r' ||
        first_char == 's' || first_char == 'c') {
        return first_char;
    }
    // 'v' + nombre : consigne seule
    return '\0';
}

// "f500" / "v500" -> 500 ; 0 si pas de nombre
int process_vitess_data(const char* data) {
    if (data == NULL || strlen(data) <= 1) {
        return 0;
    }
    const char* number_start = data + 1;
    int value = 0;
    int i = 0;
    while (number_start[i] >= '0' && number_start[i] <= '9') {
        value = value * 10 + (number_start[i] - '0');
        i++;
    }
    return value;
}

// "x=130.5,y=75.2" ou "130.5,75.2"
void get_xy(const char* data, float* xy_values) {
    if (xy_values == NULL) {
        return;
    }
    xy_values[0] = 0.0f;
    xy_values[1] = 0.0f;
    if (data == NULL) {
        return;
    }
    if (strstr(data, "x=") != NULL && strstr(data, "y=") != NULL) {
        sscanf(data, "x=%f,y=%f", &xy_values[0], &xy_values[1]);
    } else if (strchr(data, ',') != NULL) {
        sscanf(data, "%f,%f", &xy_values[0], &xy_values[1]);
    } else {
        sscanf(data, "%f", &xy_values[0]);
    }
}

static int rand_range(int min, int max)
{
    return min + (rand() % (max - min + 1));
}

static int clamp_duty(float duty)
{
    if (duty > DUTY_STOP + DUTY_SPAN) return DUTY_STOP + DUTY_SPAN;
    if (duty < DUTY_STOP - DUTY_SPAN) return DUTY_STOP - DUTY_SPAN;
    return (int)duty;
}

// Correcteur PI avec anti-windup (intégration conditionnelle)
static int pi_step(int consigne, int mesure, float kp, float ki, float* ui)
{
    int err = consigne - mesure;
    float up = kp * err;
    float ui_new = *ui + kp * ki * err;
    float duty = DUTY_STOP + up + ui_new;
    // On n'intègre que si la commande n'est pas saturée.
    // La comparaison se fait sur le float : clamp_duty() tronque en int,
    // donc (float)clamp_duty(duty) == duty était presque toujours faux et bloquait l'intégrateur.
    if (duty <= DUTY_STOP + DUTY_SPAN && duty >= DUTY_STOP - DUTY_SPAN) {
        *ui = ui_new;
    }
    return clamp_duty(duty);
}

//========================================================================
// TÂCHE 1 : CONTRÔLE DU ROBOT (période 5 ms, priorité la plus haute)
//========================================================================
static void robot_control_task(void *pvParameters)
{
    int speedL = 0, speedR = 0;
    float uiL = 0.0f, uiR = 0.0f;
    int tab_ir[2];
    uint16_t vl53 = 0xFFFF;
    etat_t current_etat = ARRET;
    etat_t previous_etat = ARRET;
    int previous_mode = -1;
    int rnd_timer = 0;
    int rnd_escape = 0;     // 1 = manoeuvre d'évitement en cours
    int consL = 0, consR = 0;

    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        // Période d'échantillonnage stricte (indépendante du temps de calcul)
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(SAMPLING_PERIOD_ms));
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 1);

        // --- Acquisition ---
        // quadEncoder_GetSpeedX() doit être appelée exactement une fois par période : seule cette tâche l'appelle.
        // Sur ce robot, les codeurs sont croisés : la fonction "R" mesure la roue gauche et inversement
        speedL = quadEncoder_GetSpeedR();
        speedR = quadEncoder_GetSpeedL();
        vitesse_L = speedL;
        vitesse_R = speedR;
        vitesse_mesuree = (speedL + speedR) / 2;

        captDistIR_Get(tab_ir);   // ADC utilisé uniquement par cette tâche

        // Échange avec les autres tâches (VL53 lu par collector sur I2C)
        if (xSemaphoreTake(xDataMutex, 0) == pdTRUE) {
            vl53 = shared_sensor_data.vl53_distance;
            shared_sensor_data.ir_sensors[0] = tab_ir[0];
            shared_sensor_data.ir_sensors[1] = tab_ir[1];
            shared_sensor_data.motor_speeds[0] = speedL;
            shared_sensor_data.motor_speeds[1] = speedR;
            xSemaphoreGive(xDataMutex);
        }

        int obs_av = (tab_ir[0] > IR_THRESHOLD || tab_ir[1] > IR_THRESHOLD);
        int obs_ar = vl53_ok && (vl53 < VL53_THRESHOLD);
        obstacle_detected_avant = obs_av;
        obstacle_detected_arriere = obs_ar;

        int mode = currentMode;
        int consigne = consigne_globale;
        int turn_speed = consigne / 2;

        //=================== LOGIQUE SELON LE MODE ===================
        if (mode != previous_mode) {
            current_etat = ARRET;
            if (mode == MODE_ALEATOIRE) {
                srand(HAL_GetTick() ^ (tab_ir[0] << 8) ^ tab_ir[1]);
                current_etat = AVANCER;
                rnd_timer = rand_range(RND_FWD_MIN, RND_FWD_MAX);
                rnd_escape = 0;
            }
            previous_mode = mode;
        }

        switch (mode) {
            case MODE_MANUEL:
                switch (command_received) {
                    case 'f': current_etat = AVANCER; break;
                    case 'b': current_etat = RECULER; break;
                    case 'l': current_etat = TOURNER_GAUCHE; break;
                    case 'r': current_etat = TOURNER_DROITE; break;
                    case 's':
                    default:  current_etat = ARRET; break;
                }
                // Sécurité : on bloque seulement le mouvement vers l'obstacle
                // (on peut toujours tourner sur place ou s'éloigner)
                if (current_etat == AVANCER && obs_av) current_etat = ARRET;
                if (current_etat == RECULER && obs_ar) current_etat = ARRET;
                break;

            case MODE_ALEATOIRE:
                if (obs_av && !rnd_escape && current_etat == AVANCER) {
                    // Obstacle devant : recule (si possible) puis tourne d'un côté aléatoire
                    rnd_escape = 1;
                    if (!obs_ar) {
                        current_etat = RECULER;
                        rnd_timer = RND_BACK;
                    } else {
                        current_etat = (rand() & 1) ? TOURNER_GAUCHE : TOURNER_DROITE;
                        rnd_timer = rand_range(RND_TURN_MIN, RND_TURN_MAX);
                    }
                } else if (current_etat == RECULER && obs_ar) {
                    current_etat = (rand() & 1) ? TOURNER_GAUCHE : TOURNER_DROITE;
                    rnd_timer = rand_range(RND_TURN_MIN, RND_TURN_MAX);
                }

                if (--rnd_timer <= 0) {
                    if (current_etat == RECULER) {
                        current_etat = (rand() & 1) ? TOURNER_GAUCHE : TOURNER_DROITE;
                        rnd_timer = rand_range(RND_TURN_MIN, RND_TURN_MAX);
                    } else if (current_etat == AVANCER) {
                        // Changement de direction régulier, même sans obstacle
                        current_etat = (rand() & 1) ? TOURNER_GAUCHE : TOURNER_DROITE;
                        rnd_timer = rand_range(RND_TURN_MIN, RND_TURN_MAX);
                    } else {
                        current_etat = AVANCER;
                        rnd_timer = rand_range(RND_FWD_MIN, RND_FWD_MAX);
                        rnd_escape = 0;
                    }
                }
                break;

            case MODE_SUIVI_CAMERA:
            {
                float x;
                taskENTER_CRITICAL();
                x = values_xy[0];
                float y = values_xy[1];
                taskEXIT_CRITICAL();
                int lost = (x == 0.0f && y == 0.0f) ||
                           ((HAL_GetTick() - last_xy_tick) > CAM_TIMEOUT_ms);
                turn_speed = consigne / 3;   // rotation plus douce pour limiter les oscillations

                if (obs_av || lost) {
                    current_etat = ARRET;
                } else if (x > (w_cam / 2 + CAM_DEADZONE)) {
                    current_etat = TOURNER_DROITE;
                } else if (x < (w_cam / 2 - CAM_DEADZONE)) {
                    current_etat = TOURNER_GAUCHE;
                } else {
                    current_etat = AVANCER;
                }
                break;
            }
        }

        // Reset des intégrateurs à chaque changement d'état
        if (current_etat != previous_etat) {
            uiL = 0.0f;
            uiR = 0.0f;
            if (current_etat == AVANCER && curve_armed) {
                curve_armed = 0;
                curve_idx = 0;
                curve_recording = 1;
            }
            previous_etat = current_etat;
        }
        etat_robot = current_etat;

        //=================== CONSIGNES ROUES ===================
        switch (current_etat) {
            case AVANCER:        consL =  consigne;     consR =  consigne;     break;
            case RECULER:        consL = -consigne / 2; consR = -consigne / 2; break;
            case TOURNER_GAUCHE: consL = -turn_speed;   consR =  turn_speed;   break;
            case TOURNER_DROITE: consL =  turn_speed;   consR = -turn_speed;   break;
            case ARRET:
            default:             consL = 0;             consR = 0;             break;
        }

        //=================== COMMANDE MOTEURS (boucle fermée) ===================
        if (current_etat == ARRET) {
            uiL = 0.0f;
            uiR = 0.0f;
            motorLeft_SetDuty(DUTY_STOP);
            motorRight_SetDuty(DUTY_STOP);
        } else {
            motorLeft_SetDuty(pi_step(consL, speedL, Kp_L, Ki_L, &uiL));
            motorRight_SetDuty(pi_step(consR, speedR, Kp_R, Ki_R, &uiR));
        }

        // Enregistrement de la réponse indicielle
        if (curve_recording) {
            tab_cde[curve_idx] = consL;
            tab_speed_L[curve_idx] = speedL;
            tab_speed_R[curve_idx] = speedR;
            if (++curve_idx >= CURVE_LEN) {
                curve_recording = 0;
                curve_ready = 1;
            }
        }

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 0);
    }
}

//========================================================================
// TÂCHE 2 : AFFICHAGE LCD
//========================================================================
static void displayTask(void *pvParameters)
{
    int lastMode = -1;
    etat_t lastEtat = (etat_t)-1;

    xSemaphoreTake(xI2CMutex, portMAX_DELAY);
    groveLCD_begin(16, 2, 0);
    HAL_Delay(100);
    groveLCD_display();
    groveLCD_setCursor(0, 0);
    groveLCD_term_printf("Robot Ready");
    xSemaphoreGive(xI2CMutex);

    for (;;) {
        int mode = currentMode;
        etat_t etat = etat_robot;
        if (mode != lastMode || etat != lastEtat) {
            xSemaphoreTake(xI2CMutex, portMAX_DELAY);
            if (mode != lastMode) {
                groveLCD_setCursor(0, 0);
                groveLCD_term_printf("                ");
                groveLCD_setCursor(0, 0);
                switch (mode) {
                    case MODE_MANUEL:       groveLCD_term_printf("Mode Manuel");    break;
                    case MODE_ALEATOIRE:    groveLCD_term_printf("Mode Aleatoire"); break;
                    case MODE_SUIVI_CAMERA: groveLCD_term_printf("Mode Tracking");  break;
                    default:                groveLCD_term_printf("Mode: ERROR");    break;
                }
            }
            groveLCD_setCursor(0, 1);
            groveLCD_term_printf("                ");
            groveLCD_setCursor(0, 1);
            groveLCD_term_printf("Etat: %s", etat_names[etat]);
            xSemaphoreGive(xI2CMutex);
            lastMode = mode;
            lastEtat = etat;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

//========================================================================
// TÂCHE 3 : COLLECTEUR DE DONNÉES CAPTEURS (producteur, 50 ms)
//   - lit le VL53L0X (I2C partagé avec le LCD -> xI2CMutex)
//   - met à jour shared_sensor_data (xDataMutex)
//   - prépare le message /diagnostic/sensor_data (xPubMutex)
//   - signale l'analyseur (xNewDataSem)
//========================================================================
static void sensor_data_collector_task(void *pvParameters)
{
    struct SensorData snapshot;
    uint32_t cycle = 0;
    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50));

        uint16_t vl53 = 0xFFFF;
        if (vl53_ok) {
            xSemaphoreTake(xI2CMutex, portMAX_DELAY);
            vl53 = VL53L0X_readRangeContinuousMillimeters();
            xSemaphoreGive(xI2CMutex);
        }

        xSemaphoreTake(xDataMutex, portMAX_DELAY);
        shared_sensor_data.vl53_distance = vl53;
        shared_sensor_data.timestamp = HAL_GetTick();
        snapshot = shared_sensor_data;
        xSemaphoreGive(xDataMutex);

        // Signale à l'analyseur qu'une nouvelle donnée est disponible
        xSemaphoreGive(xNewDataSem);

        // Publication diagnostic à 5 Hz (le lien série micro-ROS à 115200 bauds est limité)
        if (++cycle % 4 == 0) {
            xSemaphoreTake(xPubMutex, portMAX_DELAY);
            snprintf(pub_sensor_data_buf, ARRAY_LEN,
                     "vl53=%d,ir_left=%d,ir_right=%d,motor_left=%d,motor_right=%d,timestamp=%lu",
                     snapshot.vl53_distance,
                     snapshot.ir_sensors[0], snapshot.ir_sensors[1],
                     snapshot.motor_speeds[0], snapshot.motor_speeds[1],
                     (unsigned long)snapshot.timestamp);
            pub_sensor_data_pending = 1;
            xSemaphoreGive(xPubMutex);
        }
    }
}

//========================================================================
// TÂCHE 4 : ANALYSEUR DE DONNÉES (consommateur)
//   attend xNewDataSem, analyse toutes les 2 s, envoie les alertes
//========================================================================
static void post_analysis(const char* fmt, int value)
{
    xSemaphoreTake(xPubMutex, portMAX_DELAY);
    snprintf(pub_analysis_buf, ARRAY_LEN, fmt, value);
    pub_analysis_pending = 1;
    xSemaphoreGive(xPubMutex);
    printf("ANALYZER: ");
    printf(fmt, value);
    printf("\n\r");
}

static void data_analyzer_task(void *pvParameters)
{
    struct SensorData local_data;
    uint32_t analysis_counter = 0;

    for (;;)
    {
        // Synchronisation : bloqué jusqu'à ce que le collecteur produise une donnée
        if (xSemaphoreTake(xNewDataSem, pdMS_TO_TICKS(1000)) != pdTRUE) {
            post_analysis("WARNING - Données anciennes (%d ms)", 1000);
            continue;
        }

        xSemaphoreTake(xDataMutex, portMAX_DELAY);
        local_data = shared_sensor_data;
        xSemaphoreGive(xDataMutex);

        // Courbe de vitesse prête : envoi CSV sur UART2 (tâche basse priorité)
        if (curve_ready) {
            printf("CURVE_BEGIN (Te=%d ms) i,consigne,speedL,speedR\n\r", SAMPLING_PERIOD_ms);
            for (int i = 0; i < CURVE_LEN; i++) {
                printf("CURVE,%d,%d,%d,%d\n\r", i, tab_cde[i], tab_speed_L[i], tab_speed_R[i]);
            }
            printf("CURVE_END\n\r");
            curve_ready = 0;
        }

        if (++analysis_counter % 40 != 0) {   // 40 x 50 ms = 2 s
            continue;
        }

        printf("STATE: mode=%d etat=%s consigne=%d vL=%d vR=%d vl53=%d ir=[%d,%d] heap=%u\n\r",
               currentMode, etat_names[etat_robot], consigne_globale,
               local_data.motor_speeds[0], local_data.motor_speeds[1],
               local_data.vl53_distance, local_data.ir_sensors[0], local_data.ir_sensors[1],
               (unsigned)xPortGetFreeHeapSize());

        if (vl53_ok && local_data.vl53_distance < 100) {
            post_analysis("OBSTACLE TRÈS PROCHE! Distance=%d mm", local_data.vl53_distance);
        } else if (vl53_ok && local_data.vl53_distance < VL53_THRESHOLD) {
            post_analysis("Obstacle détecté à %d mm", local_data.vl53_distance);
        }

        int ir_max = (local_data.ir_sensors[0] > local_data.ir_sensors[1]) ?
                     local_data.ir_sensors[0] : local_data.ir_sensors[1];
        if (ir_max > IR_THRESHOLD) {
            post_analysis("Capteur IR actif - Valeur max: %d", ir_max);
        }

        // Écart de vitesse anormal uniquement en ligne droite
        if (etat_robot == AVANCER || etat_robot == RECULER) {
            int speed_diff = abs(local_data.motor_speeds[0] - local_data.motor_speeds[1]);
            if (speed_diff > 50) {
                post_analysis("Différence vitesse moteurs importante: %d", speed_diff);
            }
        }

        uint32_t data_age = HAL_GetTick() - local_data.timestamp;
        if (data_age > 1000) {
            post_analysis("WARNING - Données anciennes (%d ms)", (int)data_age);
        }
    }
}

//=========================================================================
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_I2C1_Init();

    motorCommand_Init();
    quadEncoder_Init();
    captDistIR_Init();

    HAL_Delay(500);

    // Affichage via UART2 sur Terminal série (115200 bauds, /dev/ttyACM0)
    printf("=== Robot STM32 avec micro-ROS (ROS_DOMAIN_ID=%d) ===\n\r", ROS_DOMAIN_ID);

    VL53L0X_init();
    if (VL53L0X_validateInterface() == 0) {
        vl53_ok = 1;
        printf("VL53L0X OK\n\r");
    } else {
        vl53_ok = 0;
        printf("!! PROBLEME VL53L0X : capteur arriere ignore !!\n\r");
    }
    VL53L0X_startContinuous(0);
    HAL_Delay(50);

#if FIND_MOTOR_INIT_POS
    printf("Initialisation encodeurs...\n\r");
    Left_first_index_reached = 0;
    while (Left_first_index_reached != 1) {
        motorLeft_SetDuty(130);
        HAL_Delay(SAMPLING_PERIOD_ms);
        quadEncoder_GetSpeedL();
    }
    Right_first_index_reached = 0;
    while (Right_first_index_reached != 1) {
        motorRight_SetDuty(130);
        HAL_Delay(SAMPLING_PERIOD_ms);
        quadEncoder_GetSpeedR();
    }
    motorLeft_SetDuty(DUTY_STOP);
    motorRight_SetDuty(DUTY_STOP);
    HAL_Delay(200);
    printf("Encodeurs initialisés\n\r");
#endif

    osKernelInitialize();

    // ============ OBJETS DE SYNCHRONISATION ============
    xDataMutex  = xSemaphoreCreateMutex();
    xI2CMutex   = xSemaphoreCreateMutex();
    xPubMutex   = xSemaphoreCreateMutex();
    xNewDataSem = xSemaphoreCreateBinary();
    if (!xDataMutex || !xI2CMutex || !xPubMutex || !xNewDataSem) {
        printf("ERREUR: creation des objets de synchronisation\n\r");
        while (1);
    }
    shared_sensor_data.vl53_distance = 0xFFFF;

    printf("Heap libre avant creation des taches: %u bytes\n\r", (unsigned)xPortGetFreeHeapSize());

    // ============ CRÉATION DES TÂCHES (stack en mots de 4 octets) ============
    int failed = 0;
    if (xTaskCreate(robot_control_task,         "robot_control",    512,  NULL, 28, NULL) != pdPASS) failed++;
    if (xTaskCreate(sensor_data_collector_task, "sensor_collector", 512,  NULL, 27, NULL) != pdPASS) failed++;
    if (xTaskCreate(microros_task,              "microros_task",    2500, NULL, 25, NULL) != pdPASS) failed++;
    if (xTaskCreate(data_analyzer_task,         "data_analyzer",    512,  NULL, 24, NULL) != pdPASS) failed++;
    if (xTaskCreate(displayTask,                "display_task",     384,  NULL, 23, NULL) != pdPASS) failed++;
    if (failed) {
        printf("ERREUR: %d tache(s) non creee(s) (augmenter configTOTAL_HEAP_SIZE)\n\r", failed);
    }

    printf("Heap libre apres creation des taches: %u bytes\n\r", (unsigned)xPortGetFreeHeapSize());
    printf("=== DEMARRAGE DU SYSTEME ===\n\r");
    osKernelStart();

    printf("ERREUR: osKernelStart() a retourne!\n\r");
    while (1) {}
}

//=========================================================================
// Fonctions de transport micro-ROS
bool cubemx_transport_open(struct uxrCustomTransport * transport);
bool cubemx_transport_close(struct uxrCustomTransport * transport);
size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err);
size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err);

void * microros_allocate(size_t size, void * state);
void microros_deallocate(void * pointer, void * state);
void * microros_reallocate(void * pointer, size_t size, void * state);
void * microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void * state);

//=========================================================================
// Callbacks ROS (exécutés dans microros_task)
//=========================================================================
void subscription_handle_mode(const void * msgin)
{
    const std_msgs__msg__String * msg = (const std_msgs__msg__String *)msgin;
    if (msg->data.size == 0) return;

    switch (msg->data.data[0]) {
        case '0':
            command_received = 's';
            currentMode = MODE_MANUEL;
            break;
        case '1': currentMode = MODE_ALEATOIRE;    break;
        case '2': currentMode = MODE_SUIVI_CAMERA; break;
        default: return;
    }
    printf("*** Mode -> %d ***\n\r", currentMode);
}

void subscription_handle_command(const void * msgin)
{
    const std_msgs__msg__String * msg = (const std_msgs__msg__String *)msgin;
    char cmd = process_command_data(msg->data.data);
    int spd = process_vitess_data(msg->data.data);

    // Toute commande portant une valeur met à jour la consigne ("v500", "f500"...)
    if (spd > 0 && cmd != 's') {
        consigne_globale = (spd > CONSIGNE_MAX) ? CONSIGNE_MAX : spd;
    }

    if (cmd == 's') {
        // Arrêt d'urgence : valable dans tous les modes, retour en mode manuel
        command_received = 's';
        currentMode = MODE_MANUEL;
    } else if (cmd == 'c') {
        curve_armed = 1;
        printf("*** Courbe de vitesse armee : envoyer 'f' pour l'enregistrer ***\n\r");
    } else if (cmd != '\0' && currentMode == MODE_MANUEL) {
        command_received = cmd;
    }
}

void subscription_camera_callback(const void * msgin)
{
    const std_msgs__msg__String * msg = (const std_msgs__msg__String *)msgin;
    float xy[2];
    get_xy(msg->data.data, xy);
    taskENTER_CRITICAL();
    values_xy[0] = xy[0];
    values_xy[1] = xy[1];
    taskEXIT_CRITICAL();
    last_xy_tick = HAL_GetTick();
}

static void init_string_msg(std_msgs__msg__String* m)
{
    m->data.data = (char *) malloc(ARRAY_LEN * sizeof(char));
    m->data.data[0] = '\0';
    m->data.size = 0;
    m->data.capacity = ARRAY_LEN;
}

//=========================================================================
// TÂCHE micro-ROS : seule tâche qui appelle rcl_publish / l'executor
//=========================================================================
void microros_task(void *argument)
{
    printf("=== DEMARRAGE MICRO-ROS ===\n\r");

    rmw_uros_set_custom_transport(true, (void *) &huart1, cubemx_transport_open, cubemx_transport_close, cubemx_transport_write, cubemx_transport_read);

    rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
    freeRTOS_allocator.allocate = microros_allocate;
    freeRTOS_allocator.deallocate = microros_deallocate;
    freeRTOS_allocator.reallocate = microros_reallocate;
    freeRTOS_allocator.zero_allocate = microros_zero_allocate;

    if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
        printf("ERREUR: Allocation memoire\n\r");
        vTaskDelete(NULL);
    }

    rclc_support_t support;
    rcl_allocator_t allocator = rcl_get_default_allocator();

    rcl_node_t node;
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    rcl_init_options_init(&init_options, allocator);
    rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID);

    // L'agent doit tourner sur la RPI : on réessaie tant qu'il n'est pas joignable
    while (rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator) != RCL_RET_OK) {
        printf("micro-ROS: agent introuvable, nouvel essai...\n\r");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    rclc_node_init_default(&node, "STM32_Robot_Node", "", &support);
    printf("Node STM32_Robot_Node cree (domain %d)\n\r", ROS_DOMAIN_ID);

    // Publishers
    rcl_publisher_t publisherSpeed, publisherObstacle, publisherSensorData, publisherAnalysis;
    std_msgs__msg__String sensor_speed_msg, sensor_obs_msg, sensor_data_msg, analysis_msg;
    rclc_publisher_init_default(&publisherSpeed,      &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/sensor/motor_speed");
    rclc_publisher_init_default(&publisherObstacle,   &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/sensor/receive_obstacle");
    rclc_publisher_init_default(&publisherSensorData, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/diagnostic/sensor_data");
    rclc_publisher_init_default(&publisherAnalysis,   &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/diagnostic/analysis");

    // Subscribers
    rcl_subscription_t subscriberMode, subscriberMove, subscriberCamera;
    std_msgs__msg__String str_msg1, str_msg2, str_msg3;
    rclc_subscription_init_default(&subscriberMode,   &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/command/mode");
    rclc_subscription_init_default(&subscriberMove,   &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/command/move");
    rclc_subscription_init_default(&subscriberCamera, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/camera/src_xy");

    init_string_msg(&sensor_speed_msg);
    init_string_msg(&sensor_obs_msg);
    init_string_msg(&sensor_data_msg);
    init_string_msg(&analysis_msg);
    init_string_msg(&str_msg1);
    init_string_msg(&str_msg2);
    init_string_msg(&str_msg3);

    rclc_executor_t executor;
    rclc_executor_init(&executor, &support.context, 3, &allocator);
    rclc_executor_add_subscription(&executor, &subscriberMode,   &str_msg1, &subscription_handle_mode,      ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &subscriberMove,   &str_msg2, &subscription_handle_command,   ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &subscriberCamera, &str_msg3, &subscription_camera_callback,  ON_NEW_DATA);

    printf("=== MICRO-ROS PRET ===\n\r");

    uint32_t last_pub = 0;
    for (;;)
    {
        uint32_t now = HAL_GetTick();

        // Vitesse + obstacles à 10 Hz (suffisant pour l'IHM, ne sature pas l'UART)
        if (now - last_pub >= 100) {
            last_pub = now;

            snprintf(sensor_speed_msg.data.data, ARRAY_LEN, "speed=#%d,consigne=#%d",
                     (int)vitesse_mesuree, (int)consigne_globale);
            sensor_speed_msg.data.size = strlen(sensor_speed_msg.data.data);
            rcl_publish(&publisherSpeed, &sensor_speed_msg, NULL);

            snprintf(sensor_obs_msg.data.data, ARRAY_LEN, "front_obstacle=#%d,rear_obstacle=#%d",
                     (int)obstacle_detected_avant, (int)obstacle_detected_arriere);
            sensor_obs_msg.data.size = strlen(sensor_obs_msg.data.data);
            rcl_publish(&publisherObstacle, &sensor_obs_msg, NULL);
        }

        // Messages préparés par collector / analyzer
        int send_data = 0, send_analysis = 0;
        xSemaphoreTake(xPubMutex, portMAX_DELAY);
        if (pub_sensor_data_pending) {
            strncpy(sensor_data_msg.data.data, pub_sensor_data_buf, ARRAY_LEN);
            pub_sensor_data_pending = 0;
            send_data = 1;
        }
        if (pub_analysis_pending) {
            strncpy(analysis_msg.data.data, pub_analysis_buf, ARRAY_LEN);
            pub_analysis_pending = 0;
            send_analysis = 1;
        }
        xSemaphoreGive(xPubMutex);

        if (send_data) {
            sensor_data_msg.data.data[ARRAY_LEN - 1] = '\0';
            sensor_data_msg.data.size = strlen(sensor_data_msg.data.data);
            rcl_publish(&publisherSensorData, &sensor_data_msg, NULL);
        }
        if (send_analysis) {
            analysis_msg.data.data[ARRAY_LEN - 1] = '\0';
            analysis_msg.data.size = strlen(analysis_msg.data.data);
            rcl_publish(&publisherAnalysis, &analysis_msg, NULL);
        }

        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
        osDelay(5);
    }
}

//=========================================================================
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4) {
        HAL_IncTick();
    }
}

//=========================================================================
void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

//=========================================================================
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
