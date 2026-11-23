/**
 * @file app_shared.h
 * @brief Tipos de mensajes y recursos de IPC compartidos entre app.c y las tasks.
 */

#ifndef APP_SHARED_H
#define APP_SHARED_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mensaje publicado por task_sensor con la última medición de todos los sensores.
 */
typedef struct {
    float temperatura_c; /* corregida con la calibración */
    float ph;
    float tds_ppm;
    float turbidez_ntu;
    float temp_raw_c;    /* DS18B20 sin corregir */
    float v_ph;          /* tensiones filtradas (V) */
    float v_tds;
    float v_turb;        /* en la salida del módulo (antes del divisor) */
    bool tds_saturado;   /* salida del módulo de TDS saturada: tds_ppm es un mínimo */
    bool valid_temp;
    bool valid_ph;
    bool valid_tds;
    bool valid_ntu;
    bool valid; /* AND de los valid_* */
    int64_t t_us; /* instante de la medición (esp_timer, monotónico) */
} sensor_data_t;

/**
 * @brief Mensaje publicado por task_power con el estado de la alimentación.
 */
typedef struct {
    float battery_voltage;
    uint8_t battery_percent;
    bool charging;
    bool present; /* tensión dentro del rango de una celda: hay batería conectada */
    bool valid;   /* lectura del ADC exitosa */
    int64_t t_us; /* instante de la medición (esp_timer, monotónico) */
} power_event_t;

/**
 * @brief Mensaje publicado por task_connect con el estado de conectividad WiFi.
 */
typedef struct {
    bool conectado;
    bool aprovisionando;
    uint8_t senal; /* nivel de señal 0..3 (0 sin conexión) */
} connect_event_t;

/**
 * @brief Sensor destino de un comando de calibración.
 */
typedef enum {
    CALIB_SENSOR_TEMP = 0,
    CALIB_SENSOR_PH,
    CALIB_SENSOR_TDS,
    CALIB_SENSOR_TURB,
    CALIB_SENSOR_BAT,
} calib_sensor_t;

typedef enum {
    CALIB_ACTION_POINT = 0,
    CALIB_ACTION_RESET,
    CALIB_ACTION_CANCEL,
} calib_action_t;

/**
 * @brief Punto de calibración. También se usa como bit en las máscaras de puntos (CALIB_POINT_BIT).
 */
typedef enum {
    CALIB_POINT_NONE = 0,
    CALIB_POINT_TEMP_BAJO,
    CALIB_POINT_TEMP_ALTO,
    CALIB_POINT_PH_4,
    CALIB_POINT_PH_7,
    CALIB_POINT_PH_10,
    CALIB_POINT_TURB_CLEAR,
} calib_point_t;

#define CALIB_POINT_BIT(p) ((uint8_t)(1u << (p)))

typedef enum {
    CALIB_ERR_NONE = 0,
    CALIB_ERR_SISTEMA,         /* sistema en ERROR: no se calibra */
    CALIB_ERR_OCUPADO,         /* otra espera en curso o cola llena */
    CALIB_ERR_SESION_TEMP,     /* punto de otro sensor con la sesión de temperatura abierta */
    CALIB_ERR_SESION_PH,       /* punto de otro sensor con la sesión de pH abierta */
    CALIB_ERR_LECTURA,         /* fallo de lectura durante la espera */
    CALIB_ERR_INESTABLE,       /* no se estabilizó en el tiempo límite */
    CALIB_ERR_CANCELADO,       /* cancelado durante la espera */
    CALIB_ERR_TEMP_RANGO,      /* solución fuera del rango de temperatura */
    CALIB_ERR_REF_RANGO,       /* referencia del operador fuera de rango */
    CALIB_ERR_FALTA_BAJO,      /* temperatura: punto alto sin punto bajo vigente */
    CALIB_ERR_PUNTO_INVALIDO,  /* pH: punto distinto de 4, 7 o 10 */
    CALIB_ERR_NO_CORRESPONDE,  /* la lectura no corresponde al punto pedido */
    CALIB_ERR_PUNTOS_CERCANOS, /* temperatura: puntos muy cercanos */
    CALIB_ERR_RANGO,           /* constante calculada fuera de los límites */
    CALIB_ERR_RANGO_SENSOR,    /* TDS: sonda fuera del agua o salida saturada */
    CALIB_ERR_NVS,             /* no se pudo persistir */
} calib_err_t;

/**
 * @brief Comando de calibración (desde MQTT o, a futuro, un botón).
 *
 * ref: temperatura (punto alto) -> lectura del termómetro (°C); TDS -> EC del patrón a 25 °C (uS/cm);
 *      batería -> tensión medida en BAT+ (V); resto -> sin uso.
 */
typedef struct {
    calib_sensor_t sensor;
    calib_action_t action;
    calib_point_t point;
    float ref;
} calib_cmd_t;

#define CALIB_ACK_AUX_N 3

/**
 * @brief Respuesta a un comando de calibración: intermedia (esperando) o final.
 *
 * Los campos en NAN no se publican. value y aux según el sensor:
 *   temp: value = T_raw (bajo) o ganancia (alto);  aux = {offset_c}
 *   ph:   value = V del punto;                     aux = {tension_ph7_v, pct_acida, pct_basica}
 *   tds:  value = K;                               aux = {v}
 *   turb: value = V_limpia (salida del módulo)
 *   bat:  value = factor k;                        aux = {v_medida}
 */
typedef struct {
    calib_cmd_t cmd;
    bool esperando;
    bool ok;
    calib_err_t err;
    float value;
    float aux[CALIB_ACK_AUX_N];
    float temp;
    bool has_faltan;
    uint8_t faltan; /* pH: máscara CALIB_POINT_BIT de los puntos que faltan */
} calib_ack_t;

static inline void calib_ack_init(calib_ack_t *a, const calib_cmd_t *cmd)
{
    *a = (calib_ack_t){ .cmd = *cmd, .value = NAN, .temp = NAN };
    for (int i = 0; i < CALIB_ACK_AUX_N; i++) {
        a->aux[i] = NAN;
    }
}

/**
 * @brief Estado de calibración de los sensores de task_sensor (para calibracion/estado).
 */
typedef struct {
    struct { bool calibrado; float ganancia; float offset_c; } temp;
    struct {
        bool calibrado;
        float tension_ph7_v;
        float pendiente_acida_v_ph;
        float pendiente_basica_v_ph;
        float pct_acida;
        float pct_basica;
    } ph;
    struct { bool calibrado; float constante_k; } tds;
    struct { bool calibrado; float tension_agua_limpia_v; } turb;
    struct {
        bool abierta;
        calib_sensor_t sensor;
        uint8_t puntos; /* máscara CALIB_POINT_BIT de los puntos tomados */
    } sesion;
} calib_estado_sensor_t;

/**
 * @brief Estado de calibración de la batería (task_power).
 */
typedef struct {
    bool calibrado;
    float factor_k;
} calib_estado_bat_t;

/**
 * @brief Estados posibles de la máquina de estados principal (task_system).
 */
typedef enum {
    SYSTEM_STATE_ACTIVO = 0,
    SYSTEM_STATE_BAT_BAJA,
    SYSTEM_STATE_ERROR,
} system_state_t;

#define SYSTEM_STATE_BIT_ACTIVO (1 << 0)
#define SYSTEM_STATE_BIT_BAT_BAJA (1 << 1)
#define SYSTEM_STATE_BIT_ERROR  (1 << 2)
#define SYSTEM_STATE_BIT_ALL    (SYSTEM_STATE_BIT_ACTIVO | SYSTEM_STATE_BIT_BAT_BAJA | SYSTEM_STATE_BIT_ERROR)

/* Fuente de alimentación (independiente del estado): con batería opera en bajo consumo. */
#define SYSTEM_ALIM_BIT_EXTERNA (1 << 3)
#define SYSTEM_ALIM_BIT_BATERIA (1 << 4)
#define SYSTEM_ALIM_BIT_ALL     (SYSTEM_ALIM_BIT_EXTERNA | SYSTEM_ALIM_BIT_BATERIA)

/* Calibración en curso. Cada bit lo pone la tarea dueña del estado y lo consulta la otra
 * antes de empezar un punto: se calibra un sensor a la vez. */
#define CALIB_BIT_ESPERA      (1 << 5) /* task_sensor: espera de estabilidad */
#define CALIB_BIT_SESION_TEMP (1 << 6) /* task_sensor: sesión de temperatura abierta */
#define CALIB_BIT_SESION_PH   (1 << 7) /* task_sensor: sesión de pH abierta */
#define CALIB_BIT_BAT         (1 << 8) /* task_power: medición de calibración */
#define CALIB_BIT_SENSOR_ALL  (CALIB_BIT_ESPERA | CALIB_BIT_SESION_TEMP | CALIB_BIT_SESION_PH)

extern QueueHandle_t sensor_data_queue;
extern QueueHandle_t power_event_queue;
extern QueueHandle_t connect_event_queue;
extern EventGroupHandle_t system_state_event_group;

/* Colas de fan-out hacia task_mqtt (no interfieren con los consumidores de
 * display/system: los productores hacen un xQueueOverwrite adicional). */
extern QueueHandle_t sensor_data_mqtt_queue;
extern QueueHandle_t power_event_mqtt_queue;

/* Fan-out de batería hacia task_display (power_event_queue la consume task_system). */
extern QueueHandle_t power_event_display_queue;

/* Buzón: cola de largo 1 que el productor actualiza con xQueueOverwrite (solo vale el último dato). */
#define APP_MAILBOX_LEN 1
#define CALIB_QUEUE_LEN 4
#define BINARY_SEM_LEN  1

/* Un queue set debe tener como largo la suma de los largos de sus miembros. */
#define MQTT_QUEUE_SET_LEN (APP_MAILBOX_LEN   /* sensor_data_mqtt_queue */    \
                          + APP_MAILBOX_LEN   /* power_event_mqtt_queue */    \
                          + CALIB_QUEUE_LEN   /* calib_ack_queue */           \
                          + APP_MAILBOX_LEN   /* calib_estado_sensor_queue */ \
                          + APP_MAILBOX_LEN   /* calib_estado_bat_queue */    \
                          + BINARY_SEM_LEN)   /* semáforo de conexión de task_mqtt */

extern QueueHandle_t calib_cmd_queue;     /* -> task_sensor */
extern QueueHandle_t calib_bat_queue;     /* -> task_power */
extern QueueHandle_t calib_ack_queue;
extern QueueHandle_t calib_estado_sensor_queue; /* task_sensor -> task_mqtt (largo 1, overwrite) */
extern QueueHandle_t calib_estado_bat_queue;    /* task_power -> task_mqtt (largo 1, overwrite) */

/* Conjunto de las colas que consume task_mqtt (sensores, batería, acks y estado de calibración). */
extern QueueSetHandle_t mqtt_queue_set;

#ifdef __cplusplus
}
#endif

#endif /* APP_SHARED_H */
