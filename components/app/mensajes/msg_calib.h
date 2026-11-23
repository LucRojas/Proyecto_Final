/**
 * @file msg_calib.h
 * @brief Mensajes de calibración: comandos, respuestas (acks) y estado de las constantes.
 */

#ifndef MSG_CALIB_H
#define MSG_CALIB_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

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

#define CALIB_SENSOR_N (CALIB_SENSOR_BAT + 1)

typedef enum {
    CALIB_ACCION_PUNTO = 0,
    CALIB_ACCION_RESTAURAR,
    CALIB_ACCION_CANCELAR,
} calib_accion_t;

/**
 * @brief Punto de calibración. También se usa como bit en las máscaras de puntos (CALIB_PUNTO_BIT).
 */
typedef enum {
    CALIB_PUNTO_NINGUNO = 0,
    CALIB_PUNTO_TEMP_BAJO,
    CALIB_PUNTO_TEMP_ALTO,
    CALIB_PUNTO_PH_4,
    CALIB_PUNTO_PH_7,
    CALIB_PUNTO_PH_10,
    CALIB_PUNTO_TURB_LIMPIA,
} calib_punto_t;

#define CALIB_PUNTO_BIT(p) ((uint8_t)(1u << (p)))

typedef enum {
    CALIB_ERR_NINGUNO = 0,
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
} calib_error_t;

/**
 * @brief Comando de calibración (desde MQTT o, a futuro, un botón).
 *
 * ref: temperatura (punto alto) -> lectura del termómetro (°C); TDS -> EC del patrón a 25 °C (uS/cm);
 *      batería -> tensión medida en BAT+ (V); resto -> sin uso.
 */
typedef struct {
    calib_sensor_t sensor;
    calib_accion_t accion;
    calib_punto_t punto;
    float ref;
} calib_comando_t;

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
    calib_comando_t cmd;
    bool esperando;
    bool ok;
    calib_error_t err;
    float valor;
    float aux[CALIB_ACK_AUX_N];
    float temp;
    bool hay_faltan;
    uint8_t faltan; /* pH: máscara CALIB_PUNTO_BIT de los puntos que faltan */
} calib_ack_t;

static inline void calib_ack_init(calib_ack_t *a, const calib_comando_t *cmd)
{
    *a = (calib_ack_t){ .cmd = *cmd, .valor = NAN, .temp = NAN };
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
        uint8_t puntos; /* máscara CALIB_PUNTO_BIT de los puntos tomados */
    } sesion;
} calib_estado_sensor_t;

/**
 * @brief Estado de calibración de la batería (task_alim).
 */
typedef struct {
    bool calibrado;
    float factor_k;
} calib_estado_bat_t;

#ifdef __cplusplus
}
#endif

#endif /* MSG_CALIB_H */
