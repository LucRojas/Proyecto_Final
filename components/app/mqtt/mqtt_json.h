/**
 * @file mqtt_json.h
 * @brief Contrato JSON de MQTT: serialización de telemetría, respuestas y estado de
 *        calibración, e interpretación de los comandos de calibración.
 *
 * Todo el formato de los mensajes (campos, decimales, null, textos de error) está en este
 * módulo; task_mqtt solo publica y despacha. Contrato completo:
 * 04-LinuxEmbebido/calibracion/06_almacenamiento_y_contrato.md.
 *
 * Las funciones que serializan devuelven un texto reservado (liberar con mqtt_json_liberar)
 * o NULL si no hubo memoria.
 */

#ifndef MQTT_JSON_H
#define MQTT_JSON_H

#include <stdbool.h>
#include "msg_sensor.h"
#include "msg_alim.h"
#include "msg_calib.h"
#include "msg_sistema.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Respuesta a un comando que no se pudo interpretar. */
#define MQTT_JSON_COMANDO_INVALIDO "{\"ok\":false,\"error\":\"comando invalido\"}"

/** telemetria/sensores: magnitudes (null si la lectura falló) y validez por sensor. */
char *mqtt_json_sensores(const msg_sensor_t *s);

/** telemetria/crudos: T del DS18B20 sin corregir y tensiones filtradas (null si falló). */
char *mqtt_json_crudos(const msg_sensor_t *s);

/** telemetria/alimentacion: tensión y % de batería, fuente externa, presencia y validez. */
char *mqtt_json_alimentacion(const msg_alim_t *p);

/** cmd/calibracion/respuesta: intermedia ("esperando") o final (ok, error, valores). */
char *mqtt_json_calib_ack(const calib_ack_t *a);

/**
 * calibracion/estado: constantes de cada sensor y sesión abierta.
 * Cualquiera de los dos estados puede ser NULL (todavía no recibido); NULL si ambos lo son.
 */
char *mqtt_json_calib_estado(const calib_estado_sensor_t *sensor, const calib_estado_bat_t *bat);

/** sistema: estado ("activo" | "bat_baja" | "error"), fuente ("externa" | "bateria") y
 *  fallas de hardware activas ("adc", "ds18b20", "display"). */
char *mqtt_json_sistema(const msg_sistema_t *m);

/**
 * @brief Interpreta un comando de calibración.
 * @return false si el comando es inválido. Con true, err != CALIB_ERR_NINGUNO indica un
 *         comando bien formado que se rechaza sin pasarlo a la tarea (se responde err).
 */
bool mqtt_json_leer_comando(const char *datos, int len, calib_comando_t *cmd, calib_error_t *err);

/**
 * @brief Libera un texto devuelto por las funciones de serialización.
 */
void mqtt_json_liberar(char *txt);

#ifdef __cplusplus
}
#endif

#endif /* MQTT_JSON_H */
