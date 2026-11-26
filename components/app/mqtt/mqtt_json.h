/**
 * @file mqtt_json.h
 * @brief Formato JSON de los mensajes MQTT: telemetría, calibración y estado.
 *
 * Contrato completo: 04-LinuxEmbebido/calibracion/06_almacenamiento_y_contrato.md.
 * Las funciones que arman un mensaje devuelven el texto (liberar con mqtt_json_liberar) o NULL
 * si no hubo memoria.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#ifndef MQTT_JSON_H
#define MQTT_JSON_H

#include <stdbool.h>
#include "msg_sensor.h"
#include "msg_alim.h"
#include "msg_calib.h"
#include "msg_sistema.h"

#define MQTT_JSON_COMANDO_INVALIDO "{\"ok\":false,\"error\":\"comando invalido\"}"

/* Las magnitudes de una lectura fallida salen en null. */
char *mqtt_json_sensores(const msg_sensor_t *s);
char *mqtt_json_crudos(const msg_sensor_t *s);
char *mqtt_json_alimentacion(const msg_alim_t *p);
char *mqtt_json_calib_ack(const calib_ack_t *a);

/**
 * @brief Cualquiera de los dos puede ser NULL si todavía no llegó; devuelve NULL si faltan ambos.
 */
char *mqtt_json_calib_estado(const calib_estado_sensor_t *sensor, const calib_estado_bat_t *bat);

char *mqtt_json_sistema(const msg_sistema_t *m);

/**
 * @return false si el comando está mal formado. Con true, err != CALIB_ERR_NINGUNO es un comando
 *         válido que se rechaza sin pasarlo a la tarea.
 */
bool mqtt_json_leer_comando(const char *datos, int len, calib_comando_t *cmd, calib_error_t *err);

void mqtt_json_liberar(char *txt);

#endif /* MQTT_JSON_H */
