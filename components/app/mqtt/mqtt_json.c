/**
 * @file mqtt_json.c
 * @brief Formato JSON de los mensajes MQTT.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#include "mqtt_json.h"
#include "srv_hora.h"
#include "cJSON.h"

#include <math.h>
#include <string.h>

#define CALIB_BAT_V_REF_DEFECTO 5.0f /* si el comando no trae "v" */

/* Decimales publicados. Sin redondear, cJSON imprime los dígitos de la conversión a double
 * (1.65f -> 1.6499999761581421). Quedan por debajo de la resolución de cada medición:
 * ADS1115 125 uV, DS18B20 0,0625 °C. */
#define JSON_DEC_V         4
#define JSON_DEC_TEMP      3
#define JSON_DEC_PH        3
#define JSON_DEC_PPM       0 /* exactitud del SEN0244: +-100 ppm */
#define JSON_DEC_NTU       0 /* cerca de 0 NTU cada paso del ADC son ~0,9 NTU */
#define JSON_DEC_CONST     4 /* ganancia, K, factores */
#define JSON_DEC_PENDIENTE 5 /* V/pH */
#define JSON_DEC_PCT       1
#define JSON_DEC_ACK_VALOR 4

/* Mismo orden que el procedimiento de calibración. */
static const calib_punto_t CALIB_PUNTOS_ORDEN[] = {
    CALIB_PUNTO_TEMP_BAJO, CALIB_PUNTO_TEMP_ALTO, CALIB_PUNTO_PH_7,
    CALIB_PUNTO_PH_4,      CALIB_PUNTO_PH_10,     CALIB_PUNTO_TURB_LIMPIA,
};

static const char *const CALIB_AUX_NOMBRES[CALIB_SENSOR_N][CALIB_ACK_AUX_N] = {
    [CALIB_SENSOR_TEMP] = { "offset_c" },
    [CALIB_SENSOR_PH] = { "tension_ph7_v", "pct_acida", "pct_basica" },
    [CALIB_SENSOR_TDS] = { "v" },
    [CALIB_SENSOR_BAT] = { "v_medida" },
};

static const uint8_t CALIB_AUX_DEC[CALIB_SENSOR_N][CALIB_ACK_AUX_N] = {
    [CALIB_SENSOR_TEMP] = { JSON_DEC_TEMP },
    [CALIB_SENSOR_PH] = { JSON_DEC_V, JSON_DEC_PCT, JSON_DEC_PCT },
    [CALIB_SENSOR_TDS] = { JSON_DEC_V },
    [CALIB_SENSOR_BAT] = { JSON_DEC_V },
};

/* Libera el objeto. */
static char *json_a_texto(cJSON *raiz)
{
    char *txt = cJSON_PrintUnformatted(raiz);
    cJSON_Delete(raiz);
    return txt;
}

static const char *json_nombre_sensor(calib_sensor_t sensor)
{
    switch (sensor) {
        case CALIB_SENSOR_TEMP:
            return "temp";
        case CALIB_SENSOR_PH:
            return "ph";
        case CALIB_SENSOR_TDS:
            return "tds";
        case CALIB_SENSOR_TURB:
            return "turb";
        case CALIB_SENSOR_BAT:
            return "bat";
    }
    return "?";
}

static const char *json_nombre_accion(calib_accion_t accion)
{
    switch (accion) {
        case CALIB_ACCION_PUNTO:
            return "point";
        case CALIB_ACCION_RESTAURAR:
            return "reset";
        case CALIB_ACCION_CANCELAR:
            return "cancel";
    }
    return "?";
}

static const char *json_texto_error(calib_error_t err)
{
    switch (err) {
        case CALIB_ERR_NINGUNO:
            return "";
        case CALIB_ERR_SISTEMA:
            return "sistema en error";
        case CALIB_ERR_OCUPADO:
            return "ocupado";
        case CALIB_ERR_SESION_TEMP:
            return "sesion abierta de temperatura";
        case CALIB_ERR_SESION_PH:
            return "sesion abierta de ph";
        case CALIB_ERR_LECTURA:
            return "fallo de lectura";
        case CALIB_ERR_INESTABLE:
            return "inestable";
        case CALIB_ERR_CANCELADO:
            return "cancelado";
        case CALIB_ERR_TEMP_RANGO:
            return "temperatura fuera de rango";
        case CALIB_ERR_REF_RANGO:
            return "referencia fuera de rango";
        case CALIB_ERR_FALTA_BAJO:
            return "falta punto bajo";
        case CALIB_ERR_PUNTO_INVALIDO:
            return "punto invalido";
        case CALIB_ERR_NO_CORRESPONDE:
            return "no corresponde al punto";
        case CALIB_ERR_PUNTOS_CERCANOS:
            return "puntos muy cercanos";
        case CALIB_ERR_RANGO:
            return "fuera de rango";
        case CALIB_ERR_RANGO_SENSOR:
            return "fuera de rango del sensor";
        case CALIB_ERR_NVS:
            return "error de NVS";
    }
    return "?";
}

/* En pH el punto es un número; en temperatura y turbidez, un texto. */
static cJSON *json_punto(calib_punto_t punto)
{
    switch (punto) {
        case CALIB_PUNTO_TEMP_BAJO:
            return cJSON_CreateString("bajo");
        case CALIB_PUNTO_TEMP_ALTO:
            return cJSON_CreateString("alto");
        case CALIB_PUNTO_PH_4:
            return cJSON_CreateNumber(4);
        case CALIB_PUNTO_PH_7:
            return cJSON_CreateNumber(7);
        case CALIB_PUNTO_PH_10:
            return cJSON_CreateNumber(10);
        case CALIB_PUNTO_TURB_LIMPIA:
            return cJSON_CreateString("clear");
        case CALIB_PUNTO_NINGUNO:
            break;
    }
    return NULL;
}

static void json_agregar_puntos(cJSON *raiz, const char *nombre, uint8_t mascara)
{
    cJSON *arreglo = cJSON_AddArrayToObject(raiz, nombre);
    for (size_t i = 0; arreglo != NULL && i < sizeof(CALIB_PUNTOS_ORDEN) / sizeof(CALIB_PUNTOS_ORDEN[0]);
         i++) {
        if (mascara & CALIB_PUNTO_BIT(CALIB_PUNTOS_ORDEN[i])) {
            cJSON_AddItemToArray(arreglo, json_punto(CALIB_PUNTOS_ORDEN[i]));
        }
    }
}

static void json_agregar_numero(cJSON *raiz, const char *nombre, float v, int dec)
{
    double escala = pow(10.0, dec);
    cJSON_AddNumberToObject(raiz, nombre, round((double)v * escala) / escala);
}

static void json_agregar_numero_si(cJSON *raiz, const char *nombre, float v, int dec)
{
    if (nombre != NULL && !isnan(v)) {
        json_agregar_numero(raiz, nombre, v, dec);
    }
}

static void json_agregar_numero_o_null(cJSON *raiz, const char *nombre, float v, int dec, bool valida)
{
    if (valida) {
        json_agregar_numero(raiz, nombre, v, dec);
    } else {
        cJSON_AddNullToObject(raiz, nombre);
    }
}

static bool json_leer_punto(const cJSON *raiz, calib_comando_t *cmd, calib_error_t *err)
{
    const cJSON *punto = cJSON_GetObjectItem(raiz, "point");
    const cJSON *ref = cJSON_GetObjectItem(raiz, "ref");
    const cJSON *ec = cJSON_GetObjectItem(raiz, "ec");
    const cJSON *v = cJSON_GetObjectItem(raiz, "v");

    switch (cmd->sensor) {
        case CALIB_SENSOR_TEMP:
            if (cJSON_IsString(punto) && strcmp(punto->valuestring, "bajo") == 0) {
                cmd->punto = CALIB_PUNTO_TEMP_BAJO;
                return true;
            }
            if (cJSON_IsString(punto) && strcmp(punto->valuestring, "alto") == 0 && cJSON_IsNumber(ref)) {
                cmd->punto = CALIB_PUNTO_TEMP_ALTO;
                cmd->ref = (float)ref->valuedouble;
                return true;
            }
            return false;
        case CALIB_SENSOR_PH:
            if (!cJSON_IsNumber(punto)) {
                return false;
            }
            if (punto->valuedouble == 4.0) {
                cmd->punto = CALIB_PUNTO_PH_4;
            } else if (punto->valuedouble == 7.0) {
                cmd->punto = CALIB_PUNTO_PH_7;
            } else if (punto->valuedouble == 10.0) {
                cmd->punto = CALIB_PUNTO_PH_10;
            } else {
                *err = CALIB_ERR_PUNTO_INVALIDO;
            }
            return true;
        case CALIB_SENSOR_TDS:
            if (!cJSON_IsNumber(ec)) {
                return false;
            }
            cmd->ref = (float)ec->valuedouble;
            return true;
        case CALIB_SENSOR_TURB:
            cmd->punto = CALIB_PUNTO_TURB_LIMPIA;
            return cJSON_IsString(punto) && strcmp(punto->valuestring, "clear") == 0;
        case CALIB_SENSOR_BAT:
            cmd->ref = CALIB_BAT_V_REF_DEFECTO;
            if (v == NULL) {
                return true;
            }
            cmd->ref = (float)v->valuedouble;
            return cJSON_IsNumber(v);
    }
    return false;
}

/* Sin hora sincronizada no se agrega "ts". */
static void json_agregar_ts(cJSON *raiz, int64_t t_us)
{
    int64_t unix_ms;
    if (srv_hora_unix_ms(t_us, &unix_ms)) {
        cJSON_AddNumberToObject(raiz, "ts", (double)unix_ms);
    }
}

char *mqtt_json_sensores(const msg_sensor_t *s)
{
    cJSON *raiz = cJSON_CreateObject();
    if (raiz == NULL) {
        return NULL;
    }
    json_agregar_ts(raiz, s->t_us);
    json_agregar_numero_o_null(raiz, "temp_c", s->temperatura_c, JSON_DEC_TEMP, s->valida_temp);
    json_agregar_numero_o_null(raiz, "ph", s->ph, JSON_DEC_PH, s->valida_ph);
    json_agregar_numero_o_null(raiz, "tds_ppm", s->tds_ppm, JSON_DEC_PPM, s->valida_tds);
    json_agregar_numero_o_null(raiz, "ntu", s->turbidez_ntu, JSON_DEC_NTU, s->valida_ntu);
    cJSON_AddBoolToObject(raiz, "tds_saturado", s->tds_saturado);
    cJSON_AddBoolToObject(raiz, "valid_temp", s->valida_temp);
    cJSON_AddBoolToObject(raiz, "valid_ph", s->valida_ph);
    cJSON_AddBoolToObject(raiz, "valid_tds", s->valida_tds);
    cJSON_AddBoolToObject(raiz, "valid_ntu", s->valida_ntu);
    cJSON_AddBoolToObject(raiz, "valid", s->valida);
    return json_a_texto(raiz);
}

char *mqtt_json_crudos(const msg_sensor_t *s)
{
    cJSON *raiz = cJSON_CreateObject();
    if (raiz == NULL) {
        return NULL;
    }
    json_agregar_ts(raiz, s->t_us);
    json_agregar_numero_o_null(raiz, "temp_raw_c", s->temp_cruda_c, JSON_DEC_TEMP, s->valida_temp);
    json_agregar_numero_o_null(raiz, "v_ph", s->v_ph, JSON_DEC_V, s->valida_ph);
    json_agregar_numero_o_null(raiz, "v_tds", s->v_tds, JSON_DEC_V, s->valida_tds);
    json_agregar_numero_o_null(raiz, "v_turb", s->v_turb, JSON_DEC_V, s->valida_ntu);
    return json_a_texto(raiz);
}

char *mqtt_json_alimentacion(const msg_alim_t *p)
{
    cJSON *raiz = cJSON_CreateObject();
    if (raiz == NULL) {
        return NULL;
    }
    json_agregar_ts(raiz, p->t_us);
    json_agregar_numero(raiz, "v", p->tension_bat_v, JSON_DEC_V);
    cJSON_AddNumberToObject(raiz, "pct", p->porcentaje_bat);
    cJSON_AddBoolToObject(raiz, "charging", p->alim_externa);
    cJSON_AddBoolToObject(raiz, "present", p->bat_presente);
    cJSON_AddBoolToObject(raiz, "valid", p->valida);
    return json_a_texto(raiz);
}

char *mqtt_json_calib_ack(const calib_ack_t *a)
{
    cJSON *raiz = cJSON_CreateObject();
    if (raiz == NULL) {
        return NULL;
    }
    cJSON_AddStringToObject(raiz, "sensor", json_nombre_sensor(a->cmd.sensor));
    cJSON_AddStringToObject(raiz, "action", json_nombre_accion(a->cmd.accion));
    cJSON *punto = json_punto(a->cmd.punto);
    if (punto != NULL) {
        cJSON_AddItemToObject(raiz, "point", punto);
    }

    if (a->esperando) {
        cJSON_AddStringToObject(raiz, "estado", "esperando");
    } else {
        cJSON_AddBoolToObject(raiz, "ok", a->ok);
        if (!a->ok) {
            cJSON_AddStringToObject(raiz, "error", json_texto_error(a->err));
        }
        json_agregar_numero_si(raiz, "value", a->valor, JSON_DEC_ACK_VALOR);
        for (int i = 0; i < CALIB_ACK_AUX_N; i++) {
            json_agregar_numero_si(raiz, CALIB_AUX_NOMBRES[a->cmd.sensor][i], a->aux[i],
                                   CALIB_AUX_DEC[a->cmd.sensor][i]);
        }
        json_agregar_numero_si(raiz, "temp", a->temp, JSON_DEC_TEMP);
        if (a->hay_faltan) {
            json_agregar_puntos(raiz, "faltan", a->faltan);
        }
    }
    return json_a_texto(raiz);
}

static cJSON *json_agregar_obj_calib(cJSON *raiz, const char *nombre, bool calibrado)
{
    cJSON *obj = cJSON_AddObjectToObject(raiz, nombre);
    if (obj != NULL) {
        cJSON_AddBoolToObject(obj, "calibrado", calibrado);
    }
    return obj;
}

char *mqtt_json_calib_estado(const calib_estado_sensor_t *e, const calib_estado_bat_t *bat)
{
    if (e == NULL && bat == NULL) {
        return NULL;
    }
    cJSON *raiz = cJSON_CreateObject();
    if (raiz == NULL) {
        return NULL;
    }
    if (e != NULL) {
        cJSON *o = json_agregar_obj_calib(raiz, "temp", e->temp.calibrado);
        json_agregar_numero_si(o, "ganancia", e->temp.ganancia, JSON_DEC_CONST);
        json_agregar_numero_si(o, "offset_c", e->temp.offset_c, JSON_DEC_TEMP);

        o = json_agregar_obj_calib(raiz, "ph", e->ph.calibrado);
        json_agregar_numero_si(o, "tension_ph7_v", e->ph.tension_ph7_v, JSON_DEC_V);
        json_agregar_numero_si(o, "pendiente_acida_v_ph", e->ph.pendiente_acida_v_ph, JSON_DEC_PENDIENTE);
        json_agregar_numero_si(o, "pendiente_basica_v_ph", e->ph.pendiente_basica_v_ph, JSON_DEC_PENDIENTE);
        json_agregar_numero_si(o, "pct_acida", e->ph.pct_acida, JSON_DEC_PCT);
        json_agregar_numero_si(o, "pct_basica", e->ph.pct_basica, JSON_DEC_PCT);

        o = json_agregar_obj_calib(raiz, "tds", e->tds.calibrado);
        json_agregar_numero_si(o, "constante_k", e->tds.constante_k, JSON_DEC_CONST);

        o = json_agregar_obj_calib(raiz, "turb", e->turb.calibrado);
        json_agregar_numero_si(o, "tension_agua_limpia_v", e->turb.tension_agua_limpia_v, JSON_DEC_V);
    }
    if (bat != NULL) {
        cJSON *o = json_agregar_obj_calib(raiz, "bat", bat->calibrado);
        json_agregar_numero_si(o, "factor_k", bat->factor_k, JSON_DEC_CONST);
    }
    if (e != NULL && e->sesion.abierta) {
        cJSON *o = cJSON_AddObjectToObject(raiz, "sesion");
        if (o != NULL) {
            cJSON_AddStringToObject(o, "sensor", json_nombre_sensor(e->sesion.sensor));
            json_agregar_puntos(o, "puntos", e->sesion.puntos);
        }
    }
    return json_a_texto(raiz);
}

char *mqtt_json_sistema(const msg_sistema_t *m)
{
    static const char *const ESTADOS[] = {
        [SISTEMA_ACTIVO] = "activo",
        [SISTEMA_BAT_BAJA] = "bat_baja",
        [SISTEMA_ERROR] = "error",
    };
    cJSON *raiz = cJSON_CreateObject();
    if (raiz == NULL) {
        return NULL;
    }
    cJSON_AddStringToObject(raiz, "estado", (m->estado <= SISTEMA_ERROR) ? ESTADOS[m->estado] : "?");
    cJSON_AddStringToObject(raiz, "alimentacion", m->alim_externa ? "externa" : "bateria");
    cJSON *fallas = cJSON_AddArrayToObject(raiz, "fallas");
    if (fallas != NULL) {
        if (m->falla_adc) {
            cJSON_AddItemToArray(fallas, cJSON_CreateString("adc"));
        }
        if (m->falla_ds18b20) {
            cJSON_AddItemToArray(fallas, cJSON_CreateString("ds18b20"));
        }
        if (m->falla_display) {
            cJSON_AddItemToArray(fallas, cJSON_CreateString("display"));
        }
    }
    return json_a_texto(raiz);
}

/* Comandos aceptados:
 *   {"sensor":"temp","point":"bajo"}     {"sensor":"temp","point":"alto","ref":39.6}
 *   {"sensor":"ph","point":4|7|10}       {"sensor":"tds","ec":1413}
 *   {"sensor":"turb","point":"clear"}    {"sensor":"bat"[,"v":5.02]}
 *   {"sensor":"<sensor>","action":"reset"|"cancel"}   (cancel no aplica a bat) */
bool mqtt_json_leer_comando(const char *datos, int len, calib_comando_t *cmd, calib_error_t *err)
{
    cJSON *raiz = cJSON_ParseWithLength(datos, len);
    if (raiz == NULL) {
        return false;
    }

    *cmd = (calib_comando_t){ .punto = CALIB_PUNTO_NINGUNO, .ref = 0.0f };
    *err = CALIB_ERR_NINGUNO;
    bool ok = false;
    const cJSON *sensor = cJSON_GetObjectItem(raiz, "sensor");
    const cJSON *accion = cJSON_GetObjectItem(raiz, "action");

    if (cJSON_IsString(sensor)) {
        for (int i = 0; i < CALIB_SENSOR_N; i++) {
            if (strcmp(sensor->valuestring, json_nombre_sensor((calib_sensor_t)i)) == 0) {
                cmd->sensor = (calib_sensor_t)i;
                ok = true;
                break;
            }
        }
    }

    if (ok) {
        if (accion == NULL || (cJSON_IsString(accion) && strcmp(accion->valuestring, "point") == 0)) {
            cmd->accion = CALIB_ACCION_PUNTO;
            ok = json_leer_punto(raiz, cmd, err);
        } else if (cJSON_IsString(accion) && strcmp(accion->valuestring, "reset") == 0) {
            cmd->accion = CALIB_ACCION_RESTAURAR;
        } else if (cJSON_IsString(accion) && strcmp(accion->valuestring, "cancel") == 0 &&
                   cmd->sensor != CALIB_SENSOR_BAT) {
            cmd->accion = CALIB_ACCION_CANCELAR;
        } else {
            ok = false;
        }
    }

    cJSON_Delete(raiz);
    return ok;
}

void mqtt_json_liberar(char *txt)
{
    cJSON_free(txt);
}
