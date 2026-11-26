/**
 * @file sensor_conv.c
 * @brief Modelos de conversión de los sensores.
 *
 * @author Luciano Rojas
 * @date 2026-11
 */

#include "sensor_conv.h"

#define PH_MIN 0.0f
#define PH_MAX 14.0f

#define TDS_FACTOR 0.5f /* convención TDS/EC de DFRobot; subestima en aguas naturales */
#define TDS_POL_A3 133.42f
#define TDS_POL_A2 (-255.86f)
#define TDS_POL_A1 857.39f

/* Curva de DFRobot, válida entre 2,5 V (3000 NTU) y 4,2 V (0 NTU) */
#define TURB_V_CURVA_MIN 2.5f
#define TURB_NTU_MAX     3000.0f
#define TURB_POL_A2      (-1120.4f)
#define TURB_POL_A1      5742.3f
#define TURB_POL_A0      (-4352.9f)

float sensor_conv_temperatura(float t_cruda_c, float ganancia, float offset_c)
{
    return ganancia * t_cruda_c + offset_c;
}

float sensor_conv_ph(float v, float temp_c, float v7, float pendiente_acida_25, float pendiente_basica_25)
{
    float p25 = (v >= v7) ? pendiente_acida_25 : pendiente_basica_25;
    float pendiente = p25 * (temp_c + KELVIN_OFFSET) / (SENSOR_TEMP_REF_C + KELVIN_OFFSET);

    float ph = 7.0f + (v - v7) / pendiente;
    if (ph < PH_MIN) {
        ph = PH_MIN;
    }
    if (ph > PH_MAX) {
        ph = PH_MAX;
    }
    return ph;
}

float sensor_conv_tds_pol(float v)
{
    return (TDS_POL_A3 * v * v * v) + (TDS_POL_A2 * v * v) + (TDS_POL_A1 * v);
}

float sensor_conv_tds(float v, float temp_c, float k)
{
    float ec = sensor_conv_tds_pol(v) * k;
    float ec25 = ec / (1.0f + TDS_COEF_TEMP * (temp_c - SENSOR_TEMP_REF_C));
    float tds = ec25 * TDS_FACTOR;
    return (tds < 0.0f) ? 0.0f : tds;
}

float sensor_conv_ntu(float v_sensor, float v_limpia)
{
    float v = v_sensor + (TURB_V_LIMPIA_NOMINAL - v_limpia);

    if (v >= TURB_V_LIMPIA_NOMINAL) {
        return 0.0f;
    }
    if (v <= TURB_V_CURVA_MIN) {
        return TURB_NTU_MAX;
    }
    float ntu = (TURB_POL_A2 * v * v) + (TURB_POL_A1 * v) + TURB_POL_A0;
    if (ntu < 0.0f) {
        ntu = 0.0f;
    }
    if (ntu > TURB_NTU_MAX) {
        ntu = TURB_NTU_MAX;
    }
    return ntu;
}
