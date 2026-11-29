/* =====================================================================
 * lowpass_filter.c - loc thong thap bac 1 / bac 2
 *   Dung boi: 1_Estimation/sensor_prefilter.c, Config/filter_params.c, flight_system.c
 * ===================================================================== */
#include "Lib/lowpass_filter.h"
#include <math.h>

/* =========================================================
 *                LOW-PASS FILTER INITIALIZATION
 * ========================================================= */
/* Chi tinh lai he so, giu trang thai d1 de doi cutoff khi dang chay khong bi giat */
void LPF_FirstOrder_SetCutoff(FirstOrderLPF_t *f, float cutoff_freq, float dt)
{
    float RC = 1.0f / (2.0f * M_PI * cutoff_freq);
    f->cutoff_freq = cutoff_freq;
    f->alpha = dt / (RC + dt);
    f->dt = dt;
}

void LPF_FirstOrder_Init(FirstOrderLPF_t *f, float cutoff_freq, float dt)
{
    LPF_FirstOrder_SetCutoff(f, cutoff_freq, dt);
    f->d1 = 0.0f;
}

float LPF_FirstOrder_Update(FirstOrderLPF_t *f, float input)
{
    f->d1 += f->alpha * (input - f->d1);
    return f->d1;
}

/* Chi tinh lai he so Butterworth, giu trang thai d1/d2 */
void LPF_SecondOrder_SetCutoff(SecondOrderLPF_t *f, float cutoff_freq, float dt)
{
    float K = tanf(M_PI * cutoff_freq * dt);
    float norm = 1.0f / (1.0f + sqrtf(2.0f) * K + K*K);

    f->cutoff_freq = cutoff_freq;
    f->dt = dt;
    f->b0 = K*K * norm;
    f->b1 = 2.0f * f->b0;
    f->b2 = f->b0;

    f->a1 = 2.0f * (K*K - 1.0f) * norm;
    f->a2 = (1.0f - sqrtf(2.0f) * K + K*K) * norm;
}

void LPF_SecondOrder_Init(SecondOrderLPF_t *f, float cutoff_freq, float dt)
{
    LPF_SecondOrder_SetCutoff(f, cutoff_freq, dt);
    f->d1 = 0;
    f->d2 = 0;
}

float LPF_SecondOrder_Update(SecondOrderLPF_t *f, float input)
{
    float output = f->b0 * input + f->d1 ;

    f->d1 = f->b1 * input - f->a1 * output + f->d2;
    f->d2 = f->b2 * input - f->a2 * output ;

    return output;
}
