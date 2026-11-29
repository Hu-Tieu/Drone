#ifndef APP_LIB_LOWPASS_FILTER_H_
#define APP_LIB_LOWPASS_FILTER_H_

/* Loc thong thap bac 1 (RC) va bac 2 (Butterworth) */
#include <stdint.h>

/* ============================================================
 *                  LOW-PASS FILTER
 * ============================================================ */

 typedef struct {
    float cutoff_freq;
    float dt;
    float alpha;
    float d1;
} FirstOrderLPF_t;

typedef struct {
    float cutoff_freq;
    float dt;
    float b0, b1,b2;
    float a1, a2;
    float d1, d2;
} SecondOrderLPF_t;

/* SetCutoff chi tinh lai he so, giu trang thai (doi cutoff luc chay khong giat) */
void  LPF_FirstOrder_SetCutoff(FirstOrderLPF_t *f, float cutoff_freq, float dt);
void  LPF_FirstOrder_Init(FirstOrderLPF_t *f, float cutoff_freq, float dt);
float LPF_FirstOrder_Update(FirstOrderLPF_t *f, float input);

/* Butterworth bac 2 (bilinear) */
void  LPF_SecondOrder_SetCutoff(SecondOrderLPF_t *f, float cutoff_freq, float dt);
void  LPF_SecondOrder_Init(SecondOrderLPF_t *f, float cutoff_freq, float dt);
float LPF_SecondOrder_Update(SecondOrderLPF_t *f, float input);

#endif /* APP_LIB_LOWPASS_FILTER_H_ */
