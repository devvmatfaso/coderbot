#ifndef ODOMETRY_H
#define ODOMETRY_H

// IMPORTANTE -- Aggiungere -lm quando si compila

#include <pthread.h>

#include "encoder.h"

#define STEP_LEFT 0.0533f   /// DISTANZA (mm) per TICK (sinistra)
#define STEP_RIGHT 0.0548f  /// DISTANZA (mm) per TICK (destra)
#define THRESHOLD 1e-6f     /// SOGLIA per DISTINGUERE tra DRITTO o CURVANDO
#define B 120               /// DISTANZA tra le RUOTE (mm) (B->Baseline)

typedef struct {
    float x;        /// Ascissa nel piano virtuale
    float y;        /// Ordinata nel piano virtuale
    float theta;    /// Orientamento del robot in radianti
} pose_t;

pose_t odometry();

// Con extern recupero le variabili globali
extern encoder_t enc_l;
extern encoder_t enc_r;

#endif
