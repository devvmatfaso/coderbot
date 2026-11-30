#include "odometry.h"

#include <math.h>

void multiply_matrices_3x3(float first[3][3], float second[3][3],
                           float third[3][3]) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) third[i][j] = 0;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                third[i][j] += first[i][k] * second[k][j];
}

pose_t odometry() {
    /* DEFINIZIONE VARIABILI */
    float current_left_ticks, current_right_ticks;
    static float prev_left_ticks = 0;
    static float prev_right_ticks = 0;
    float delta_left_ticks, delta_right_ticks;

    static float pose[3][3] = {
        {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};  // MATRICE per POSE (totale)
    float newPose[3][3] = {
        {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};  // MATRICE per POSE (corrente)
    float rt[3][3], r[3][3], t1[3][3], t2[3][3],
        temp[3][3];  // MATRICI di SUPPORTO

    pose_t ret = {.0f, .0f, .0f};

#pragma region lettura variabili atomiche
    current_left_ticks = enc_l.ticks;
    current_right_ticks = enc_r.ticks;
#pragma endregion

    // calcolo MILLIMETRI percorsi
    delta_left_ticks = current_left_ticks - prev_left_ticks;
    delta_right_ticks = current_right_ticks - prev_right_ticks;
    prev_left_ticks = current_left_ticks;
    prev_right_ticks = current_right_ticks;

    float mm_sx =
        delta_left_ticks * STEP_LEFT;  // millimetri percorsi ruota sinistra
    float mm_dx =
        delta_right_ticks * STEP_RIGHT;  // millimetri percorsi ruota destra

    // calcolo VARIAZIONE ANGOLO
    float delta_theta = -(mm_sx - mm_dx) / B;

    // SOGLIA (ticks sinistra e destra mai esattamente uguali, anche se dritto)
    if (fabs(delta_theta) < THRESHOLD) {
        // movimento: DRITTO
        // calcolo matrice di ROTOTRASLAZIONE corrente
        rt[0][0] = 1;
        rt[0][1] = 0;
        rt[0][2] = (mm_sx + mm_dx) / 2;  // valore medio tra le ruote
        rt[1][0] = 0;
        rt[1][1] = 1;
        rt[1][2] = 0;
        rt[2][0] = 0;
        rt[2][1] = 0;
        rt[2][2] = 1;
    } else {
        // movimento: CURVANDO
        float d = (mm_dx / delta_theta) - (B / 2.f);
        // TRASLAZIONE al CIR
        t1[0][0] = 1;
        t1[0][1] = 0;
        t1[0][2] = 0;
        t1[1][0] = 0;
        t1[1][1] = 1;
        t1[1][2] = -d;
        t1[2][0] = 0;
        t1[2][1] = 0;
        t1[2][2] = 1;
        // ROTAZIONE
        r[0][0] = cos(delta_theta);
        r[0][1] = -sin(delta_theta);
        r[0][2] = 0;
        r[1][0] = sin(delta_theta);
        r[1][1] = cos(delta_theta);
        r[1][2] = 0;
        r[2][0] = 0;
        r[2][1] = 0;
        r[2][2] = 1;
        // TRASLAZIONE dal CIR
        t2[0][0] = 1;
        t2[0][1] = 0;
        t2[0][2] = 0;
        t2[1][0] = 0;
        t2[1][1] = 1;
        t2[1][2] = d;
        t2[2][0] = 0;
        t2[2][1] = 0;
        t2[2][2] = 1;
        // calcolo matrice di ROTOTRASLAZIONE corrente
        multiply_matrices_3x3(t2, r, temp);
        multiply_matrices_3x3(temp, t1, rt);
    }

    // calcolo (nuova) POSE
    multiply_matrices_3x3(pose, rt, newPose);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) pose[r][c] = newPose[r][c];

    ret.x = pose[0][2];                         // posizione x
    ret.y = pose[1][2];                         // posizione y
    ret.theta = atan2(pose[1][0], pose[0][0]);  // angolo theta

    return ret;
}
