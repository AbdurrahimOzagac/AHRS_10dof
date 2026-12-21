#include "mag_calibration.h"

// --- Yardimci fonksiyonlar ---------------------------------------------
// 9x9 sistem float'ta bozuldugu icin double kullaniliyor (yavas ama tek seferlik).

// A*x = b, kismi pivotlu Gauss. A ve b bozulur. 0: ok, -1: tekil
static int8_t Solve_Linear(double A[9][9], double b[9], double x[9]) {
    const int n = 9;
    for (int col = 0; col < n; col++) {
        int pivot = col;
        double max_val = fabs(A[col][col]);
        for (int r = col + 1; r < n; r++) {
            if (fabs(A[r][col]) > max_val) {
                max_val = fabs(A[r][col]);
                pivot = r;
            }
        }
        if (max_val < 1e-12) return -1;

        if (pivot != col) {
            for (int c = 0; c < n; c++) {
                double t = A[col][c]; A[col][c] = A[pivot][c]; A[pivot][c] = t;
            }
            double t = b[col]; b[col] = b[pivot]; b[pivot] = t;
        }

        for (int r = col + 1; r < n; r++) {
            double f = A[r][col] / A[col][col];
            for (int c = col; c < n; c++) A[r][c] -= f * A[col][c];
            b[r] -= f * b[col];
        }
    }
    for (int r = n - 1; r >= 0; r--) {
        double sum = b[r];
        for (int c = r + 1; c < n; c++) sum -= A[r][c] * x[c];
        x[r] = sum / A[r][r];
    }
    return 0;
}

// 3x3 matris tersi. 0: ok, -1: tekil
static int8_t Mat3_Inverse(const double M[3][3], double out[3][3]) {
    double det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1])
               - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
               + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    if (fabs(det) < 1e-18) return -1;
    double inv = 1.0 / det;
    out[0][0] =  (M[1][1] * M[2][2] - M[1][2] * M[2][1]) * inv;
    out[0][1] = -(M[0][1] * M[2][2] - M[0][2] * M[2][1]) * inv;
    out[0][2] =  (M[0][1] * M[1][2] - M[0][2] * M[1][1]) * inv;
    out[1][0] = -(M[1][0] * M[2][2] - M[1][2] * M[2][0]) * inv;
    out[1][1] =  (M[0][0] * M[2][2] - M[0][2] * M[2][0]) * inv;
    out[1][2] = -(M[0][0] * M[1][2] - M[0][2] * M[1][0]) * inv;
    out[2][0] =  (M[1][0] * M[2][1] - M[1][1] * M[2][0]) * inv;
    out[2][1] = -(M[0][0] * M[2][1] - M[0][1] * M[2][0]) * inv;
    out[2][2] =  (M[0][0] * M[1][1] - M[0][1] * M[1][0]) * inv;
    return 0;
}

// Simetrik 3x3 ozdeger/ozvektor (Jacobi): M = V * diag(eig) * V^T
static void Mat3_Eigen_Symmetric(const double M[3][3], double eig[3], double V[3][3]) {
    double A[3][3];
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) {
            A[r][c] = M[r][c];
            V[r][c] = (r == c) ? 1.0 : 0.0;
        }

    for (int sweep = 0; sweep < 50; sweep++) {
        double off = A[0][1] * A[0][1] + A[0][2] * A[0][2] + A[1][2] * A[1][2];
        if (off < 1e-30) break;

        for (int p = 0; p < 2; p++) {
            for (int q = p + 1; q < 3; q++) {
                if (fabs(A[p][q]) < 1e-300) continue;
                double theta = (A[q][q] - A[p][p]) / (2.0 * A[p][q]);
                double t = (theta >= 0 ? 1.0 : -1.0) / (fabs(theta) + sqrt(theta * theta + 1.0));
                double c = 1.0 / sqrt(t * t + 1.0);
                double s = t * c;

                for (int k = 0; k < 3; k++) {          /* A = A * J */
                    double akp = A[k][p], akq = A[k][q];
                    A[k][p] = c * akp - s * akq;
                    A[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < 3; k++) {          /* A = J^T * A */
                    double apk = A[p][k], aqk = A[q][k];
                    A[p][k] = c * apk - s * aqk;
                    A[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < 3; k++) {          /* V = V * J */
                    double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq;
                    V[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    for (int i = 0; i < 3; i++) eig[i] = A[i][i];
}
// ----------------------------------------------------------------------

void MagCal_Start(MagCal_t *cal) {
    cal->sample_count = 0;
    cal->is_calibrating = 1;
    // is_calibrated korunur: basarisiz olursa eski kalibrasyon kullanilir
}

uint8_t MagCal_Update(MagCal_t *cal, int16_t raw_x, int16_t raw_y, int16_t raw_z) {
    if (!cal->is_calibrating) return 0;

    // Yeterli veri toplandıysa kullanıcıya "Bitti" sinyali ver
    if (cal->sample_count >= MAG_CAL_MAX_SAMPLES) return 1;

    // Kayitli tum noktalardan yeterince uzaksa ekle (havuz kureye esit dagilsin)
    for (uint16_t i = 0; i < cal->sample_count; i++) {
        float dx = raw_x - cal->buffer[i][0];
        float dy = raw_y - cal->buffer[i][1];
        float dz = raw_z - cal->buffer[i][2];
        if ((dx*dx + dy*dy + dz*dz) < MAG_CAL_MIN_POINT_DIST_SQ) {
            return 0;
        }
    }

    cal->buffer[cal->sample_count][0] = (float)raw_x;
    cal->buffer[cal->sample_count][1] = (float)raw_y;
    cal->buffer[cal->sample_count][2] = (float)raw_z;
    cal->sample_count++;

    return (cal->sample_count >= MAG_CAL_MAX_SAMPLES) ? 1 : 0;
}

// Aykiri nokta ayiklama icin (yigin yerine static)
static uint8_t point_used[MAG_CAL_MAX_SAMPLES];
static float point_err[MAG_CAL_MAX_SAMPLES];

// Elipsoid uydurma + kalite kontrolu. Sadece basariliysa sonucu yazar.

static int8_t MagCal_Compute(MagCal_t *cal, uint16_t min_samples,
                             uint16_t min_cap_points, float max_residual) {
    cal->fit_residual = 0.0f;
    cal->coverage_mask = 0;
    cal->outlier_count = 0;

    const int N = cal->sample_count;
    if (N < min_samples) {
        return MAG_CAL_ERR_FEW_SAMPLES;
    }

    for (int i = 0; i < N; i++) point_used[i] = 1;
    int n_used = N;

    // 1. tur: aykiri noktalari ayikla, 2. tur: temiz noktalarla uydur ve kontrol et
    for (int pass = 0; pass < 2; pass++) {

    // 0. Normalize et (sayisal kararlilik)
    double mean[3] = { 0, 0, 0 };
    for (int i = 0; i < N; i++) {
        if (!point_used[i]) continue;
        for (int k = 0; k < 3; k++) mean[k] += cal->buffer[i][k];
    }
    for (int k = 0; k < 3; k++) mean[k] /= n_used;

    double scale = 0.0;
    for (int i = 0; i < N; i++) {
        if (!point_used[i]) continue;
        for (int k = 0; k < 3; k++) {
            double d = cal->buffer[i][k] - mean[k];
            scale += d * d;
        }
    }
    scale = sqrt(scale / n_used);
    if (scale < 1e-6) return MAG_CAL_ERR_FIT;

    // 1. Elipsoid uydurma (en kucuk kareler)
    // a x^2 + b y^2 + c z^2 + 2d xy + 2e xz + 2f yz + 2g x + 2h y + 2i z = 1
    // (D^T D) v = D^T 1 -> 9x9 sistem
    double DtD[9][9] = { { 0 } };
    double Dt1[9] = { 0 };
    for (int i = 0; i < N; i++) {
        if (!point_used[i]) continue;
        double x = (cal->buffer[i][0] - mean[0]) / scale;
        double y = (cal->buffer[i][1] - mean[1]) / scale;
        double z = (cal->buffer[i][2] - mean[2]) / scale;
        double row[9] = { x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z,
                          2 * x, 2 * y, 2 * z };
        for (int r = 0; r < 9; r++) {
            Dt1[r] += row[r];
            for (int c = r; c < 9; c++) DtD[r][c] += row[r] * row[c];
        }
    }
    for (int r = 0; r < 9; r++)
        for (int c = 0; c < r; c++) DtD[r][c] = DtD[c][r];

    double v[9];
    // Noktalar duzlemde/cizgideyse tekil olur
    if (Solve_Linear(DtD, Dt1, v) != 0) return MAG_CAL_ERR_FIT;

    double A[3][3] = { { v[0], v[3], v[4] },
                       { v[3], v[1], v[5] },
                       { v[4], v[5], v[2] } };
    double bvec[3] = { v[6], v[7], v[8] };

    // 2. Merkez (hard-iron): c = -A^-1 * b
    double Ainv[3][3];
    if (Mat3_Inverse(A, Ainv) != 0) return MAG_CAL_ERR_FIT;

    double center[3];
    for (int r = 0; r < 3; r++)
        center[r] = -(Ainv[r][0] * bvec[0] + Ainv[r][1] * bvec[1] + Ainv[r][2] * bvec[2]);

    // (x-c)^T A (x-c) = 1 + c^T A c = k  ->  M = A / k
    double cAc = 0.0;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) cAc += center[r] * A[r][c] * center[c];
    double kq = 1.0 + cAc;
    if (kq <= 0.0) return MAG_CAL_ERR_FIT;   // elipsoid degil

    double M[3][3];
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) M[r][c] = A[r][c] / kq;

    // 3. Soft-iron: W = M^(1/2) = V diag(sqrt(l)) V^T
    double eig[3], V[3][3];
    Mat3_Eigen_Symmetric(M, eig, V);

    double eig_min = eig[0], eig_max = eig[0];
    for (int i = 1; i < 3; i++) {
        if (eig[i] < eig_min) eig_min = eig[i];
        if (eig[i] > eig_max) eig_max = eig[i];
    }
    if (eig_min <= 0.0) return MAG_CAL_ERR_FIT;

    // Elipsoid cok basiksa veri bozuk
    double axis_ratio = sqrt(eig_max / eig_min);
    if (axis_ratio > MAG_CAL_MAX_AXIS_RATIO) return MAG_CAL_ERR_SHAPE;

    // Cikti ham birimlere yakin kalsin: yaricap = yari eksenlerin geometrik ortalamasi
    double radius_norm = pow(eig[0] * eig[1] * eig[2], -1.0 / 6.0);

    double W[3][3];
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) {
            double sum = 0.0;
            for (int k = 0; k < 3; k++) sum += V[r][k] * sqrt(eig[k]) * V[c][k];
            W[r][c] = sum * radius_norm;
        }

    // 4. Ham birimlere geri don: c_raw = mean + scale * c_norm
    float new_offset[3];
    float new_transform[3][3];
    for (int r = 0; r < 3; r++) {
        new_offset[r] = (float) (mean[r] + scale * center[r]);
        for (int c = 0; c < 3; c++) new_transform[r][c] = (float) W[r][c];
    }
    const double radius_raw = scale * radius_norm;

    // 5. Kalite: kureden sapma + kapsama (6 yonde 60 derecelik koniler)
    uint16_t cap_count[6] = { 0 };
    double residual_sq = 0.0;
    for (int i = 0; i < N; i++) {
        double d[3], yv[3];
        for (int k = 0; k < 3; k++) d[k] = cal->buffer[i][k] - new_offset[k];
        for (int r = 0; r < 3; r++)
            yv[r] = new_transform[r][0] * d[0] + new_transform[r][1] * d[1]
                  + new_transform[r][2] * d[2];
        double len = sqrt(yv[0] * yv[0] + yv[1] * yv[1] + yv[2] * yv[2]);
        double err = len / radius_raw - 1.0;
        point_err[i] = (float) err;
        if (!point_used[i]) continue;
        residual_sq += err * err;

        if (len > 1e-9) {
            for (int k = 0; k < 3; k++) {
                double u = yv[k] / len;
                if (u > 0.5)  cap_count[2 * k]++;      // +eksen, cos(60) = 0.5
                if (u < -0.5) cap_count[2 * k + 1]++;  // -eksen
            }
        }
    }

    double rms = sqrt(residual_sq / n_used);

    if (pass == 0) {
        // Cok sapan noktalari at
        double limit = MAG_CAL_OUTLIER_FACTOR * rms;
        for (int i = 0; i < N; i++) {
            if (fabs(point_err[i]) > limit) {
                point_used[i] = 0;
                n_used--;
            }
        }
        cal->outlier_count = (uint16_t) (N - n_used);
        if (n_used < min_samples) return MAG_CAL_ERR_FEW_SAMPLES;
        continue;
    }

    uint8_t mask = 0;
    for (int i = 0; i < 6; i++)
        if (cap_count[i] >= min_cap_points) mask |= (uint8_t) (1u << i);

    cal->coverage_mask = mask;
    cal->fit_residual = (float) rms;
    cal->axis_ratio = (float) axis_ratio;

    if (mask != 0x3F) return MAG_CAL_ERR_COVERAGE;
    if (cal->fit_residual > max_residual) return MAG_CAL_ERR_RESIDUAL;

    // 6. Kontroller gecti: sonucu yaz
    for (int r = 0; r < 3; r++) {
        cal->offset[r] = new_offset[r];
        for (int c = 0; c < 3; c++) cal->transform[r][c] = new_transform[r][c];
    }
    cal->is_calibrated = 1;
    return MAG_CAL_OK;
    }

    return MAG_CAL_ERR_FIT;
}

int8_t MagCal_Finish(MagCal_t *cal) {
    cal->is_calibrating = 0;
    return MagCal_Compute(cal, MAG_CAL_MIN_SAMPLES, MAG_CAL_MIN_CAP_POINTS,
                          MAG_CAL_MAX_RESIDUAL);
}

int8_t MagCal_Try_Early_Finish(MagCal_t *cal) {
    if (!cal->is_calibrating) return MAG_CAL_ERR_FEW_SAMPLES;
    int8_t rc = MagCal_Compute(cal, MAG_CAL_EARLY_MIN_SAMPLES,
                               MAG_CAL_EARLY_MIN_CAP_POINTS,
                               MAG_CAL_EARLY_MAX_RESIDUAL);
    if (rc == MAG_CAL_OK) cal->is_calibrating = 0;
    return rc;
}

void MagCal_Apply(const MagCal_t *cal, int16_t raw_x, int16_t raw_y,
                   int16_t raw_z, float *out_x, float *out_y, float *out_z) {
    if (!cal->is_calibrated) {
        *out_x = (float) raw_x;
        *out_y = (float) raw_y;
        *out_z = (float) raw_z;
        return;
    }

    // 1. Hard-Iron düzeltmesi (Merkeze çekme)
    float dx = (float)raw_x - cal->offset[0];
    float dy = (float)raw_y - cal->offset[1];
    float dz = (float)raw_z - cal->offset[2];

    // 2. Soft-Iron düzeltmesi (3x3 Matris çarpımı ile çapraz kirliliklerin temizlenmesi)
    *out_x = cal->transform[0][0]*dx + cal->transform[0][1]*dy + cal->transform[0][2]*dz;
    *out_y = cal->transform[1][0]*dx + cal->transform[1][1]*dy + cal->transform[1][2]*dz;
    *out_z = cal->transform[2][0]*dx + cal->transform[2][1]*dy + cal->transform[2][2]*dz;
}

void MagCal_Set_Manual(MagCal_t *cal,
                       float off_x, float off_y, float off_z,
                       float t00, float t01, float t02,
                       float t10, float t11, float t12,
                       float t20, float t21, float t22) {

    cal->offset[0] = off_x;
    cal->offset[1] = off_y;
    cal->offset[2] = off_z;

    cal->transform[0][0] = t00; cal->transform[0][1] = t01; cal->transform[0][2] = t02;
    cal->transform[1][0] = t10; cal->transform[1][1] = t11; cal->transform[1][2] = t12;
    cal->transform[2][0] = t20; cal->transform[2][1] = t21; cal->transform[2][2] = t22;

    cal->is_calibrating = 0;
    cal->is_calibrated = 1;
}
