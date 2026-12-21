/**
 * @brief Hard-iron (offset) + soft-iron (scale) calibration state for a
 *        3-axis magnetometer. Platform-independent: takes raw int16 samples,
 *        produces float offset/scale, and applies them to new readings.
 */

#ifndef MAG_CALIBRATION_H
#define MAG_CALIBRATION_H

#include <stdint.h>
#include <math.h>

#define MAG_CAL_MAX_SAMPLES 300 // Hafızada tutulacak nokta sayısı

// Kalite esikleri (MagCal_Finish)
#define MAG_CAL_MIN_SAMPLES     80
#define MAG_CAL_MIN_POINT_DIST_SQ 10000.0f // noktalar arasi en az 100 birim
#define MAG_CAL_MIN_CAP_POINTS  5     // +-X, +-Y, +-Z yonlerinin her birinde
#define MAG_CAL_MAX_AXIS_RATIO  3.0   // elipsoid en uzun / en kisa eksen
#define MAG_CAL_MAX_RESIDUAL    0.10f // kureden ortalama sapma (%10)
#define MAG_CAL_OUTLIER_FACTOR  2.5   // rms'in bu katindan fazla sapan atilir

// Erken bitis esikleri (daha siki)
#define MAG_CAL_EARLY_MIN_SAMPLES     150
#define MAG_CAL_EARLY_MIN_CAP_POINTS  12
#define MAG_CAL_EARLY_MAX_RESIDUAL    0.075f

// Donus kodlari
#define MAG_CAL_OK                 0
#define MAG_CAL_ERR_FEW_SAMPLES   -1  // yeterli nokta yok
#define MAG_CAL_ERR_FIT           -2  // elipsoid uydurulamadi
#define MAG_CAL_ERR_SHAPE         -3  // elipsoid cok basik
#define MAG_CAL_ERR_COVERAGE      -4  // bazi yonlere cevrilmedi
#define MAG_CAL_ERR_RESIDUAL      -5  // noktalar elipsoide oturmuyor

/**
 * @brief Tam 3D Elipsoit Uydurma (Hard-Iron + 3x3 Soft-Iron Matris)
 */
typedef struct {
    float offset[3];            // Hard-iron (Merkez kayması)
    float transform[3][3];      // Soft-iron 3x3 Çapraz Düzeltme Matrisi

    float buffer[MAG_CAL_MAX_SAMPLES][3]; // Veri toplama havuzu
    uint16_t sample_count;

    uint8_t is_calibrating;
    uint8_t is_calibrated;

    // Son kalibrasyonun kalite bilgileri
    uint8_t coverage_mask;      // bit0:+X bit1:-X bit2:+Y bit3:-Y bit4:+Z bit5:-Z
    float fit_residual;         // kureden sapma (0.02 = %2)
    float axis_ratio;
    uint16_t outlier_count;
} MagCal_t;

/**
 * @brief  Kalibrasyon oturumunu başlatır.
 */
void MagCal_Start(MagCal_t *cal);

/**
 * @brief  Her döngüde çağrılır. Sensör yeterince hareket etmişse yeni noktayı kaydeder.
 * @retval 1: Buffer doldu (kalibrasyon bitirilebilir), 0: Toplamaya devam.
 */
uint8_t MagCal_Update(MagCal_t *cal, int16_t raw_x, int16_t raw_y, int16_t raw_z);

/**
 * @brief  Elipsoid uydurup offset ve 3x3 matrisi hesaplar. Basarisizsa eski kalibrasyon korunur.
 * @retval MAG_CAL_OK ya da MAG_CAL_ERR_*
 */
int8_t MagCal_Finish(MagCal_t *cal);

/**
 * @brief  MagCal_Finish'in siki esikli hali. Basariliysa kalibrasyonu bitirir.
 * @retval MAG_CAL_OK: erken bitti, diger: devam
 */
int8_t MagCal_Try_Early_Finish(MagCal_t *cal);

/**
 * @brief  3x3 matris çarpımıyla çapraz kirlilikleri temizler ve gerçek açıyı verir.
 */
void MagCal_Apply(const MagCal_t *cal, int16_t raw_x, int16_t raw_y,
                   int16_t raw_z, float *out_x, float *out_y, float *out_z);

/**
 * @brief Hesaplanmış 3x3 elipsoit matrisini ve ofsetleri sisteme manuel yükler
 */
void MagCal_Set_Manual(MagCal_t *cal,
                       float off_x, float off_y, float off_z,
                       float t00, float t01, float t02,
                       float t10, float t11, float t12,
                       float t20, float t21, float t22);
#endif /* MAG_CALIBRATION_H */
