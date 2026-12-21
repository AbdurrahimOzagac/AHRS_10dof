/**
 ******************************************************************************
 * @file    mag_cal_storage.h
 * @brief   Manyetometre kalibrasyonunu dahili Flash'a kaydeder / okur.
 * @details Sektor 11 (0x080E0000). Linker'da FLASH 896K yapildi, kod buraya tasmaz.
 ******************************************************************************
 */
#ifndef INC_MAG_CAL_STORAGE_H_
#define INC_MAG_CAL_STORAGE_H_

#include <stdint.h>
#include "mag_calibration.h"

#define MAGCAL_STORAGE_OK            0
#define MAGCAL_STORAGE_ERR_EMPTY    -1  // kayit yok
#define MAGCAL_STORAGE_ERR_VERSION  -2  // farkli surum
#define MAGCAL_STORAGE_ERR_CHECKSUM -3  // kayit bozuk
#define MAGCAL_STORAGE_ERR_FLASH    -4  // silme/yazma hatasi

/**
 * @brief  offset ve transform'u Flash'a yazar (sektor silme ~1-2 sn).
 */
int8_t MagCalStorage_Save(const MagCal_t *cal);

/**
 * @brief  Kayit gecerliyse cal'a yukler, degilse cal'a dokunmaz.
 */
int8_t MagCalStorage_Load(MagCal_t *cal);

#endif /* INC_MAG_CAL_STORAGE_H_ */
