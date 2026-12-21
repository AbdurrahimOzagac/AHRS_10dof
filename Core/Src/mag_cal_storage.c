/**
 ******************************************************************************
 * @file    mag_cal_storage.c
 * @brief   Manyetometre kalibrasyonunu dahili Flash'a kaydetme / okuma.
 ******************************************************************************
 */
#include <stddef.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "mag_cal_storage.h"

// Sektor 11: 0x080E0000 - 0x080FFFFF (128 KB)
#define MAGCAL_FLASH_SECTOR     FLASH_SECTOR_11
#define MAGCAL_FLASH_ADDR       0x080E0000UL

#define MAGCAL_MAGIC            0x4D414743UL   /* "MAGC" */
#define MAGCAL_VERSION          1UL

// Butun alanlar 4 bayt, word word yazilir
typedef struct {
	uint32_t magic;
	uint32_t version;
	float offset[3];
	float transform[3][3];
	uint32_t checksum;      // magic..transform FNV-1a
} MagCalRecord_t;

#define MAGCAL_RECORD_WORDS  (sizeof(MagCalRecord_t) / sizeof(uint32_t))

// FNV-1a 32 bit
static uint32_t MagCal_Checksum(const MagCalRecord_t *rec) {
	const uint8_t *p = (const uint8_t*) rec;
	size_t len = offsetof(MagCalRecord_t, checksum);
	uint32_t hash = 2166136261UL;

	for (size_t i = 0; i < len; i++) {
		hash ^= p[i];
		hash *= 16777619UL;
	}
	return hash;
}

int8_t MagCalStorage_Save(const MagCal_t *cal) {
	MagCalRecord_t rec;

	rec.magic = MAGCAL_MAGIC;
	rec.version = MAGCAL_VERSION;
	memcpy(rec.offset, cal->offset, sizeof(rec.offset));
	memcpy(rec.transform, cal->transform, sizeof(rec.transform));
	rec.checksum = MagCal_Checksum(&rec);

	const uint32_t *words = (const uint32_t*) &rec;
	int8_t result = MAGCAL_STORAGE_OK;

	// 1- Unlock Flash
	HAL_FLASH_Unlock();

	// 2- Clear target sector
	FLASH_EraseInitTypeDef erase = { 0 };
	uint32_t sector_error = 0;
	erase.TypeErase = FLASH_TYPEERASE_SECTORS;
	erase.Sector = MAGCAL_FLASH_SECTOR;
	erase.NbSectors = 1;
	erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

	if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK) {
		result = MAGCAL_STORAGE_ERR_FLASH;
	} else {
		// 3- Write data on flash (word word)
		for (uint32_t i = 0; i < MAGCAL_RECORD_WORDS; i++) {
			if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
					MAGCAL_FLASH_ADDR + i * 4U, words[i]) != HAL_OK) {
				result = MAGCAL_STORAGE_ERR_FLASH;
				break;
			}
		}
	}

	// 4- Lock Flash
	HAL_FLASH_Lock();

	return result;
}

int8_t MagCalStorage_Load(MagCal_t *cal) {
	// Flash dogrudan bellek gibi okunur
	const MagCalRecord_t *rec = (const MagCalRecord_t*) MAGCAL_FLASH_ADDR;

	if (rec->magic != MAGCAL_MAGIC)
		return MAGCAL_STORAGE_ERR_EMPTY;

	if (rec->version != MAGCAL_VERSION)
		return MAGCAL_STORAGE_ERR_VERSION;

	if (rec->checksum != MagCal_Checksum(rec))
		return MAGCAL_STORAGE_ERR_CHECKSUM;

	memcpy(cal->offset, rec->offset, sizeof(cal->offset));
	memcpy(cal->transform, rec->transform, sizeof(cal->transform));
	cal->is_calibrating = 0;
	cal->is_calibrated = 1;

	return MAGCAL_STORAGE_OK;
}
