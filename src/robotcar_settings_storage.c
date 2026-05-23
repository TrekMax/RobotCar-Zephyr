#include "robotcar_settings_storage.h"

#include <errno.h>
#include <stdbool.h>
#include <sys/types.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/storage/flash_map.h>

#define ROBOTCAR_SETTINGS_NVS_ID 1u
#define ROBOTCAR_NVS_PARTITION storage_partition
#define ROBOTCAR_NVS_PARTITION_DEVICE PARTITION_DEVICE(ROBOTCAR_NVS_PARTITION)
#define ROBOTCAR_NVS_PARTITION_OFFSET PARTITION_OFFSET(ROBOTCAR_NVS_PARTITION)
#define ROBOTCAR_NVS_PARTITION_SIZE PARTITION_SIZE(ROBOTCAR_NVS_PARTITION)

static struct nvs_fs settings_nvs;
static bool settings_nvs_mounted;

static int settings_nvs_mount(void)
{
	struct flash_pages_info info;
	int ret;

	if (settings_nvs_mounted) {
		return 0;
	}

	settings_nvs.flash_device = ROBOTCAR_NVS_PARTITION_DEVICE;
	if (!device_is_ready(settings_nvs.flash_device)) {
		return -ENODEV;
	}

	settings_nvs.offset = ROBOTCAR_NVS_PARTITION_OFFSET;
	ret = flash_get_page_info_by_offs(settings_nvs.flash_device,
					  settings_nvs.offset, &info);
	if (ret != 0) {
		return ret;
	}

	settings_nvs.sector_size = info.size;
	settings_nvs.sector_count =
		(uint16_t)(ROBOTCAR_NVS_PARTITION_SIZE / info.size);
	if (settings_nvs.sector_count < 2u) {
		return -EINVAL;
	}

	ret = nvs_mount(&settings_nvs);
	if (ret == 0) {
		settings_nvs_mounted = true;
	}
	return ret;
}

int robotcar_zephyr_settings_load(struct robotcar_settings *settings)
{
	ssize_t len;
	int ret;

	if (settings == NULL) {
		return -EINVAL;
	}

	robotcar_settings_defaults(settings);
	ret = settings_nvs_mount();
	if (ret != 0) {
		return ret;
	}

	len = nvs_read(&settings_nvs, ROBOTCAR_SETTINGS_NVS_ID, settings,
		       sizeof(*settings));
	if (len == (ssize_t)sizeof(*settings)) {
		robotcar_settings_sanitize(settings);
		return 0;
	}

	robotcar_settings_defaults(settings);
	return (len < 0) ? (int)len : -EINVAL;
}

int robotcar_zephyr_settings_save(const struct robotcar_settings *settings)
{
	struct robotcar_settings sanitized;
	ssize_t len;
	int ret;

	if (settings == NULL) {
		return -EINVAL;
	}

	ret = settings_nvs_mount();
	if (ret != 0) {
		return ret;
	}

	sanitized = *settings;
	robotcar_settings_sanitize(&sanitized);
	len = nvs_write(&settings_nvs, ROBOTCAR_SETTINGS_NVS_ID, &sanitized,
			sizeof(sanitized));
	return (len < 0) ? (int)len : 0;
}

int robotcar_zephyr_settings_reset(void)
{
	int ret = settings_nvs_mount();

	if (ret != 0) {
		return ret;
	}

	ret = nvs_delete(&settings_nvs, ROBOTCAR_SETTINGS_NVS_ID);
	return (ret == -ENOENT) ? 0 : ret;
}
