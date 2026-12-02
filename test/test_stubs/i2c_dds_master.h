#pragma once
#include <stdbool.h>
#include <stdint.h>
#define DDS_NUM_SLAVES 2
typedef struct { bool initialized; } dds_master_t;
int dds_master_set_enable(dds_master_t *dds, uint8_t idx, bool enabled);
