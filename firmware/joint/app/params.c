// Parameters in flash with CRC and version; defaults if invalid.
// Module: #13   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "params.h"

params_status_t params_init(const params_flash_t *flash)
{

}

const params_t *params_get(void); //a read only view for modules to see

bool params_set(const params_t *new_params)
{

} //range checks then updates RAM copy only

bool params_save(void)
{

} //writes to the oder page -> only in IDLE

void params_get_defaults(params_t *out)
{

}

bool params_in_range(const params_t *p)
{

}                   // NaN, limits, node ID, cal if calibrated

uint32_t params_crc32(uint32_t crc, const void *data, uint32_t len)
{

} // zlib style: start with 0, chainable