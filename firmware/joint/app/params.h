// Parameter storage API.
// Module: #13   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef PARAMS_H
#define PARAMS_H

#include <stdbool.h>
#include <stdint.h>
#include "calibration.h"

// HEADER FIELD 
#define PARAMS_MAGIC                    0x50524D53u     // to identify the page holds a record (just a fixed random constant i chose)
#define PARAMS_VERSION                  1u              // increment after each params_t change
#define PARAMS_NODE_ID_UNCONFIGURED     0x7Fu           // default: reserved --> never a real joint
#define PARAMS_NODE_ID_MIN              1u              // 0 is avoided since its reserved for broadcast
#define PARAMS_NODE_ID_MAX              0x7Fu           // 7-bit field in the CAN ID (all 1s)
#define PARAMS_PAGE_SIZE                2048u           // RM0440 ---> 2 KB pages on the G431

// PURPOSE: at boot, params will load the joint settings from flash:
//          - calibration results
//          - gains
//          - limits
//          - node ID

// ----------> if the data is missing/corrupt/unknown version ---> should fall back to safe defaults

// 128 KB of flash memory in a bank ---> with ---> 2 KB pages

typedef struct {
    float kp_idq;   // V/A (current_loop) --- d and q have the same gains
    float ki_idq;   // V/(A*s) 
    float kp_vel;   // Nm/(rad/s)
    float ki_vel;   // Nm/rad
    float kp_pos;   // 1/s 
} params_gains_t;   // no Ts since it comes from loop rate

typedef struct {
    float torque_max;   // Nm ------------- output side, from gearbox's limit
    float i_q_max;      // A --- current_loop clamp
    float vel_max;      // rad/s --- output side
    float accel_max;    // rad/s^2
    float pos_min;      // rad --- soft limits in the joint frame
    float pos_max;      // rad
} params_limits_t;

typedef struct {
    uint8_t node_id;        // FIRST: bootloader reads it at a fixed offset in every version
    bool is_calibrated;     // false = cal is ignored ---> must calibrate before ARMED
    calibration_data_t cal; // NEED: pole_pairs, dir, theta_offset, offset_ref
    params_gains_t gains;
    params_limits_t limits;
} params_t;

typedef struct {
    uint32_t magic;     // PARAMS_MAGIC
    uint16_t version;   // PARAMS_VERSION during write time
    uint16_t size;      // sizeof(params_t) at write time --- payload size hence size of params_t
    uint32_t sequence;  // +1 every save, highest value wins
    uint32_t crc;       // CRC-32 over magic [...] sequence (12 B) --> then payload
} params_header_t;      // 16 B = 2 double words written last

typedef struct {
    bool (*erase_page)(uint32_t page_addr);                             // set the whole page to 0xFF --- represents a blank/empty value
    bool (*write_double_word)(uint32_t addr, uint64_t data);            // dword = 8 bytes / 64 bits --- make sure the target is erased before writing
    bool (*read)(uint32_t addr, void *data_destination, uint32_t len);
    uint32_t page_addr[2];                                              // use 2 pages in ping-pong form for power loss safety
} params_flash_t;

typedef enum {
    PARAMS_OK = 0,          // loaded newest valid copy
    PARAMS_OK_MIGRATED,     // loaded an older version and upgraded
    PARAMS_DEFAULT_EMPTY,   // both pages are erased (on first boot)
    PARAMS_DEFAULT_CORRUPT, // no copy passed magic/size/CRC
    PARAMS_DEFAULT_VERSION, // unknown version
    PARAMS_DEFAULT_RANGE,   // CRC fine but a value is out of range (NaN, pole_pairs 0, bad node ID)
} params_status_t;

//bump up version whenever params_t changes so you can keep track of older versions
//check size to know if its a truncated record

//params_t (calibration, gains, limits, node_id) 

params_status_t params_init(const params_flash_t *flash);
const params_t *params_get(void); //a read only view for modules to see
bool params_set(const params_t *new_params); //range checks then updates RAM copy only
bool params_save(void); //writes to the oder page -> only in IDLE
void params_get_defaults(params_t *out);
bool params_in_range(const params_t *p);                   // NaN, limits, node ID, cal if calibrated
uint32_t params_crc32(uint32_t crc, const void *data, uint32_t len); // zlib style: start with 0, chainable

#endif // PARAMS_H