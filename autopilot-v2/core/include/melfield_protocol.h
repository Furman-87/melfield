/**
 * @file melfield_protocol.h
 * @brief Shared MSP binary protocol contract between DAKEFPVF722 FC and ESP companion.
 *
 * All multi-byte integers are little-endian (native on STM32F722 & ESP8266/ESP32).
 * Compatible with Betaflight 2026.6.2 MSP v1 (unused IDs 197, 198, 199; avoids 208=MSP_RESET_CONF).
 */
#ifndef MELFIELD_PROTOCOL_H
#define MELFIELD_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Existing MSP command (backward-compatible 10-byte prefix, extended to 18 bytes) */
#define MSP_MELFIELD_POSITION    199U
/* New MSP command: FC -> companion full estimator/sensor health diagnostics (16 bytes) */
#define MSP_MELFIELD_DIAG        198U
/* New MSP command: companion -> FC direct 3D setpoint & mission mode (12 bytes, no stick fighting!) */
#define MSP_MELFIELD_SET_TARGET  197U

/* Bitmask for melfield_pos_msg_t.flags */
#define MF_FLAG_VALID_XY         (1U << 0)
#define MF_FLAG_ARMED            (1U << 1)
#define MF_FLAG_POS_HOLD_ACTIVE  (1U << 2)
#define MF_FLAG_VALID_Z          (1U << 3)
#define MF_FLAG_ON_GROUND        (1U << 4)
#define MF_FLAG_SETTLED          (1U << 5) /* Laser-ready: pos err < 5cm, vel < 8cm/s, tilt < 6deg */
#define MF_FLAG_FLOW_HEALTHY     (1U << 6)
#define MF_FLAG_RF_HEALTHY       (1U << 7)

/* FC autopilot internal flight phase (reported in mf_msp_position_t.ap_phase) */
typedef enum {
    MF_PHASE_IDLE = 0,
    MF_PHASE_SPOOL,
    MF_PHASE_LIFTOFF,
    MF_PHASE_CLIMB,
    MF_PHASE_HOVER,
    MF_PHASE_MOVE,
    MF_PHASE_LAND,
    MF_PHASE_TOUCHDOWN,
    MF_PHASE_EMERG_LAND,
} mf_phase_e;

/* Target mode commands sent in melfield_target_msg_t.cmd_mode */
typedef enum {
    MF_CMD_NONE        = 0,  /* No companion target override; normal Betaflight/RC control */
    MF_CMD_IDLE        = 1,  /* On ground, ACRO, motors idle */
    MF_CMD_TAKEOFF     = 2,  /* Spool -> Liftoff -> Climb to target_alt_cm, lock XY */
    MF_CMD_HOVER_HOLD  = 3,  /* Hold target_n_cm, target_e_cm, target_alt_cm */
    MF_CMD_MOVE_TO     = 4,  /* Smooth S-curve move to target_n_cm, target_e_cm, target_alt_cm */
    MF_CMD_LAND        = 5,  /* Precision XY-held descent + automatic touchdown disarm */
    MF_CMD_EMERG_LAND  = 6,  /* Level-attitude emergency descent (no flow required) */
} mf_cmd_mode_e;

/* MSP_MELFIELD_POSITION (199) response: 18 bytes (first 10 bytes 100% compatible with legacy ESP!) */
typedef struct __attribute__((packed)) {
    int16_t  pos_n_cm;       /* Estimated North position from takeoff origin (cm) */
    int16_t  pos_e_cm;       /* Estimated East position from takeoff origin (cm) */
    int16_t  vel_n_cms;      /* Estimated North velocity (cm/s) */
    int16_t  vel_e_cms;      /* Estimated East velocity (cm/s) */
    uint8_t  flags;          /* MF_FLAG_* bitmask */
    uint8_t  trust_xy_pct;   /* 0..100 */
    /* Extended bytes [10..17] */
    int16_t  agl_cm;         /* Rangefinder-fused height above ground (cm) */
    int16_t  vel_u_cms;      /* Vertical velocity (cm/s) */
    uint8_t  ap_phase;       /* Current FC autopilot phase (mf_phase_e) */
    uint8_t  flow_quality;   /* Optical flow quality 0..100 */
    uint16_t hover_thr_pwm;  /* Online-adapted hover throttle PWM (1050..1800) */
} mf_msp_position_t;

/* MSP_MELFIELD_SET_TARGET (209) request: 12 bytes */
typedef struct __attribute__((packed)) {
    uint8_t  cmd_mode;       /* mf_cmd_mode_e */
    uint8_t  seq;            /* Monotonic sequence counter for deduplication */
    int16_t  target_n_cm;    /* Target North (cm, ENU from takeoff origin) */
    int16_t  target_e_cm;    /* Target East (cm, ENU from takeoff origin) */
    int16_t  target_alt_cm;  /* Target AGL altitude (cm) */
    uint16_t max_vel_cms;    /* Max horizontal speed (cm/s, 0 = default 45 cm/s) */
    int16_t  target_yaw_deg; /* Reserved / desired heading deg (-1 = hold current yaw) */
} mf_msp_set_target_t;

/* MSP_MELFIELD_DIAG (208) response: 16 bytes */
typedef struct __attribute__((packed)) {
    int16_t  acc_bias_n_cmss; /* Learned North accelerometer bias (cm/s^2) */
    int16_t  acc_bias_e_cmss; /* Learned East accelerometer bias (cm/s^2) */
    int16_t  acc_bias_u_cmss; /* Learned Up accelerometer bias (cm/s^2) */
    int16_t  rf_raw_cm;       /* Raw rangefinder distance to floor (cm, -1 invalid) */
    uint16_t flow_dt_ms;      /* Measured optical flow packet period (ms) */
    uint16_t flow_reject_cnt; /* Innovation-gated outlier count */
    int16_t  pos_err_cm;      /* Distance from current position to active target (cm) */
    uint8_t  preflight_mask;  /* 0 = all OK, bitmask of preflight failure reasons */
    uint8_t  reserved;
} mf_msp_diag_t;

/* Preflight failure bitmask */
#define MF_PREFLIGHT_NO_RF        (1U << 0)
#define MF_PREFLIGHT_NO_FLOW      (1U << 1)
#define MF_PREFLIGHT_BAD_TILT     (1U << 2)
#define MF_PREFLIGHT_BAD_HOVER    (1U << 3)
#define MF_PREFLIGHT_RF_OUT_RANGE (1U << 4)

#ifdef __cplusplus
}
#endif

#endif /* MELFIELD_PROTOCOL_H */
