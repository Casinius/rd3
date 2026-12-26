#ifndef RD3_BRIDGE_H
#define RD3_BRIDGE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct Rd3Session Rd3Session;
/* Effective simulation limits, not verified real-car specifications.
   max_reference_rad is the equivalent bicycle steering angle; inner wheel
   angle can be larger after Ackermann. No steering-wheel ratio is implied. */
typedef struct Rd3SteeringInfo {
    float max_reference_rad;
    float full_right_fl_rad, full_right_fr_rad;
    float wheelbase_m, front_track_m;
} Rd3SteeringInfo;
uintptr_t rd3_steering_info_size(void);
int32_t rd3_car_steering_info(const char *root, const char *car_id, Rd3SteeringInfo *out);
typedef struct Rd3Input {
    float throttle, brake, steer, handbrake;
    uint32_t shift_up, shift_down;
} Rd3Input;
#define RD3_CAR_MODEL_MAX_PRIMITIVES 512u
typedef struct Rd3CarModelLayout {
    uint32_t body_count;
    uint32_t wheel_offsets[5]; /* [start,end) offsets for FL, FR, RL, RR in wheel_primitives */
    uint32_t wheel_count;
    float body_drop_guess;
    float wheel_mount_y[4];
    float suspension_rest_length[4];
    /* Fallback wheel centers (FL,FR,RL,RR), only used when parts.json lacks
       usable frame translations; mirrors rd3-app car_wheel_rig fallback. */
    float fallback_wheel_centers[12];
    uint32_t body_primitives[RD3_CAR_MODEL_MAX_PRIMITIVES];
    uint32_t wheel_primitives[RD3_CAR_MODEL_MAX_PRIMITIVES];
} Rd3CarModelLayout;
typedef struct Rd3Snapshot {
    float position[3];
    /* Quaternion x,y,z,w; rbfx uses w,x,y,z constructor order. */
    float rotation[4];
    float velocity[3];
    float speed_mps, rpm;
    float wheel_spin[4], wheel_steer[4], wheel_compression[4];
    int32_t gear;
    uint32_t completed_laps;
} Rd3Snapshot;

typedef struct Rd3Race Rd3Race;
#define RD3_RACE_CARS 4u
#define RD3_RACE_COUNTDOWN 0u
#define RD3_RACE_RUNNING 1u
#define RD3_RACE_FINISHED 2u
typedef struct Rd3RacerSnapshot {
    Rd3Snapshot state;
    char car_id[16];
    uint32_t rank;
    float gap_m;
    /* Unavailable times are -1. */
    double current_lap_s, last_lap_s, best_lap_s, finished_at_s;
} Rd3RacerSnapshot;
typedef struct Rd3RaceSnapshot {
    uint32_t phase, player_index, laps;
    float countdown_s;
    double race_time_s;
    /* Grid order: gttu, bgtx, for1, selected player car. If the player takes
       one of the AI cars, that AI seat is filled by 45gt instead. */
    Rd3RacerSnapshot cars[RD3_RACE_CARS];
} Rd3RaceSnapshot;

Rd3Race *rd3_race_create(const char *root, const char *track, uint32_t laps);
/* Same as rd3_race_create, with a manifest car ID (e.g. "ecir") in the
   player grid slot instead of the default "45gt". */
Rd3Race *rd3_race_create_for_car(const char *root, const char *track, uint32_t laps,
    const char *player_car);
void rd3_race_destroy(Rd3Race *race);
uintptr_t rd3_race_snapshot_size(void);
int32_t rd3_race_snapshot(const Rd3Race *race, Rd3RaceSnapshot *out);
/* autopilot: 0 manual, 1 AI. Finished races stay frozen. */
int32_t rd3_race_step(Rd3Race *race, float dt, uint32_t autopilot,
    const Rd3Input *input, Rd3RaceSnapshot *out);
int32_t rd3_race_reset_player(Rd3Race *race);

uint32_t rd3_abi_version(void);
uintptr_t rd3_snapshot_size(void);
/* Text is borrowed and valid until next failing call on this thread. */
const char *rd3_last_error(void);
/* root points at baked/; track key, e.g. "don1/rai"; car key, e.g. "45gt". */
Rd3Session *rd3_create(const char *root, const char *track, const char *car);
int32_t rd3_snapshot(const Rd3Session *session, Rd3Snapshot *out);
/* mode: 0 manual, 1 autopilot. dt must be finite in [0, 0.25]. */
int32_t rd3_step(Rd3Session *session, float dt, uint32_t mode,
    const Rd3Input *input, Rd3Snapshot *out);
/* Resolve the canonical GLB primitive partition from AssetRoot::wheel_split. */
uintptr_t rd3_car_model_layout_size(void);
int32_t rd3_car_model_layout(const char *root, const char *car_id, Rd3CarModelLayout *out);
void rd3_destroy(Rd3Session *session);
#ifdef __cplusplus
}
#endif
#endif
