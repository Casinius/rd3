#include "rd3_bridge.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>

static bool validGrid(const Rd3RaceSnapshot& race)
{
    static const char ids[RD3_RACE_CARS][16] = {"gttu", "bgtx", "for1", "45gt"};
    if (race.player_index != 3 || race.laps != 1) return false;
    bool seen[RD3_RACE_CARS + 1]{};
    for (unsigned i = 0; i < RD3_RACE_CARS; ++i) {
        const auto& car = race.cars[i];
        if (std::strncmp(car.car_id, ids[i], sizeof(car.car_id)) != 0 ||
            car.rank < 1 || car.rank > RD3_RACE_CARS || seen[car.rank]) return false;
        seen[car.rank] = true;
    }
    return true;
}

static bool samePose(const Rd3Snapshot& a, const Rd3Snapshot& b)
{
    return std::memcmp(a.position, b.position, sizeof(a.position)) == 0 &&
        std::memcmp(a.rotation, b.rotation, sizeof(a.rotation)) == 0;
}

static int raceSmoke(const char* root)
{
    if (rd3_race_snapshot_size() != sizeof(Rd3RaceSnapshot)) {
        std::fprintf(stderr, "race snapshot size mismatch\n");
        return 1;
    }
    using Race = std::unique_ptr<Rd3Race, decltype(&rd3_race_destroy)>;
    Race race(rd3_race_create(root, "don1/rai", 1), rd3_race_destroy);
    Rd3RaceSnapshot grid{};
    if (!race || rd3_race_snapshot(race.get(), &grid) != 0) {
        std::fprintf(stderr, "race setup: %s\n", rd3_last_error());
        return 1;
    }
    if (!validGrid(grid) || grid.phase != RD3_RACE_COUNTDOWN || !(grid.countdown_s > 0)) {
        std::fprintf(stderr, "invalid starting grid\n");
        return 1;
    }

    Rd3Input input{};
    Rd3RaceSnapshot out{};
    bool moved[RD3_RACE_CARS]{};
    bool countdown = false, running = false;
    // Bound wall work even if the simulation clock stalls (five simulated minutes at 50 Hz).
    for (int frame = 0; frame < 300 * 50; ++frame) {
        if (rd3_race_step(race.get(), 0.02f, 1, &input, &out) != 0) {
            std::fprintf(stderr, "race step %d: %s\n", frame, rd3_last_error());
            return 1;
        }
        if (!validGrid(out)) {
            std::fprintf(stderr, "invalid grid or ranks at frame %d\n", frame);
            return 1;
        }
        if (out.phase == RD3_RACE_FINISHED) break;
        if (out.phase == RD3_RACE_COUNTDOWN) {
            if (running || out.race_time_s != 0) return 1;
            countdown = out.countdown_s < grid.countdown_s;
        } else if (out.phase == RD3_RACE_RUNNING) {
            running = true;
        } else return 1;
        for (unsigned i = 0; i < RD3_RACE_CARS; ++i) {
            const auto& start = grid.cars[i].state;
            const auto& state = out.cars[i].state;
            if (!running && !samePose(start, state)) {
                std::fprintf(stderr, "car %u moved during countdown\n", i);
                return 1;
            }
            for (unsigned axis = 0; axis < 3; ++axis) {
                if (!std::isfinite(state.position[axis])) return 1;
                if (std::fabs(state.position[axis] - start.position[axis]) > 5) moved[i] = true;
            }
        }
    }
    const auto& player = out.cars[grid.player_index];
    if (!countdown || !running || out.phase != RD3_RACE_FINISHED || player.state.completed_laps != 1 ||
        !(player.finished_at_s > 0 && player.finished_at_s <= out.race_time_s) ||
        !(player.best_lap_s > 0 && player.best_lap_s == player.last_lap_s && std::isfinite(player.best_lap_s))) {
        std::fprintf(stderr, "invalid race finish: phase=%u time=%.3f laps=%u finish=%.3f best=%.3f\n",
            out.phase, out.race_time_s, player.state.completed_laps, player.finished_at_s, player.best_lap_s);
        return 1;
    }
    Rd3RaceSnapshot frozen{};
    if (rd3_race_step(race.get(), 0.02f, 1, &input, &frozen) != 0 || !validGrid(frozen) ||
        frozen.phase != RD3_RACE_FINISHED || frozen.race_time_s != out.race_time_s) return 1;
    for (unsigned i = 0; i < RD3_RACE_CARS; ++i) {
        const auto& a = out.cars[i];
        const auto& b = frozen.cars[i];
        if (!moved[i] || !samePose(a.state, b.state) || a.rank != b.rank || a.gap_m != b.gap_m ||
            a.finished_at_s != b.finished_at_s || a.best_lap_s != b.best_lap_s) {
            std::fprintf(stderr, "car %u did not move or standings changed after finish\n", i);
            return 1;
        }
    }
    std::printf("C++ race OK: time=%.3f s best=%.3f s rank=%u\n", out.race_time_s, player.best_lap_s, player.rank);
    return 0;
}

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::fprintf(stderr, "usage: bridge-smoke /path/to/baked\n");
        return 2;
    }
    if (rd3_abi_version() != 1 || rd3_snapshot_size() != sizeof(Rd3Snapshot)) {
        std::fprintf(stderr, "ABI version/size mismatch\n");
        return 1;
    }
    using Session = std::unique_ptr<Rd3Session, decltype(&rd3_destroy)>;
    Session session(rd3_create(argv[1], "don1/rai", "45gt"), rd3_destroy);
    if (!session) {
        std::fprintf(stderr, "create: %s\n", rd3_last_error());
        return 1;
    }
    Rd3CarModelLayout layout{};
    if (rd3_car_model_layout(argv[1], "45gt", &layout) != 0) {
        std::fprintf(stderr, "car layout: %s\n", rd3_last_error());
        return 1;
    }
    if (layout.body_count == 0 || layout.body_count > RD3_CAR_MODEL_MAX_PRIMITIVES ||
        layout.wheel_count == 0 || layout.wheel_offsets[0] != 0 ||
        layout.wheel_offsets[4] != layout.wheel_count || layout.wheel_count > RD3_CAR_MODEL_MAX_PRIMITIVES) {
        std::fprintf(stderr, "invalid 45gt primitive layout\n");
        return 1;
    }
    bool seen[RD3_CAR_MODEL_MAX_PRIMITIVES]{};
    for (uint32_t i = 0; i < layout.body_count; ++i) {
        if (layout.body_primitives[i] >= RD3_CAR_MODEL_MAX_PRIMITIVES || seen[layout.body_primitives[i]])
            return 1;
        seen[layout.body_primitives[i]] = true;
    }
    for (uint32_t i = 0; i < layout.wheel_count; ++i) {
        if (layout.wheel_primitives[i] >= RD3_CAR_MODEL_MAX_PRIMITIVES || seen[layout.wheel_primitives[i]])
            return 1;
        seen[layout.wheel_primitives[i]] = true;
    }
    for (unsigned i = 0; i < 4; ++i)
        if (layout.wheel_offsets[i] >= layout.wheel_offsets[i + 1]) return 1;
    Rd3Input input{};
    Rd3Snapshot out{};
    if (rd3_snapshot(session.get(), &out) != 0) return 1;
    for (int frame = 0; frame < 500; ++frame) {
        if (rd3_step(session.get(), 0.02f, 1, &input, &out) != 0) {
            std::fprintf(stderr, "step %d: %s\n", frame, rd3_last_error());
            return 1;
        }
        for (float value : out.position)
            if (!std::isfinite(value)) return 1;
        if (!std::isfinite(out.speed_mps)) return 1;
    }
    if (rd3_step(session.get(), std::numeric_limits<float>::quiet_NaN(), 1, &input, &out) != -1)
        return 1;
    std::printf("C++ ABI OK: 500 frames; speed=%.3f m/s pos=(%.3f, %.3f, %.3f)\n",
        out.speed_mps, out.position[0], out.position[1], out.position[2]);
    return raceSmoke(argv[1]);
}
