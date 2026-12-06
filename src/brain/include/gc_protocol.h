#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include "RoboCupGameControlData.h"

// 协议依据：HSL GameController v7.0.0，提交 f15ab3f0884812f615d14bb27ebeb00b371730e6。
// v20 按字节解析，避免结构体对齐、主机端序和旧HL结构混用。
namespace gc_protocol {
constexpr size_t v20_size = 158;
struct Packet {
    HlRoboCupGameControlData legacy{};
    bool stopped = false;
    uint8_t game_phase = 0, set_play = 0;
    int16_t secs_remaining = 0, secondary_time = 0;
    std::array<uint16_t, 2> budgets{};
    std::array<uint8_t, 2> goalkeeper_colours{};
};
inline uint16_t u16(const uint8_t* p) { return uint16_t(p[0]) | (uint16_t(p[1]) << 8); }
inline int16_t i16(const uint8_t* p) {
    const int v = u16(p); return static_cast<int16_t>(v < 32768 ? v : v - 65536);
}
inline bool decode(const uint8_t* p, size_t n, Packet& out, std::string& error) {
    out = Packet{};
    if (n < 5 || std::memcmp(p, "RGme", 4)) { error = "报文头错误（不接收监视器RGTD）"; return false; }
    auto& d = out.legacy;
    if (p[4] == 12) {
        static_assert(sizeof(HlRoboCupGameControlData) == 688, "HL布局不匹配");
        if (n != sizeof(d) || p[5] != 0) { error = "HL v12长度或版本错误"; return false; }
        std::memcpy(&d, p, sizeof(d)); // 支持平台为小端NX/3588/x86。
    } else if (p[4] == 20) {
        if (n != v20_size) { error = "v20长度必须为158字节"; return false; }
        if (p[8] > 1 || p[12] > 1) { error = "v20布尔字段非法"; return false; }
        std::memcpy(d.header, p, 4);
        d.version = 20; d.packetNumber = p[5]; d.playersPerTeam = p[6];
        d.gameType = p[7]; out.stopped = p[8]; out.game_phase = p[9];
        d.state = p[10]; out.set_play = p[11]; d.firstHalf = p[12]; d.kickOffTeam = p[13];
        out.secs_remaining = i16(p + 14); out.secondary_time = i16(p + 16);
        // 旧字段保持非负；完整有符号计时通过新增字段传给Brain。
        d.secsRemaining = std::max<int>(0, out.secs_remaining);
        d.secondaryTime = std::max<int>(0, out.secondary_time);
        d.secondaryStateInfo[0] = static_cast<char>(d.kickOffTeam);
        for (size_t t = 0; t < 2; ++t) {
            const auto* q = p + 18 + t * 70;
            auto& team = d.teams[t];
            team.teamNumber = q[0]; team.fieldPlayerColour = q[1];
            out.goalkeeper_colours[t] = q[2];
            team.score = q[4]; team.penaltyShot = q[5]; team.singleShots = u16(q + 6);
            out.budgets[t] = u16(q + 8);
            // 线上20个槽位完整长度已核验；Brain现有阵容上限11人。
            for (size_t j = 0; j < HL_MAX_NUM_PLAYERS; ++j) {
                auto& r = team.players[j]; const auto* v = q + 10 + j * 3;
                r.penalty = j >= d.playersPerTeam ? PENALTY_SUBSTITUTE : v[0];
                if (r.penalty == 12 || r.penalty == 13) r.penalty = PENALTY_SUBSTITUTE;
                r.secsTillUnpenalised = v[1]; r.yellowCardCount = v[2];
                r.redCardCount = v[0] == 12; r.goalKeeper = q[3] == j + 1;
            }
        }
    } else { error = "仅支持HL v12和HSL v20"; return false; }
    if (d.playersPerTeam < 1 || d.playersPerTeam > HL_MAX_NUM_PLAYERS ||
        d.teams[0].teamNumber == d.teams[1].teamNumber) {
        error = "球员人数或队号非法/超出Brain支持范围"; return false;
    }
    error.clear(); return true;
}

struct State { uint8_t primary, secondary, stage; bool direct_shoot; };
inline State state_v20(uint8_t primary, bool stopped, uint8_t phase, uint8_t set_play,
                       uint8_t kicking_team, int own_team) {
    // 255由现有Brain映射为UNSUPPORTED，全局运动门控禁止移动/踢球/自动起身。
    if (primary > 4 || phase > 3 || set_play > 6 || stopped) return {0, 255, 0, false};
    if (phase == 3) return {0, 3, 0, false};
    if (phase == 1 || set_play == 3) return {0, 255, 0, false}; // 点球专项尚未实现。
    // 常规和加时采用同一比赛树，INITIAL/END不可变成任意球走位。
    if (!set_play || primary == 0 || primary == 4) return {primary, 0, 0, false};
    constexpr uint8_t legacy_types[] = {0, 4, 5, 6, 9, 8, 7};
    if (primary == 3 && kicking_team == own_team)
        return {3, 0, 0, set_play == 1 || set_play == 5};
    // 对方执行期间仍保持避让且禁止踢球，直至裁判清除setPlay。
    return {3, legacy_types[set_play], static_cast<uint8_t>(primary == 2 ? 2 : 1), false};
}

inline std::array<uint8_t, 32> status_v4(uint8_t team, uint8_t player, bool fallen,
                                      float x, float y, float yaw, float age, float bx, float by) {
    std::array<uint8_t, 32> b{};
    std::memcpy(b.data(), "RGrt", 4); b[4] = 4; b[5] = player; b[6] = team; b[7] = fallen;
    const float values[] = {x * 1000.f, y * 1000.f, yaw, age, bx * 1000.f, by * 1000.f};
    static_assert(sizeof(float) == 4, "要求32位float");
    for (int i = 0; i < 6; ++i) {
        float v = std::isfinite(values[i]) ? values[i] : (i == 3 ? -1.f : 0.f);
        uint32_t bits; std::memcpy(&bits, &v, 4);
        for (int k = 0; k < 4; ++k) b[8 + i * 4 + k] = (bits >> (8 * k)) & 255;
    }
    return b;
}
} // namespace gc_protocol
