#pragma once
#include <string_view>

namespace match_motion {
struct Permission { bool move; bool kick; bool recover; };

// 正常比赛树服从裁判；独立测试树与无裁判 agent 模式保留原有操作契约。
inline bool managed(std::string_view treeFile, bool agentMode) {
    const auto slash = treeFile.find_last_of("/\\");
    const auto name = slash == std::string_view::npos ? treeFile : treeFile.substr(slash+1);
    return !agentMode && name == "game.xml";
}

// READY 是站位许可，不是踢球许可。SET 只保留跌倒后的最小起身入口；STOP 连起身也禁止。
// FREE_KICK 三阶段沿用本仓库 GC 接口：GET_READY 允许避让/就位，STOP 和 SET 禁位移。
inline Permission evaluate(bool enabled, std::string_view state, std::string_view type,
                           std::string_view substate, bool penalized) {
    if (!enabled) return {true, true, true};
    if (penalized || type == "TIMEOUT") return {false, false, false};
    if (type == "NONE") {
        if (state == "PLAY") return {true, true, true};
        if (state == "READY") return {true, false, true};
        if (state == "SET") return {false, false, true};
    } else if (type == "FREE_KICK" && state == "PLAY") {
        if (substate == "GET_READY") return {true, false, true};
        if (substate == "SET") return {false, false, true};
    }
    // INITIAL、END、STOP、尚未收到裁判信息及未知状态，均不自行推进比赛。
    return {false, false, false};
}
}
