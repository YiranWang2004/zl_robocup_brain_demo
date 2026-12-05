#pragma once
// 状态反馈无法区分人工阻尼和其他阻尼：统一优先停止，避免自动重新上力。
struct ManualDampGuard {
    bool locked=false;
    bool preparationSeen=false;
    void observe(bool damping, bool preparing, bool active) {
        if (damping) { locked=true; preparationSeen=false; }
        else if (locked && preparing) preparationSeen=true;
        else if (locked && preparationSeen && active) {
            locked=false; preparationSeen=false;
        }
    }
};
