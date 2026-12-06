#pragma once

// Field dimensions: measurements parallel to the baseline are lengths,
// measurements perpendicular to the baseline are widths. Names align with rules.
struct FieldDimensions
{
    double length;            // Field length
    double width;             // Field width
    double penaltyDist;       // Distance from penalty mark to baseline
    double goalWidth;         // Goal width
    double circleRadius;      // Center circle radius
    double penaltyAreaLength; // Penalty area length
    double penaltyAreaWidth;  // Penalty area width
    double goalAreaLength;    // Goal area length
    double goalAreaWidth;     // Goal area width
    // 新场地按规则给出的白线外缘尺寸；旧场地 lineWidth=0 保留原地图坐标。
    double lineWidth = 0.0;
    double goalDepth = 0.7;
    double goalHeight = 1.8;
    double cornerArcRadius = 0.0;
    double pointDiameter = 0.1;
    double runoff = 1.5;

    FieldDimensions lineCenters() const {
        auto f = *this;
        f.length -= lineWidth;
        f.width -= lineWidth;
        f.penaltyDist -= lineWidth / 2.0;
        f.circleRadius -= lineWidth / 2.0;
        f.penaltyAreaLength -= lineWidth;
        f.penaltyAreaWidth -= lineWidth;
        f.goalAreaLength -= lineWidth;
        f.goalAreaWidth -= lineWidth;
        f.cornerArcRadius = cornerArcRadius > 0 ? cornerArcRadius - lineWidth / 2.0 : 0.0;
        f.lineWidth = 0.0; // 防止重复换算。
        return f;
    }
};
const FieldDimensions FD_KIDSIZE{9, 6, 1.5, 2.6, 0.75, 2, 5, 1, 3};
const FieldDimensions FD_ADULTSIZE{14, 8.5, 2.1, 2.6, 1.5, 3, 5.8, 1, 4};
const FieldDimensions FD_ROBOLEAGUE{22, 14, 3.6, 2.6, 2, 2.25, 6.9, 0.75, 3.9};

// 2026RCAP Large：22×14 米（含线宽），草坪 26×18 米。
// 球门区 E=纵深 1 米、F=横向 5 米；罚球区 G=纵深 3.5 米、H=横向 7 米。
const FieldDimensions FD_RCAP_LARGE{22, 14, 2.5, 2.6, 2, 3.5, 7, 1, 5, 0.12, 1.5, 1.8, 1, 0.15, 2};

// 临时演示：外缘长宽精确取15.7×10米，其余几何尺寸按RCAP的5/7等比缩放。
// 22×5/7=15.7142857米，与实测长度相差约1.43厘米，仅外边界长度取实测值。
// 假设球门、禁区、中圈及线宽也同比缩小；现场若未缩小，应单独校准这些值。
const FieldDimensions FD_DEMO_15_7X10{15.7, 10, 1.785714285714286, 1.857142857142857, 1.428571428571429, 2.5, 5, 0.7142857142857143, 3.571428571428571, 0.08571428571428572, 1.071428571428571, 1.285714285714286, 0.7142857142857143, 0.1071428571428571, 1.428571428571429};
