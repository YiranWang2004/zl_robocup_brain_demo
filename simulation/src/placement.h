#pragma once

#include "protocol.h"

namespace rcss {
enum class Field { Large, Middle };
enum class Side { Left, Right };

struct PlacementUpdate {
    std::optional<Beam> beam;
    bool waiting = false;
    bool reset = false;
};

// The only component that can inspect the world position. No coordinates
// from this class enter the localization or motion interfaces.
class Placement {
public:
    Placement(Player player, Field field, Side homeSide)
        : player(std::move(player)), field(field), homeLeft(homeSide == Side::Left) {}
    PlacementUpdate update(const Frame& f);
    bool onLeft() const { return left; }
private:
    Beam target() const;
    Player player;
    Field field;
    bool homeLeft, left = true, pending = false, wasPenalized = false;
    std::string phase;
    double sentAt = 0, lastTime = -1;
    Eigen::Vector3d previous = Eigen::Vector3d::Zero();
};
} // namespace rcss
