#pragma once
// Minimal S-expression parser for the rcssservermj protocol.
//
// Messages are UTF-8 text like:
//   (time (now 12.34))(GS (t 12.34)(pm PlayOn)(sl 0)(sr 0))
//   (GYR (n torso)(rt 0.1 0.2 0.3))(HJ (n Head_yaw)(ax 0.5)(vx 0.1))
//   (See (B (pol 2.5 10 -5))(P (team red)(id 1)(head (pol 3 4 5))))
//
// An SExpr is either an atom (a token) or a list of SExprs.
#include <string>
#include <vector>

namespace sim {

struct SExpr {
    bool is_atom = true;
    std::string atom;            // valid when is_atom
    std::vector<SExpr> items;    // valid when !is_atom

    bool isList() const { return !is_atom; }
    bool isAtom() const { return is_atom; }
    size_t size() const { return items.size(); }

    // Tag = first atom of a list, e.g. tag of "(GS ...)" is "GS".
    const std::string& tag() const;

    // Find a direct child list whose tag == name (e.g. within (GS ...) find (pm ...)).
    const SExpr* find(const std::string& name) const;

    // Numeric / string access of items[i] (atoms).
    double num(size_t i, double def = 0.0) const;
    std::string str(size_t i, const std::string& def = "") const;
};

// Parse a full message into its top-level expressions.
std::vector<SExpr> parse_sexpr(const std::string& text);

}  // namespace sim
