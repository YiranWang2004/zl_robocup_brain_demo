#include "sim/sexpr.h"

#include <cstdlib>

namespace sim {

namespace {
const std::string kEmpty;
}

const std::string& SExpr::tag() const {
    if (is_atom) return atom;
    if (!items.empty() && items[0].is_atom) return items[0].atom;
    return kEmpty;
}

const SExpr* SExpr::find(const std::string& name) const {
    if (is_atom) return nullptr;
    for (const auto& child : items) {
        if (child.isList() && child.tag() == name) return &child;
    }
    return nullptr;
}

double SExpr::num(size_t i, double def) const {
    if (i >= items.size() || !items[i].is_atom) return def;
    try {
        return std::stod(items[i].atom);
    } catch (...) {
        return def;
    }
}

std::string SExpr::str(size_t i, const std::string& def) const {
    if (i >= items.size() || !items[i].is_atom) return def;
    return items[i].atom;
}

std::vector<SExpr> parse_sexpr(const std::string& text) {
    std::vector<SExpr> roots;
    std::vector<SExpr*> stack;  // open lists
    std::string token;

    auto flush_token = [&]() {
        if (token.empty()) return;
        SExpr atom;
        atom.is_atom = true;
        atom.atom = token;
        token.clear();
        if (stack.empty()) {
            roots.push_back(std::move(atom));
        } else {
            stack.back()->items.push_back(std::move(atom));
        }
    };

    for (char c : text) {
        if (c == '(') {
            flush_token();
            SExpr list;
            list.is_atom = false;
            SExpr* ptr = nullptr;
            if (stack.empty()) {
                roots.push_back(std::move(list));
                ptr = &roots.back();
            } else {
                stack.back()->items.push_back(std::move(list));
                ptr = &stack.back()->items.back();
            }
            stack.push_back(ptr);
        } else if (c == ')') {
            flush_token();
            if (!stack.empty()) stack.pop_back();
        } else if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
            flush_token();
        } else {
            token.push_back(c);
        }
    }
    flush_token();
    return roots;
}

}  // namespace sim
