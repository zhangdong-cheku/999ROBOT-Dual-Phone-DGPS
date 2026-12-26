// Text format of the exact SHA-256-verified ORBvoc.txt bundled with ORB-SLAM3.
// Read each row once without retaining text or constructing descriptor streams.
#pragma once
#include <array>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>

namespace orb999 {
constexpr int nodeCount = 1082073; // includes the implicit root
constexpr int wordCount = 971814;

template<class AddNode>
bool readVocabulary(const std::string &filename, AddNode add) {
    std::ifstream file(filename);
    std::string line;
    if (!std::getline(file, line) || line != "10 6  0 0") return false;
    int words = 0;
    std::array<unsigned char, 32> descriptor{};
    for (int id = 1; id < nodeCount; ++id) {
        if (!std::getline(file, line)) return false;
        const char *p = line.c_str();
        const char *end = p + line.size();
        auto field = [&](int &out) {
            while (p < end && *p == ' ') ++p;
            auto parsed = std::from_chars(p, end, out);
            p = parsed.ptr;
            return parsed.ec == std::errc() && p < end && *p == ' ';
        };
        int parent, leaf;
        if (!field(parent) || parent < 0 || parent >= id ||
            !field(leaf) || (leaf != 0 && leaf != 1)) return false;
        for (auto &byte : descriptor) {
            int value;
            if (!field(value) || value < 0 || value > 255) return false;
            byte = static_cast<unsigned char>(value);
        }
        char *next = nullptr;
        double weight = std::strtod(p, &next);
        if (next != end || !std::isfinite(weight) || weight < 0) return false;
        add(id, parent, leaf != 0, descriptor, weight);
        words += leaf;
    }
    return words == wordCount && file.peek() == std::char_traits<char>::eof() && !file.bad();
}
} // namespace orb999
