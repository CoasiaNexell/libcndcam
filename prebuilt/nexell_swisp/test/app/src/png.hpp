#pragma once
// png.hpp - a small, dependency-free PNG writer (8-bit grey or RGB).
//
// Deflate with LZ77 (hash chains, 32 KiB window) and the fixed Huffman
// codes, per-row PNG filters chosen by the usual minimum-sum heuristic. Not
// the smallest files a full zlib makes, but a few times smaller than raw for
// pictures, and nothing to install. Output is deterministic.

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace conform::png {

namespace detail {

inline const std::array<uint32_t, 256>& crcTable() {
    static const std::array<uint32_t, 256> t = [] {
        std::array<uint32_t, 256> a{};
        for (uint32_t n = 0; n < 256; ++n) {
            uint32_t c = n;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            a[n] = c;
        }
        return a;
    }();
    return t;
}

inline uint32_t crc32(const uint8_t* p, size_t n, uint32_t crc = 0) {
    crc = ~crc;
    const auto& t = crcTable();
    for (size_t i = 0; i < n; ++i) crc = t[(crc ^ p[i]) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

inline uint32_t adler32(const uint8_t* p, size_t n) {
    uint32_t a = 1, b = 0;
    while (n > 0) {
        size_t k = n < 5552 ? n : 5552;
        n -= k;
        while (k--) { a += *p++; b += a; }
        a %= 65521;
        b %= 65521;
    }
    return (b << 16) | a;
}

class BitWriter {
public:
    std::vector<uint8_t> out;
    void bits(uint32_t v, int n) {   // LSB first, as deflate packs them.
        acc_ |= static_cast<uint64_t>(v) << fill_;
        fill_ += n;
        while (fill_ >= 8) { out.push_back(static_cast<uint8_t>(acc_)); acc_ >>= 8; fill_ -= 8; }
    }
    void huff(uint32_t code, int n) {   // Huffman codes go MSB first.
        uint32_t r = 0;
        for (int i = 0; i < n; ++i) r |= ((code >> i) & 1u) << (n - 1 - i);
        bits(r, n);
    }
    void flush() { if (fill_ > 0) { out.push_back(static_cast<uint8_t>(acc_)); acc_ = 0; fill_ = 0; } }
private:
    uint64_t acc_ = 0;
    int fill_ = 0;
};

inline void literal(BitWriter& w, int v) {
    if (v < 144) w.huff(0x30 + v, 8);
    else if (v < 256) w.huff(0x190 + (v - 144), 9);
    else if (v < 280) w.huff(v - 256, 7);
    else w.huff(0xC0 + (v - 280), 8);
}

inline void match(BitWriter& w, int len, int dist) {
    static const int lbase[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
                                  35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    static const int lextra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
                                   3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    static const int dbase[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129,
                                  193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097,
                                  6145, 8193, 12289, 16385, 24577};
    static const int dextra[30] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6,
                                   6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
    int li = 28;
    while (lbase[li] > len) --li;
    literal(w, 257 + li);
    if (lextra[li]) w.bits(static_cast<uint32_t>(len - lbase[li]), lextra[li]);
    int di = 29;
    while (dbase[di] > dist) --di;
    w.huff(static_cast<uint32_t>(di), 5);
    if (dextra[di]) w.bits(static_cast<uint32_t>(dist - dbase[di]), dextra[di]);
}

// One fixed-Huffman block over all of `in`, in a zlib wrapper.
inline std::vector<uint8_t> zlibCompress(const std::vector<uint8_t>& in) {
    constexpr int kWindow = 32768, kMaxLen = 258, kMinLen = 3, kChain = 48;
    constexpr int kHashBits = 15, kHashSize = 1 << kHashBits;
    BitWriter w;
    w.out.push_back(0x78);
    w.out.push_back(0x01);
    w.bits(1, 1);   // BFINAL
    w.bits(1, 2);   // BTYPE = fixed Huffman
    const size_t n = in.size();
    std::vector<int32_t> head(kHashSize, -1);
    std::vector<int32_t> prev(kWindow, -1);
    auto hash = [&](size_t i) {
        return ((static_cast<uint32_t>(in[i]) << 10) ^ (static_cast<uint32_t>(in[i + 1]) << 5) ^ in[i + 2]) &
               (kHashSize - 1);
    };
    auto insert = [&](size_t i) {
        if (i + 2 >= n) return;
        const uint32_t h = hash(i);
        prev[i & (kWindow - 1)] = head[h];
        head[h] = static_cast<int32_t>(i);
    };
    size_t i = 0;
    while (i < n) {
        int best_len = 0, best_dist = 0;
        if (i + kMinLen <= n) {
            int32_t cand = head[hash(i)];
            const size_t max_len = std::min<size_t>(kMaxLen, n - i);
            for (int chain = 0; cand >= 0 && chain < kChain; ++chain) {
                const size_t dist = i - static_cast<size_t>(cand);
                if (dist == 0 || dist > kWindow) break;
                const uint8_t* a = &in[cand];
                const uint8_t* b = &in[i];
                if (a[best_len] == b[best_len]) {
                    size_t l = 0;
                    while (l < max_len && a[l] == b[l]) ++l;
                    if (static_cast<int>(l) > best_len) {
                        best_len = static_cast<int>(l);
                        best_dist = static_cast<int>(dist);
                        if (l == max_len) break;
                    }
                }
                const int32_t next = prev[cand & (kWindow - 1)];
                if (next >= cand) break;
                cand = next;
            }
        }
        if (best_len >= kMinLen) {
            match(w, best_len, best_dist);
            for (int k = 0; k < best_len; ++k) insert(i + k);
            i += best_len;
        } else {
            literal(w, in[i]);
            insert(i);
            ++i;
        }
    }
    literal(w, 256);   // End of block.
    w.flush();
    const uint32_t ad = adler32(in.data(), in.size());
    for (int s = 24; s >= 0; s -= 8) w.out.push_back(static_cast<uint8_t>(ad >> s));
    return std::move(w.out);
}

inline void put32(std::vector<uint8_t>& v, uint32_t x) {
    for (int s = 24; s >= 0; s -= 8) v.push_back(static_cast<uint8_t>(x >> s));
}

inline void chunk(std::vector<uint8_t>& file, const char* type, const std::vector<uint8_t>& data) {
    put32(file, static_cast<uint32_t>(data.size()));
    const size_t start = file.size();
    file.insert(file.end(), type, type + 4);
    file.insert(file.end(), data.begin(), data.end());
    put32(file, crc32(&file[start], file.size() - start));
}

inline int paeth(int a, int b, int c) {
    const int p = a + b - c, pa = std::abs(p - a), pb = std::abs(p - b), pc = std::abs(p - c);
    return (pa <= pb && pa <= pc) ? a : (pb <= pc ? b : c);
}

} // namespace detail

// `pixels`: height rows of width * channels bytes (channels 1 = grey, 3 = RGB).
inline std::vector<uint8_t> encode(const uint8_t* pixels, int width, int height, int channels) {
    using namespace detail;
    const size_t row = static_cast<size_t>(width) * channels;
    std::vector<uint8_t> raw;
    raw.reserve((row + 1) * height);
    std::vector<uint8_t> cand[5];
    for (auto& c : cand) c.resize(row);
    const std::vector<uint8_t> zero(row, 0);
    for (int y = 0; y < height; ++y) {
        const uint8_t* cur = pixels + y * row;
        const uint8_t* up = y > 0 ? pixels + (y - 1) * row : zero.data();
        for (size_t x = 0; x < row; ++x) {
            const int a = x >= static_cast<size_t>(channels) ? cur[x - channels] : 0;
            const int b = up[x];
            const int c = x >= static_cast<size_t>(channels) ? up[x - channels] : 0;
            cand[0][x] = cur[x];
            cand[1][x] = static_cast<uint8_t>(cur[x] - a);
            cand[2][x] = static_cast<uint8_t>(cur[x] - b);
            cand[3][x] = static_cast<uint8_t>(cur[x] - ((a + b) >> 1));
            cand[4][x] = static_cast<uint8_t>(cur[x] - paeth(a, b, c));
        }
        int best = 0;
        uint64_t best_sum = UINT64_MAX;
        for (int f = 0; f < 5; ++f) {
            uint64_t sum = 0;
            for (uint8_t v : cand[f]) sum += static_cast<uint64_t>(std::abs(static_cast<int8_t>(v)));
            if (sum < best_sum) { best_sum = sum; best = f; }
        }
        raw.push_back(static_cast<uint8_t>(best));
        raw.insert(raw.end(), cand[best].begin(), cand[best].end());
    }
    std::vector<uint8_t> file = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
    std::vector<uint8_t> ihdr;
    put32(ihdr, static_cast<uint32_t>(width));
    put32(ihdr, static_cast<uint32_t>(height));
    ihdr.push_back(8);                                   // bit depth
    ihdr.push_back(channels == 3 ? 2 : 0);               // colour type: RGB or grey
    ihdr.push_back(0);
    ihdr.push_back(0);
    ihdr.push_back(0);
    chunk(file, "IHDR", ihdr);
    chunk(file, "IDAT", zlibCompress(raw));
    chunk(file, "IEND", {});
    return file;
}

inline bool write(const std::string& path, const uint8_t* pixels, int width, int height, int channels) {
    const std::vector<uint8_t> data = encode(pixels, width, height, channels);
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const bool ok = std::fwrite(data.data(), 1, data.size(), f) == data.size();
    return std::fclose(f) == 0 && ok;
}

} // namespace conform::png
