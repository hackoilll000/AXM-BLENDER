#ifndef AXM_PNG_WRITER_HPP
#define AXM_PNG_WRITER_HPP

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>
#include <algorithm>

namespace axm {

namespace png_detail {

inline uint32_t crc32_update(uint32_t crc, const uint8_t* data, size_t len) {
    static uint32_t table[256];
    static bool initialized = false;
    if (!initialized) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
            table[i] = c;
        }
        initialized = true;
    }
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
    }
    return ~crc;
}

inline uint32_t adler32_compute(const uint8_t* data, size_t len) {
    uint32_t a = 1, b = 0;
    const uint32_t MOD = 65521u;
    size_t i = 0;
    while (i < len) {
        size_t block = std::min(len - i, static_cast<size_t>(5552));
        for (size_t j = 0; j < block; ++j) {
            a += data[i + j];
            b += a;
        }
        a %= MOD;
        b %= MOD;
        i += block;
    }
    return (b << 16) | a;
}

inline void write_be32(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(v & 0xFF));
}

inline void write_chunk(std::vector<uint8_t>& out, const char type[4], const uint8_t* data, size_t len) {
    write_be32(out, static_cast<uint32_t>(len));
    size_t type_pos = out.size();
    out.push_back(static_cast<uint8_t>(type[0]));
    out.push_back(static_cast<uint8_t>(type[1]));
    out.push_back(static_cast<uint8_t>(type[2]));
    out.push_back(static_cast<uint8_t>(type[3]));
    if (len > 0) {
        out.insert(out.end(), data, data + len);
    }
    uint32_t crc = crc32_update(0, out.data() + type_pos, 4 + len);
    write_be32(out, crc);
}

// Lightweight LSB-first bitstream writer for RFC 1951 fixed Huffman deflate
struct BitWriter {
    std::vector<uint8_t> buf;
    uint32_t bits = 0;
    int bit_count = 0;

    void put_bits(uint32_t code, int nbits) {
        bits |= (code << bit_count);
        bit_count += nbits;
        while (bit_count >= 8) {
            buf.push_back(static_cast<uint8_t>(bits & 0xFFu));
            bits >>= 8;
            bit_count -= 8;
        }
    }
    void put_huff(uint32_t code_msb, int nbits) {
        uint32_t rev = 0;
        for (int i = 0; i < nbits; ++i) {
            rev = (rev << 1) | ((code_msb >> i) & 1u);
        }
        put_bits(rev, nbits);
    }
    void flush() {
        if (bit_count > 0) {
            buf.push_back(static_cast<uint8_t>(bits & 0xFFu));
            bits = 0;
            bit_count = 0;
        }
    }
};

inline void emit_lit(BitWriter& bw, uint32_t sym) {
    if (sym <= 143) {
        bw.put_huff(0x30u + sym, 8);
    } else if (sym <= 255) {
        bw.put_huff(0x190u + (sym - 144u), 9);
    } else if (sym <= 279) {
        bw.put_huff(sym - 256u, 7);
    } else {
        bw.put_huff(0xC0u + (sym - 280u), 8);
    }
}

inline void emit_match(BitWriter& bw, int len, int dist) {
    static const int len_base[29] = {
        3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258
    };
    static const int len_extra[29] = {
        0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0
    };
    static const int dist_base[30] = {
        1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,
        1025,1537,2049,3073,4097,6145,8193,12289,16385,24577
    };
    static const int dist_extra[30] = {
        0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13
    };

    int lidx = 28;
    for (int i = 0; i < 28; ++i) {
        if (len < len_base[i + 1]) { lidx = i; break; }
    }
    emit_lit(bw, static_cast<uint32_t>(257 + lidx));
    if (len_extra[lidx] > 0) bw.put_bits(static_cast<uint32_t>(len - len_base[lidx]), len_extra[lidx]);

    int didx = 29;
    for (int i = 0; i < 29; ++i) {
        if (dist < dist_base[i + 1]) { didx = i; break; }
    }
    bw.put_huff(static_cast<uint32_t>(didx), 5);
    if (dist_extra[didx] > 0) bw.put_bits(static_cast<uint32_t>(dist - dist_base[didx]), dist_extra[didx]);
}

inline std::vector<uint8_t> zlib_compress_fixed(const uint8_t* data, size_t len) {
    BitWriter bw;
    // zlib header: CMF=0x78 (deflate, 32K window), FLG=0x01 (check bits)
    bw.buf.push_back(0x78);
    bw.buf.push_back(0x01);

    // Single final deflate block, BTYPE=01 (fixed Huffman)
    bw.put_bits(1u, 1);
    bw.put_bits(1u, 2);

    const size_t HASH_BITS = 15;
    const size_t HASH_SIZE = 1u << HASH_BITS;
    std::vector<int> head(HASH_SIZE, -1);

    auto hash3 = [&](size_t pos) -> size_t {
        uint32_t h = (static_cast<uint32_t>(data[pos]) << 16) ^
                     (static_cast<uint32_t>(data[pos + 1]) << 8) ^
                     static_cast<uint32_t>(data[pos + 2]);
        return ((h * 2654435761u) >> (32 - HASH_BITS)) & (HASH_SIZE - 1);
    };

    size_t i = 0;
    while (i < len) {
        int best_len = 0;
        int best_dist = 0;
        if (i + 3 <= len) {
            size_t h = hash3(i);
            int prev = head[h];
            head[h] = static_cast<int>(i);
            if (prev >= 0 && (i - static_cast<size_t>(prev)) <= 32768u) {
                size_t max_l = std::min(static_cast<size_t>(258), len - i);
                size_t l = 0;
                while (l < max_l && data[static_cast<size_t>(prev) + l] == data[i + l]) ++l;
                if (l >= 3) {
                    best_len = static_cast<int>(l);
                    best_dist = static_cast<int>(i - static_cast<size_t>(prev));
                }
            }
        }
        if (best_len >= 3) {
            emit_match(bw, best_len, best_dist);
            size_t next_i = i + static_cast<size_t>(best_len);
            for (size_t k = i + 1; k < next_i && k + 3 <= len; ++k) {
                head[hash3(k)] = static_cast<int>(k);
            }
            i = next_i;
        } else {
            emit_lit(bw, data[i]);
            ++i;
        }
    }
    emit_lit(bw, 256u); // end-of-block
    bw.flush();

    uint32_t adler = adler32_compute(data, len);
    write_be32(bw.buf, adler);
    return bw.buf;
}

} // namespace png_detail

// Writes a valid, compressed RGB8 or RGBA8 PNG file to disk.
// Zero external dependencies; readable by every PNG decoder (browsers, PIL, ffmpeg, etc.).
inline bool write_png(const std::string& path, int width, int height, int channels, const uint8_t* pixels) {
    if (width <= 0 || height <= 0 || (channels != 3 && channels != 4) || !pixels) return false;

    const size_t stride = static_cast<size_t>(width) * static_cast<size_t>(channels);
    std::vector<uint8_t> raw;
    raw.reserve(static_cast<size_t>(height) * (1 + stride));

    // Apply PNG Sub filter (type 1) to dramatically boost compression on rendered images
    for (int y = 0; y < height; ++y) {
        const uint8_t* row = pixels + static_cast<size_t>(y) * stride;
        raw.push_back(1); // Sub filter
        for (size_t x = 0; x < stride; ++x) {
            uint8_t left = (x >= static_cast<size_t>(channels)) ? row[x - static_cast<size_t>(channels)] : 0;
            raw.push_back(static_cast<uint8_t>(row[x] - left));
        }
    }

    std::vector<uint8_t> zdata = png_detail::zlib_compress_fixed(raw.data(), raw.size());

    std::vector<uint8_t> png;
    png.reserve(64 + zdata.size());
    static const uint8_t sig[8] = {0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A};
    png.insert(png.end(), sig, sig + 8);

    std::vector<uint8_t> ihdr;
    png_detail::write_be32(ihdr, static_cast<uint32_t>(width));
    png_detail::write_be32(ihdr, static_cast<uint32_t>(height));
    ihdr.push_back(8); // bit depth
    ihdr.push_back(channels == 4 ? 6 : 2); // color type RGBA or RGB
    ihdr.push_back(0); // compression
    ihdr.push_back(0); // filter
    ihdr.push_back(0); // interlace
    png_detail::write_chunk(png, "IHDR", ihdr.data(), ihdr.size());
    png_detail::write_chunk(png, "IDAT", zdata.data(), zdata.size());
    png_detail::write_chunk(png, "IEND", nullptr, 0);

    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;
    size_t written = std::fwrite(png.data(), 1, png.size(), fp);
    std::fclose(fp);
    return written == png.size();
}

} // namespace axm

#endif
