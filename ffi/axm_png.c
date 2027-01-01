#include "axm_png.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t crc32_table[256];
static int crc32_ready = 0;

static void crc32_init(void) {
    if (crc32_ready) return;
    for (uint32_t i = 0; i < 256; ++i) {
        uint32_t c = i;
        for (int k = 0; k < 8; ++k) {
            c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
        crc32_table[i] = c;
    }
    crc32_ready = 1;
}

static uint32_t crc32_calc(const uint8_t* data, size_t len) {
    crc32_init();
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc = crc32_table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
    }
    return ~crc;
}

static uint32_t adler32_calc(const uint8_t* data, size_t len) {
    uint32_t a = 1u, b = 0u;
    size_t i = 0;
    while (i < len) {
        size_t block = len - i;
        if (block > 5552u) block = 5552u;
        for (size_t j = 0; j < block; ++j) {
            a += data[i + j];
            b += a;
        }
        a %= 65521u;
        b %= 65521u;
        i += block;
    }
    return (b << 16) | a;
}

typedef struct {
    uint8_t* data;
    size_t size;
    size_t cap;
} byte_buf;

static int bb_reserve(byte_buf* b, size_t add) {
    if (b->size + add <= b->cap) return 1;
    size_t nc = b->cap ? b->cap * 2u : 1024u;
    while (nc < b->size + add) nc *= 2u;
    uint8_t* p = (uint8_t*)realloc(b->data, nc);
    if (!p) return 0;
    b->data = p;
    b->cap = nc;
    return 1;
}

static int bb_push(byte_buf* b, uint8_t v) {
    if (!bb_reserve(b, 1)) return 0;
    b->data[b->size++] = v;
    return 1;
}

static int bb_append(byte_buf* b, const uint8_t* src, size_t len) {
    if (!bb_reserve(b, len)) return 0;
    if (len > 0) memcpy(b->data + b->size, src, len);
    b->size += len;
    return 1;
}

static int bb_be32(byte_buf* b, uint32_t v) {
    uint8_t tmp[4] = {
        (uint8_t)((v >> 24) & 0xFFu),
        (uint8_t)((v >> 16) & 0xFFu),
        (uint8_t)((v >> 8) & 0xFFu),
        (uint8_t)(v & 0xFFu)
    };
    return bb_append(b, tmp, 4);
}

typedef struct {
    byte_buf buf;
    uint32_t bits;
    int count;
} bit_writer;

static void bw_put(bit_writer* bw, uint32_t code, int nbits) {
    bw->bits |= (code << bw->count);
    bw->count += nbits;
    while (bw->count >= 8) {
        bb_push(&bw->buf, (uint8_t)(bw->bits & 0xFFu));
        bw->bits >>= 8;
        bw->count -= 8;
    }
}

static void bw_huff(bit_writer* bw, uint32_t code_msb, int nbits) {
    uint32_t rev = 0;
    for (int i = 0; i < nbits; ++i) rev = (rev << 1) | ((code_msb >> i) & 1u);
    bw_put(bw, rev, nbits);
}

static void bw_emit_lit(bit_writer* bw, uint32_t sym) {
    if (sym <= 143u) bw_huff(bw, 0x30u + sym, 8);
    else if (sym <= 255u) bw_huff(bw, 0x190u + (sym - 144u), 9);
    else if (sym <= 279u) bw_huff(bw, sym - 256u, 7);
    else bw_huff(bw, 0xC0u + (sym - 280u), 8);
}

static void bw_emit_match(bit_writer* bw, int len, int dist) {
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
    bw_emit_lit(bw, (uint32_t)(257 + lidx));
    if (len_extra[lidx] > 0) bw_put(bw, (uint32_t)(len - len_base[lidx]), len_extra[lidx]);
    int didx = 29;
    for (int i = 0; i < 29; ++i) {
        if (dist < dist_base[i + 1]) { didx = i; break; }
    }
    bw_huff(bw, (uint32_t)didx, 5);
    if (dist_extra[didx] > 0) bw_put(bw, (uint32_t)(dist - dist_base[didx]), dist_extra[didx]);
}

static uint8_t* zlib_compress(const uint8_t* data, size_t len, size_t* out_len) {
    bit_writer bw;
    memset(&bw, 0, sizeof(bw));
    bb_push(&bw.buf, 0x78u);
    bb_push(&bw.buf, 0x01u);
    bw_put(&bw, 1u, 1); /* BFINAL */
    bw_put(&bw, 1u, 2); /* BTYPE=01 fixed Huffman */

    const size_t HBITS = 15u;
    const size_t HSIZE = 1u << HBITS;
    int* head = (int*)malloc(HSIZE * sizeof(int));
    if (!head) { free(bw.buf.data); return NULL; }
    for (size_t i = 0; i < HSIZE; ++i) head[i] = -1;

    size_t i = 0;
    while (i < len) {
        int best_len = 0, best_dist = 0;
        if (i + 3u <= len) {
            uint32_t h = ((uint32_t)data[i] << 16) ^ ((uint32_t)data[i + 1] << 8) ^ (uint32_t)data[i + 2];
            size_t slot = ((h * 2654435761u) >> (32u - HBITS)) & (HSIZE - 1u);
            int prev = head[slot];
            head[slot] = (int)i;
            if (prev >= 0 && (i - (size_t)prev) <= 32768u) {
                size_t max_l = len - i;
                if (max_l > 258u) max_l = 258u;
                size_t l = 0;
                while (l < max_l && data[(size_t)prev + l] == data[i + l]) ++l;
                if (l >= 3u) {
                    best_len = (int)l;
                    best_dist = (int)(i - (size_t)prev);
                }
            }
        }
        if (best_len >= 3) {
            bw_emit_match(&bw, best_len, best_dist);
            size_t next_i = i + (size_t)best_len;
            for (size_t k = i + 1u; k < next_i && k + 3u <= len; ++k) {
                uint32_t hk = ((uint32_t)data[k] << 16) ^ ((uint32_t)data[k + 1] << 8) ^ (uint32_t)data[k + 2];
                head[((hk * 2654435761u) >> (32u - HBITS)) & (HSIZE - 1u)] = (int)k;
            }
            i = next_i;
        } else {
            bw_emit_lit(&bw, data[i++]);
        }
    }
    bw_emit_lit(&bw, 256u);
    if (bw.count > 0) bb_push(&bw.buf, (uint8_t)(bw.bits & 0xFFu));
    bb_be32(&bw.buf, adler32_calc(data, len));
    free(head);
    *out_len = bw.buf.size;
    return bw.buf.data;
}

static void write_chunk(byte_buf* out, const char type[4], const uint8_t* data, size_t len) {
    bb_be32(out, (uint32_t)len);
    size_t pos = out->size;
    bb_append(out, (const uint8_t*)type, 4);
    if (len > 0) bb_append(out, data, len);
    bb_be32(out, crc32_calc(out->data + pos, 4u + len));
}

int axm_write_png(const char* path, int width, int height, int channels, const uint8_t* pixels) {
    if (!path || width <= 0 || height <= 0 || (channels != 3 && channels != 4) || !pixels) return 0;
    size_t stride = (size_t)width * (size_t)channels;
    size_t raw_len = (size_t)height * (1u + stride);
    uint8_t* raw = (uint8_t*)malloc(raw_len);
    if (!raw) return 0;

    for (int y = 0; y < height; ++y) {
        const uint8_t* row = pixels + (size_t)y * stride;
        uint8_t* dst = raw + (size_t)y * (1u + stride);
        dst[0] = 1u; /* Sub filter */
        for (size_t x = 0; x < stride; ++x) {
            uint8_t left = (x >= (size_t)channels) ? row[x - (size_t)channels] : 0u;
            dst[1u + x] = (uint8_t)(row[x] - left);
        }
    }

    size_t zlen = 0;
    uint8_t* zdata = zlib_compress(raw, raw_len, &zlen);
    free(raw);
    if (!zdata) return 0;

    byte_buf png;
    memset(&png, 0, sizeof(png));
    static const uint8_t sig[8] = { 0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A };
    bb_append(&png, sig, 8);

    uint8_t ihdr[13];
    ihdr[0] = (uint8_t)((width >> 24) & 0xFF);
    ihdr[1] = (uint8_t)((width >> 16) & 0xFF);
    ihdr[2] = (uint8_t)((width >> 8) & 0xFF);
    ihdr[3] = (uint8_t)(width & 0xFF);
    ihdr[4] = (uint8_t)((height >> 24) & 0xFF);
    ihdr[5] = (uint8_t)((height >> 16) & 0xFF);
    ihdr[6] = (uint8_t)((height >> 8) & 0xFF);
    ihdr[7] = (uint8_t)(height & 0xFF);
    ihdr[8] = 8u;
    ihdr[9] = (channels == 4) ? 6u : 2u;
    ihdr[10] = 0u;
    ihdr[11] = 0u;
    ihdr[12] = 0u;

    write_chunk(&png, "IHDR", ihdr, 13);
    write_chunk(&png, "IDAT", zdata, zlen);
    write_chunk(&png, "IEND", NULL, 0);
    free(zdata);

    FILE* fp = fopen(path, "wb");
    if (!fp) { free(png.data); return 0; }
    size_t written = fwrite(png.data, 1, png.size, fp);
    int ok = (fclose(fp) == 0 && written == png.size);
    free(png.data);
    return ok;
}
