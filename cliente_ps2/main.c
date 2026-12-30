#include <tamtypes.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <iopheap.h>
#include <iopcontrol.h>
#include <sbv_patches.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include <errno.h>
#include <sys/time.h>
#include <libpad.h>
#include <audsrv.h>
#include <netman.h>
#include <ps2ip.h>
#include <gsKit.h>
#include <dmaKit.h>

extern unsigned char ps2dev9_irx[];
extern unsigned int size_ps2dev9_irx;
extern unsigned char netman_irx[];
extern unsigned int size_netman_irx;
extern unsigned char smap_irx[];
extern unsigned int size_smap_irx;
extern unsigned char audsrv_irx[];
extern unsigned int size_audsrv_irx;

// PCPS2STREAM BY DASHJEEP - Fase 8.6 (100% DHCP + IP no Menu)
// - Base estavel 7.4 (FastJpeg software + select() + Audio 12kHz Mono)
// - Zero IP fixo no .elf: depende totalmente do DHCP do roteador
// - Polling DHCP nao-bloqueante direto no Menu (mostra IP do PS2 ao vivo)
// - Descobre o IP do PC via PS2J (funciona com server.py em 0.0.0.0 ou IP fixo do PS2)
// - Broadcast reduzido (1 pacote/seg na sub-rede) e timeout de 6s para nao poluir Wi-Fi
// - dmaKit_wait redundante removido de draw_texture/present_ui_buffer
#define MAX_W             640
#define MAX_H             480

#define CHUNK_SIZE        1400
#define MAX_CHUNKS        250
#define MAX_JPEG_BYTES    (MAX_CHUNKS * CHUNK_SIZE)

#define VIDEO_PORT        5555
#define CTRL_PORT         5556
#define AUDIO_PORT        5557

#define MAGIC_VIDEO_JPG   0x5053324A // "PS2J"
#define MAGIC_CTRL        0x50533243 // "PS2C"
#define MAGIC_AUDIO_PCM   0x50533241 // "PS2A"
#define VIDEO_HDR_SIZE    12
#define AUDIO_HDR_SIZE    8

#define AUDIO_FREQ        12000
#define AUDIO_CHANNELS    1
#define AUDIO_BUF_MAX     1400
#define MAX_AUD_SLOTS     12
#define MIN_AUD_PREBUF    4
#define MAX_AUD_QUEUED    7200

#define VMODE_480I        0
#define VMODE_480P        1
#define VMODE_576P        2

#define ASP_STRETCH       0
#define ASP_BARS          1
#define ASP_CROP43        2

#define NUM_PROFILES      8
#define NUM_TV_SIZES      5

#ifdef MSG_DONTWAIT
#define RECV_FLAGS        MSG_DONTWAIT
#else
#define RECV_FLAGS        0
#endif

#define RGB16(r, g, b) ((u16)(0x8000U | ((((u32)(b) & 0xF8U) << 7)) | ((((u32)(g) & 0xF8U) << 2)) | (((u32)(r) >> 3))))

typedef struct __attribute__((packed)) {
    u32 magic;
    u16 frame_id;
    u8  pkt_idx;
    u8  total_pkts;
    u16 payload_len;
    u16 flags;
    u8  payload[CHUNK_SIZE];
} VideoPacket;

typedef struct __attribute__((packed)) {
    u32 magic;
    u16 buttons;
    u8  ljoy_h;
    u8  ljoy_v;
    u8  rjoy_h;
    u8  rjoy_v;
    u16 ps2_fps_x10;
    u16 dec_ms;
    u8  video_mode;
    u8  reserved; // bit7=1 | bit6=pc720p | bit5=audio | bit4=in_menu | bit3=livre | bits0-2=perfil
} CtrlPacket;

typedef struct {
    u8  data[AUDIO_BUF_MAX];
    u16 len;
    u16 seq;
} AudSlot;

// =========================================================================
// Fonte bitmap 8x8 ASCII (32..126) para renderizar menu direto no gsKit
// =========================================================================
static const u8 FONT8X8[95][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // 32 ' '
    {0x18,0x3C,0x3C,0x18,0x18,0x00,0x18,0x00}, // 33 '!'
    {0x36,0x36,0x14,0x00,0x00,0x00,0x00,0x00}, // 34 '"'
    {0x36,0x36,0x7F,0x36,0x7F,0x36,0x36,0x00}, // 35 '#'
    {0x0C,0x3E,0x03,0x1E,0x30,0x1F,0x0C,0x00}, // 36 '$'
    {0x00,0x63,0x33,0x18,0x0C,0x66,0x63,0x00}, // 37 '%'
    {0x1C,0x36,0x1C,0x6E,0x3B,0x33,0x6E,0x00}, // 38 '&'
    {0x06,0x06,0x03,0x00,0x00,0x00,0x00,0x00}, // 39 '''
    {0x18,0x0C,0x06,0x06,0x06,0x0C,0x18,0x00}, // 40 '('
    {0x06,0x0C,0x18,0x18,0x18,0x0C,0x06,0x00}, // 41 ')'
    {0x00,0x66,0x3C,0xFF,0x3C,0x66,0x00,0x00}, // 42 '*'
    {0x00,0x0C,0x0C,0x3F,0x0C,0x0C,0x00,0x00}, // 43 '+'
    {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C,0x06}, // 44 ','
    {0x00,0x00,0x00,0x3F,0x00,0x00,0x00,0x00}, // 45 '-'
    {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C,0x00}, // 46 '.'
    {0x60,0x30,0x18,0x0C,0x06,0x03,0x01,0x00}, // 47 '/'
    {0x3E,0x63,0x73,0x7B,0x6F,0x67,0x3E,0x00}, // 48 '0'
    {0x0C,0x0E,0x0C,0x0C,0x0C,0x0C,0x3F,0x00}, // 49 '1'
    {0x1E,0x33,0x30,0x1C,0x06,0x33,0x3F,0x00}, // 50 '2'
    {0x1E,0x33,0x30,0x1C,0x30,0x33,0x1E,0x00}, // 51 '3'
    {0x38,0x3C,0x36,0x33,0x7F,0x30,0x78,0x00}, // 52 '4'
    {0x3F,0x03,0x1F,0x30,0x30,0x33,0x1E,0x00}, // 53 '5'
    {0x1C,0x06,0x03,0x1F,0x33,0x33,0x1E,0x00}, // 54 '6'
    {0x3F,0x33,0x30,0x18,0x0C,0x0C,0x0C,0x00}, // 55 '7'
    {0x1E,0x33,0x33,0x1E,0x33,0x33,0x1E,0x00}, // 56 '8'
    {0x1E,0x33,0x33,0x3E,0x30,0x18,0x0E,0x00}, // 57 '9'
    {0x00,0x0C,0x0C,0x00,0x00,0x0C,0x0C,0x00}, // 58 ':'
    {0x00,0x0C,0x0C,0x00,0x00,0x0C,0x0C,0x06}, // 59 ';'
    {0x18,0x0C,0x06,0x03,0x06,0x0C,0x18,0x00}, // 60 '<'
    {0x00,0x00,0x3F,0x00,0x00,0x3F,0x00,0x00}, // 61 '='
    {0x06,0x0C,0x18,0x30,0x18,0x0C,0x06,0x00}, // 62 '>'
    {0x1E,0x33,0x30,0x18,0x0C,0x00,0x0C,0x00}, // 63 '?'
    {0x3E,0x63,0x7B,0x7B,0x7B,0x03,0x1E,0x00}, // 64 '@'
    {0x0C,0x1E,0x33,0x33,0x3F,0x33,0x33,0x00}, // 65 'A'
    {0x3F,0x66,0x66,0x3E,0x66,0x66,0x3F,0x00}, // 66 'B'
    {0x3C,0x66,0x03,0x03,0x03,0x66,0x3C,0x00}, // 67 'C'
    {0x1F,0x36,0x66,0x66,0x66,0x36,0x1F,0x00}, // 68 'D'
    {0x7F,0x46,0x16,0x1E,0x16,0x46,0x7F,0x00}, // 69 'E'
    {0x7F,0x46,0x16,0x1E,0x16,0x06,0x0F,0x00}, // 70 'F'
    {0x3C,0x66,0x03,0x03,0x73,0x66,0x7C,0x00}, // 71 'G'
    {0x33,0x33,0x33,0x3F,0x33,0x33,0x33,0x00}, // 72 'H'
    {0x1E,0x0C,0x0C,0x0C,0x0C,0x0C,0x1E,0x00}, // 73 'I'
    {0x78,0x30,0x30,0x30,0x33,0x33,0x1E,0x00}, // 74 'J'
    {0x67,0x66,0x36,0x1E,0x36,0x66,0x67,0x00}, // 75 'K'
    {0x0F,0x06,0x06,0x06,0x46,0x66,0x7F,0x00}, // 76 'L'
    {0x63,0x77,0x7F,0x7F,0x6B,0x63,0x63,0x00}, // 77 'M'
    {0x63,0x67,0x6F,0x7B,0x73,0x63,0x63,0x00}, // 78 'N'
    {0x1C,0x36,0x63,0x63,0x63,0x36,0x1C,0x00}, // 79 'O'
    {0x3F,0x66,0x66,0x3E,0x06,0x06,0x0F,0x00}, // 80 'P'
    {0x1E,0x33,0x33,0x33,0x3B,0x1E,0x38,0x00}, // 81 'Q'
    {0x3F,0x66,0x66,0x3E,0x36,0x66,0x67,0x00}, // 82 'R'
    {0x1E,0x33,0x07,0x0E,0x38,0x33,0x1E,0x00}, // 83 'S'
    {0x3F,0x2D,0x0C,0x0C,0x0C,0x0C,0x1E,0x00}, // 84 'T'
    {0x33,0x33,0x33,0x33,0x33,0x33,0x3F,0x00}, // 85 'U'
    {0x33,0x33,0x33,0x33,0x33,0x1E,0x0C,0x00}, // 86 'V'
    {0x63,0x63,0x63,0x6B,0x7F,0x77,0x63,0x00}, // 87 'W'
    {0x63,0x63,0x36,0x1C,0x1C,0x36,0x63,0x00}, // 88 'X'
    {0x33,0x33,0x33,0x1E,0x0C,0x0C,0x1E,0x00}, // 89 'Y'
    {0x7F,0x63,0x31,0x18,0x4C,0x66,0x7F,0x00}, // 90 'Z'
    {0x1E,0x06,0x06,0x06,0x06,0x06,0x1E,0x00}, // 91 '['
    {0x03,0x06,0x0C,0x18,0x30,0x60,0x40,0x00}, // 92 '\'
    {0x1E,0x18,0x18,0x18,0x18,0x18,0x1E,0x00}, // 93 ']'
    {0x08,0x1C,0x36,0x63,0x00,0x00,0x00,0x00}, // 94 '^'
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF}, // 95 '_'
    {0x0C,0x0C,0x18,0x00,0x00,0x00,0x00,0x00}, // 96 '`'
    {0x00,0x00,0x1E,0x30,0x3E,0x33,0x6E,0x00}, // 97 'a'
    {0x07,0x06,0x06,0x3E,0x66,0x66,0x3B,0x00}, // 98 'b'
    {0x00,0x00,0x1E,0x33,0x03,0x33,0x1E,0x00}, // 99 'c'
    {0x38,0x30,0x30,0x3E,0x33,0x33,0x6E,0x00}, // 100 'd'
    {0x00,0x00,0x1E,0x33,0x3F,0x03,0x1E,0x00}, // 101 'e'
    {0x1C,0x36,0x06,0x0F,0x06,0x06,0x0F,0x00}, // 102 'f'
    {0x00,0x00,0x6E,0x33,0x33,0x3E,0x30,0x1F}, // 103 'g'
    {0x07,0x06,0x36,0x6E,0x66,0x66,0x67,0x00}, // 104 'h'
    {0x0C,0x00,0x0E,0x0C,0x0C,0x0C,0x1E,0x00}, // 105 'i'
    {0x30,0x00,0x30,0x30,0x30,0x33,0x33,0x1E}, // 106 'j'
    {0x07,0x06,0x66,0x36,0x1E,0x36,0x67,0x00}, // 107 'k'
    {0x0E,0x0C,0x0C,0x0C,0x0C,0x0C,0x1E,0x00}, // 108 'l'
    {0x00,0x00,0x33,0x7F,0x7F,0x6B,0x63,0x00}, // 109 'm'
    {0x00,0x00,0x1F,0x33,0x33,0x33,0x33,0x00}, // 110 'n'
    {0x00,0x00,0x1E,0x33,0x33,0x33,0x1E,0x00}, // 111 'o'
    {0x00,0x00,0x3B,0x66,0x66,0x3E,0x06,0x0F}, // 112 'p'
    {0x00,0x00,0x6E,0x33,0x33,0x3E,0x30,0x78}, // 113 'q'
    {0x00,0x00,0x3B,0x6E,0x66,0x06,0x0F,0x00}, // 114 'r'
    {0x00,0x00,0x3E,0x03,0x1E,0x30,0x1F,0x00}, // 115 's'
    {0x08,0x0C,0x3E,0x0C,0x0C,0x2C,0x18,0x00}, // 116 't'
    {0x00,0x00,0x33,0x33,0x33,0x33,0x6E,0x00}, // 117 'u'
    {0x00,0x00,0x33,0x33,0x33,0x1E,0x0C,0x00}, // 118 'v'
    {0x00,0x00,0x63,0x6B,0x7F,0x7F,0x36,0x00}, // 119 'w'
    {0x00,0x00,0x63,0x36,0x1C,0x36,0x63,0x00}, // 120 'x'
    {0x00,0x00,0x33,0x33,0x33,0x3E,0x30,0x1F}, // 121 'y'
    {0x00,0x00,0x3F,0x19,0x0C,0x26,0x3F,0x00}, // 122 'z'
    {0x38,0x0C,0x0C,0x07,0x0C,0x0C,0x38,0x00}, // 123 '{'
    {0x18,0x18,0x18,0x00,0x18,0x18,0x18,0x00}, // 124 '|'
    {0x07,0x0C,0x0C,0x38,0x0C,0x0C,0x07,0x00}, // 125 '}'
    {0x6E,0x3B,0x00,0x00,0x00,0x00,0x00,0x00}  // 126 '~'
};

// =========================================================================
// Decodificador JPEG inteiro ultra-rapido -> PS2 GS_PSM_CT16 (ABGR1555)
// =========================================================================
typedef struct {
    u8  huffbits[2][2][16];
    u16 huffcode[2][2][256];
    u8  huffdata[2][2][256];
    u16 huffcnt[2][2];
    u8  fast_sym[2][2][256];
    u8  fast_len[2][2][256];
    u8  qttbl[4][64];
    u16 width;
    u16 height;
    u8  ncomp;
    u8  msx;
    u8  msy;
    u8  qtid[3];
    u8  dcid[3];
    u8  acid[3];
    u16 rst_interval;
    const u8 *scan_ptr;
    const u8 *scan_end;
    u32 bitbuf;
    int bitcnt;
} FastJpeg;

static const u8 ZIG[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63
};

static FastJpeg g_jpg;
static s32 g_idct_work[64] __attribute__((aligned(64)));
static u8  g_mcu_y[4][64]  __attribute__((aligned(64)));
static u8  g_mcu_cb[64]    __attribute__((aligned(64)));
static u8  g_mcu_cr[64]    __attribute__((aligned(64)));

static inline u8 clamp_u8(s32 v) {
    if ((u32)v <= 255U) return (u8)v;
    return (v < 0) ? 0 : 255;
}

static void build_huff_table(FastJpeg *jd, int num, int cls) {
    u16 code = 0;
    int idx = 0;
    memset(jd->fast_len[num][cls], 0, 256);

    for (int len = 1; len <= 16; len++) {
        int cnt = jd->huffbits[num][cls][len - 1];
        for (int i = 0; i < cnt; i++) {
            if (idx >= 256) break;
            jd->huffcode[num][cls][idx] = code;
            u8 sym = jd->huffdata[num][cls][idx];
            if (len <= 8) {
                int shift = 8 - len;
                u32 base = (u32)code << shift;
                u32 span = 1U << shift;
                for (u32 k = 0; k < span; k++) {
                    if (base + k < 256U) {
                        jd->fast_sym[num][cls][base + k] = sym;
                        jd->fast_len[num][cls][base + k] = (u8)len;
                    }
                }
            }
            code++;
            idx++;
        }
        code <<= 1;
    }
    jd->huffcnt[num][cls] = (u16)idx;
}

static int fjpg_prepare(FastJpeg *jd, const u8 *data, u32 size) {
    if (!data || size < 16 || data[0] != 0xFF || data[1] != 0xD8) {
        return 0;
    }
    memset(jd, 0, sizeof(FastJpeg));
    const u8 *p = data + 2;
    const u8 *end = data + size;
    int got_sof = 0;

    while (p + 2 <= end) {
        while (p < end && *p == 0xFF) p++;
        if (p >= end) return 0;
        u8 marker = *p++;

        if (marker == 0xD9 || marker == 0x00) return 0;
        if (marker >= 0xD0 && marker <= 0xD7) continue;

        if (p + 2 > end) return 0;
        u16 seg_len = ((u16)p[0] << 8) | p[1];
        if (seg_len < 2 || p + seg_len > end) return 0;
        const u8 *seg = p + 2;
        u32 body = (u32)seg_len - 2U;
        p += seg_len;

        if (marker == 0xDB) {
            u32 off = 0;
            while (off < body) {
                u8 info = seg[off++];
                u8 prec = info >> 4;
                u8 tq = info & 0x0F;
                if (prec != 0 || tq >= 4 || off + 64U > body) return 0;
                for (int i = 0; i < 64; i++) {
                    jd->qttbl[tq][ZIG[i]] = seg[off + (u32)i];
                }
                off += 64U;
            }
        } else if (marker == 0xC4) {
            u32 off = 0;
            while (off < body) {
                if (off + 17U > body) return 0;
                u8 info = seg[off++];
                int cls = (info >> 4) & 0x0F;
                int num = info & 0x0F;
                if (cls > 1 || num > 1) return 0;
                int nsym = 0;
                for (int i = 0; i < 16; i++) {
                    u8 c = seg[off++];
                    jd->huffbits[num][cls][i] = c;
                    nsym += c;
                }
                if (nsym > 256 || off + (u32)nsym > body) return 0;
                memcpy(jd->huffdata[num][cls], seg + off, (size_t)nsym);
                off += (u32)nsym;
                build_huff_table(jd, num, cls);
            }
        } else if (marker == 0xDD) {
            if (body != 2) return 0;
            jd->rst_interval = ((u16)seg[0] << 8) | seg[1];
        } else if (marker == 0xC0) {
            if (body < 8 || seg[0] != 8) return 0;
            jd->height = ((u16)seg[1] << 8) | seg[2];
            jd->width  = ((u16)seg[3] << 8) | seg[4];
            jd->ncomp  = seg[5];
            if (jd->width == 0 || jd->width > MAX_W || jd->height == 0 || jd->height > MAX_H) {
                return 0;
            }
            if ((jd->ncomp != 3 && jd->ncomp != 1) || body < (u32)(6 + jd->ncomp * 3)) {
                return 0;
            }
            for (int i = 0; i < jd->ncomp; i++) {
                u8 hv = seg[7 + i * 3];
                u8 tq = seg[8 + i * 3];
                if (tq >= 4) return 0;
                jd->qtid[i] = tq;
                if (i == 0) {
                    jd->msx = hv >> 4;
                    jd->msy = hv & 0x0F;
                    if (!((jd->msx == 1 && jd->msy == 1) ||
                          (jd->msx == 2 && jd->msy == 1) ||
                          (jd->msx == 2 && jd->msy == 2))) {
                        return 0;
                    }
                } else if (hv != 0x11) {
                    return 0;
                }
            }
            got_sof = 1;
        } else if (marker == 0xDA) {
            if (!got_sof || body < (u32)(4 + jd->ncomp * 2)) return 0;
            u8 ns = seg[0];
            if (ns != jd->ncomp) return 0;
            for (int i = 0; i < ns; i++) {
                u8 td_ta = seg[2 + i * 2];
                u8 dc = td_ta >> 4;
                u8 ac = td_ta & 0x0F;
                if (dc > 1 || ac > 1) return 0;
                jd->dcid[i] = dc;
                jd->acid[i] = ac;
            }
            jd->scan_ptr = p;
            jd->scan_end = end;
            jd->bitbuf = 0;
            jd->bitcnt = 0;
            return 1;
        }
    }
    return 0;
}

static inline void fjpg_fill_bits(FastJpeg *jd, int need) {
    while (jd->bitcnt < need) {
        u8 b = 0;
        if (jd->scan_ptr < jd->scan_end) {
            b = *jd->scan_ptr++;
            if (b == 0xFF) {
                if (jd->scan_ptr < jd->scan_end) {
                    u8 b2 = *jd->scan_ptr++;
                    if (b2 == 0x00) {
                        b = 0xFF;
                    } else if (b2 >= 0xD0 && b2 <= 0xD7) {
                        continue;
                    } else {
                        jd->scan_ptr = jd->scan_end;
                        b = 0;
                    }
                } else {
                    b = 0;
                }
            }
        }
        jd->bitbuf = (jd->bitbuf << 8) | (u32)b;
        jd->bitcnt += 8;
    }
}

static inline u32 fjpg_get_bits(FastJpeg *jd, int n) {
    if (n <= 0) return 0;
    if (jd->bitcnt < n) {
        fjpg_fill_bits(jd, n);
    }
    jd->bitcnt -= n;
    return (jd->bitbuf >> jd->bitcnt) & ((1U << n) - 1U);
}

static inline int fjpg_huff_decode(FastJpeg *jd, int num, int cls) {
    if (jd->bitcnt < 16) {
        fjpg_fill_bits(jd, 16);
    }
    u8 top8 = (u8)((jd->bitbuf >> (jd->bitcnt - 8)) & 0xFFU);
    u8 flen = jd->fast_len[num][cls][top8];
    if (flen > 0) {
        jd->bitcnt -= flen;
        return (int)jd->fast_sym[num][cls][top8];
    }

    u16 code = 0;
    int idx = 0;
    for (int len = 1; len <= 16; len++) {
        jd->bitcnt--;
        code = (u16)((code << 1) | ((jd->bitbuf >> jd->bitcnt) & 1U));
        int cnt = jd->huffbits[num][cls][len - 1];
        for (int i = 0; i < cnt; i++) {
            if (jd->huffcode[num][cls][idx] == code) {
                return (int)jd->huffdata[num][cls][idx];
            }
            idx++;
        }
    }
    return -1;
}

static void fjpg_block_idct(s32 *src, u8 *dst) {
    const s32 W1 = 2841, W2 = 2676, W3 = 2408, W5 = 1609, W6 = 1108, W7 = 565;
    s32 *s = src;

    for (int i = 0; i < 8; i++, s += 8) {
        if ((s[1] | s[2] | s[3] | s[4] | s[5] | s[6] | s[7]) == 0) {
            s32 v = s[0] << 3;
            s[0] = s[1] = s[2] = s[3] = s[4] = s[5] = s[6] = s[7] = v;
            continue;
        }
        s32 x0 = (s[0] << 11) + 128;
        s32 x1 = s[4] << 11;
        s32 x2 = s[6];
        s32 x3 = s[2];
        s32 x4 = s[1];
        s32 x5 = s[7];
        s32 x6 = s[5];
        s32 x7 = s[3];

        s32 x8 = W7 * (x4 + x5);
        x4 = x8 + (W1 - W7) * x4;
        x5 = x8 - (W1 + W7) * x5;
        x8 = W3 * (x6 + x7);
        x6 = x8 - (W3 - W5) * x6;
        x7 = x8 - (W3 + W5) * x7;

        x8 = x0 + x1;
        x0 -= x1;
        x1 = W6 * (x3 + x2);
        x2 = x1 - (W2 + W6) * x2;
        x3 = x1 + (W2 - W6) * x3;
        x1 = x4 + x6;
        x4 -= x6;
        x6 = x5 + x7;
        x5 -= x7;

        x7 = x8 + x3;
        x8 -= x3;
        x3 = x0 + x2;
        x0 -= x2;
        x2 = (181 * (x4 + x5) + 128) >> 8;
        x4 = (181 * (x4 - x5) + 128) >> 8;

        s[0] = (x7 + x1) >> 8;
        s[1] = (x3 + x2) >> 8;
        s[2] = (x0 + x4) >> 8;
        s[3] = (x8 + x6) >> 8;
        s[4] = (x8 - x6) >> 8;
        s[5] = (x0 - x4) >> 8;
        s[6] = (x3 - x2) >> 8;
        s[7] = (x7 - x1) >> 8;
    }

    s = src;
    for (int i = 0; i < 8; i++, s++) {
        s32 x0 = (s[0] << 8) + 8192;
        s32 x1 = s[32] << 8;
        s32 x2 = s[48];
        s32 x3 = s[16];
        s32 x4 = s[8];
        s32 x5 = s[56];
        s32 x6 = s[40];
        s32 x7 = s[24];

        s32 x8 = W7 * (x4 + x5) + 4;
        x4 = (x8 + (W1 - W7) * x4) >> 3;
        x5 = (x8 - (W1 + W7) * x5) >> 3;
        x8 = W3 * (x6 + x7) + 4;
        x6 = (x8 - (W3 - W5) * x6) >> 3;
        x7 = (x8 - (W3 + W5) * x7) >> 3;

        x8 = x0 + x1;
        x0 -= x1;
        x1 = W6 * (x3 + x2) + 4;
        x2 = (x1 - (W2 + W6) * x2) >> 3;
        x3 = (x1 + (W2 - W6) * x3) >> 3;
        x1 = x4 + x6;
        x4 -= x6;
        x6 = x5 + x7;
        x5 -= x7;

        x7 = x8 + x3;
        x8 -= x3;
        x3 = x0 + x2;
        x0 -= x2;
        x2 = (181 * (x4 + x5) + 128) >> 8;
        x4 = (181 * (x4 - x5) + 128) >> 8;

        dst[0  + i] = clamp_u8(((x7 + x1) >> 14) + 128);
        dst[8  + i] = clamp_u8(((x3 + x2) >> 14) + 128);
        dst[16 + i] = clamp_u8(((x0 + x4) >> 14) + 128);
        dst[24 + i] = clamp_u8(((x8 + x6) >> 14) + 128);
        dst[32 + i] = clamp_u8(((x8 - x6) >> 14) + 128);
        dst[40 + i] = clamp_u8(((x0 - x4) >> 14) + 128);
        dst[48 + i] = clamp_u8(((x3 - x2) >> 14) + 128);
        dst[56 + i] = clamp_u8(((x7 - x1) >> 14) + 128);
    }
}

static int fjpg_decode_block(FastJpeg *jd, int comp, s32 *dcv, u8 *out8x8) {
    memset(g_idct_work, 0, sizeof(g_idct_work));
    const u8 *qt = jd->qttbl[jd->qtid[comp]];
    int dc_id = jd->dcid[comp];
    int ac_id = jd->acid[comp];

    int s = fjpg_huff_decode(jd, dc_id, 0);
    if (s < 0 || s > 15) return 0;
    s32 diff = 0;
    if (s > 0) {
        u32 bits = fjpg_get_bits(jd, s);
        diff = (bits < (1U << (s - 1))) ? ((s32)bits - (s32)((1U << s) - 1U)) : (s32)bits;
    }
    *dcv += diff;
    g_idct_work[0] = (*dcv) * (s32)qt[0];

    int k = 1;
    while (k < 64) {
        int rs = fjpg_huff_decode(jd, ac_id, 1);
        if (rs < 0) return 0;
        if (rs == 0) break;
        int run = rs >> 4;
        int sz  = rs & 0x0F;
        if (sz == 0) {
            if (run == 15) {
                k += 16;
                continue;
            }
            break;
        }
        k += run;
        if (k >= 64) return 0;
        u32 bits = fjpg_get_bits(jd, sz);
        s32 val = (bits < (1U << (sz - 1))) ? ((s32)bits - (s32)((1U << sz) - 1U)) : (s32)bits;
        u8 z = ZIG[k];
        g_idct_work[z] = val * (s32)qt[z];
        k++;
    }

    fjpg_block_idct(g_idct_work, out8x8);
    return 1;
}

static inline u16 ycbcr_to_ps2_ct16(s32 y, s32 cb, s32 cr) {
    cb -= 128;
    cr -= 128;
    s32 r = y + ((91881 * cr + 32768) >> 16);
    s32 g = y - ((22554 * cb + 46802 * cr + 32768) >> 16);
    s32 b = y + ((116130 * cb + 32768) >> 16);
    u32 ur = clamp_u8(r);
    u32 ug = clamp_u8(g);
    u32 ub = clamp_u8(b);
    return (u16)(0x8000U | ((ub & 0xF8U) << 7) | ((ug & 0xF8U) << 2) | (ur >> 3));
}

static int decode_jpeg_to_ct16(const u8 *jpg_data, u32 jpg_size, u16 *out_ct16, int *out_w, int *out_h) {
    if (!fjpg_prepare(&g_jpg, jpg_data, jpg_size)) {
        return 0;
    }

    int w = (int)g_jpg.width;
    int h = (int)g_jpg.height;
    int mcu_w = (int)g_jpg.msx * 8;
    int mcu_h = (int)g_jpg.msy * 8;
    int n_mx = (w + mcu_w - 1) / mcu_w;
    int n_my = (h + mcu_h - 1) / mcu_h;
    int y_blocks = (int)g_jpg.msx * (int)g_jpg.msy;

    s32 dcv[3] = {0, 0, 0};
    u32 mcu_cnt = 0;

    for (int my = 0; my < n_my; my++) {
        for (int mx = 0; mx < n_mx; mx++) {
            if (g_jpg.rst_interval > 0 && mcu_cnt > 0 && (mcu_cnt % g_jpg.rst_interval) == 0) {
                dcv[0] = dcv[1] = dcv[2] = 0;
                g_jpg.bitcnt &= ~7;
            }

            for (int yb = 0; yb < y_blocks; yb++) {
                if (!fjpg_decode_block(&g_jpg, 0, &dcv[0], g_mcu_y[yb])) {
                    return 0;
                }
            }
            if (g_jpg.ncomp == 3) {
                if (!fjpg_decode_block(&g_jpg, 1, &dcv[1], g_mcu_cb)) return 0;
                if (!fjpg_decode_block(&g_jpg, 2, &dcv[2], g_mcu_cr)) return 0;
            }

            int x_base = mx * mcu_w;
            int y_base = my * mcu_h;
            int max_px = (x_base + mcu_w <= w) ? mcu_w : (w - x_base);
            int max_py = (y_base + mcu_h <= h) ? mcu_h : (h - y_base);

            if (g_jpg.ncomp == 1) {
                for (int py = 0; py < max_py; py++) {
                    u16 *dst = out_ct16 + (y_base + py) * w + x_base;
                    const u8 *ysrc = g_mcu_y[0] + py * 8;
                    for (int px = 0; px < max_px; px++) {
                        u32 yv = ysrc[px];
                        dst[px] = (u16)(0x8000U | ((yv & 0xF8U) << 7) | ((yv & 0xF8U) << 2) | (yv >> 3));
                    }
                }
            } else if (g_jpg.msx == 2 && g_jpg.msy == 2) {
                for (int py = 0; py < max_py; py++) {
                    u16 *dst = out_ct16 + (y_base + py) * w + x_base;
                    int yb_row = (py >> 3) * 2;
                    int yl_off = (py & 7) * 8;
                    int c_off  = (py >> 1) * 8;
                    for (int px = 0; px < max_px; px++) {
                        s32 yv = g_mcu_y[yb_row + (px >> 3)][yl_off + (px & 7)];
                        s32 cb = g_mcu_cb[c_off + (px >> 1)];
                        s32 cr = g_mcu_cr[c_off + (px >> 1)];
                        dst[px] = ycbcr_to_ps2_ct16(yv, cb, cr);
                    }
                }
            } else if (g_jpg.msx == 2 && g_jpg.msy == 1) {
                for (int py = 0; py < max_py; py++) {
                    u16 *dst = out_ct16 + (y_base + py) * w + x_base;
                    int yl_off = py * 8;
                    for (int px = 0; px < max_px; px++) {
                        s32 yv = g_mcu_y[px >> 3][yl_off + (px & 7)];
                        s32 cb = g_mcu_cb[yl_off + (px >> 1)];
                        s32 cr = g_mcu_cr[yl_off + (px >> 1)];
                        dst[px] = ycbcr_to_ps2_ct16(yv, cb, cr);
                    }
                }
            } else {
                for (int py = 0; py < max_py; py++) {
                    u16 *dst = out_ct16 + (y_base + py) * w + x_base;
                    int off = py * 8;
                    for (int px = 0; px < max_px; px++) {
                        dst[px] = ycbcr_to_ps2_ct16(g_mcu_y[0][off + px], g_mcu_cb[off + px], g_mcu_cr[off + px]);
                    }
                }
            }

            mcu_cnt++;
        }
    }

    *out_w = w;
    *out_h = h;
    return 1;
}
// =========================================================================

static const char *PROFILE_LABELS[NUM_PROFILES] = {
    "LEITURA 640x360 Q64 (Max texto) ",
    "NITIDO  512x288 Q56 (Equilibrio)",
    "HD-LITE 448x256 Q55 (Rapido)    ",
    "DVD     512x288 Q50 (Mais FPS)  ",
    "MEDIO   384x216 Q58 (Leve)      ",
    "LOW-SCR 368x208 Q60 (Compacto)  ",
    "ARCADE  320x240 Q58 (4:3 cheio) ",
    "FPS30   320x180 Q56 (Max FPS)   "
};

static const int PROFILE_EST_FPS[NUM_PROFILES] = {
    25, 29, 30, 30, 30, 30, 30, 30
};

static const char *PC_RES_LABELS[2] = {
    "1280x720 (HUD maior -> Nitido)  ",
    "1080p Nativa (Sem alterar)      "
};

static const char *TV_SIZE_LABELS[NUM_TV_SIZES] = {
    "100% Tela Cheia (Recomendado)   ",
    "85%  Grande (Margem leve)       ",
    "75%  Media (Janela central)     ",
    "65%  Low Screen (Compacta)      ",
    "55%  Mini (Bem pequena)         "
};

static const float TV_SIZE_SCALES[NUM_TV_SIZES] = {
    1.00f, 0.85f, 0.75f, 0.65f, 0.55f
};

static const int TV_BOX_COLS[NUM_TV_SIZES] = {
    44, 38, 32, 26, 22
};

static const int TV_BOX_ROWS[NUM_TV_SIZES] = {
    6, 5, 5, 4, 4
};

static const char *ASPECT_LABELS[3] = {
    "STRETCH (Preenche o quadro)     ",
    "BARRAS 16:9 (Sem esticar)       ",
    "CORTE 4:3 (Cheia sem distorcer) "
};

static const char *FILTER_LABELS[2] = {
    "NITIDO (Nearest - letras vivas) ",
    "SUAVE  (Linear - macio)         "
};

static const char *AUDIO_LABELS[2] = {
    "DESATIVADO (Max FPS)            ",
    "ATIVADO (12kHz Mono desktop/USB)"
};

static char padBuf[256] __attribute__((aligned(64)));
static VideoPacket vpkt __attribute__((aligned(16)));
static u8 apkt[AUDIO_HDR_SIZE + AUDIO_BUF_MAX] __attribute__((aligned(16)));

static u8 jpg_buf0[MAX_JPEG_BYTES] __attribute__((aligned(16)));
static u8 jpg_buf1[MAX_JPEG_BYTES] __attribute__((aligned(16)));
static u8 *jpg_asm = jpg_buf0;
static u8 *jpg_ready = jpg_buf1;
static u8 got_mask[MAX_CHUNKS];

// Framebuffer/Textura 640x480 CT16 usado tanto no menu quanto no streaming
static u16 tex_ct16_buf[MAX_W * MAX_H] __attribute__((aligned(128)));

static AudSlot aud_ring[MAX_AUD_SLOTS] __attribute__((aligned(16)));
static int aud_head = 0;
static int aud_count = 0;
static int aud_has_seq = 0;
static int aud_started = 0;
static u16 aud_last_rx_seq = 0;
static int audio_ok = 0;
static int audio_mute = 1;

// Estado dinamico de rede (100% DHCP, zero IP fixo)
static int net_stack_inited = 0;
static int g_dhcp_state = 0; // 0=init, 1=aguardando link, 2=pediu DHCP, 3=pronto
static u64 g_last_dhcp_poll_us = 0;
static u64 g_dhcp_req_us = 0;
static u64 g_last_link_chk_us = 0;
static int g_link_tries = 0;

static u32 g_ps2_ip = 0;
static u32 g_ps2_mask = 0;
static u32 g_ps2_gw = 0;
static u32 g_bcast_ip = 0;
static u32 g_pc_ip = 0;
static int g_pc_discovered = 0;

static char g_ps2_ip_str[24] = "OBTENDO DHCP...";
static char g_pc_ip_str[24]  = "AUTO (LAN)";
static char g_bcast_ip_str[20] = "-";
static char g_dhcp_tag[8]    = "INIT";

static int mod_id_libsd = -99;
static int mod_id_aud = -99, mod_ret_aud = -99;
static int mod_id_dev9 = -99, mod_ret_dev9 = -99;
static int mod_id_netman = -99, mod_ret_netman = -99;
static int mod_id_smap = -99, mod_ret_smap = -99;
static int link_status = -1;

static int diag_aud_init = -99;
static int diag_aud_fmt = -99;
static int diag_netman_ret = -99;
static int diag_net_init_ret = -99;
static int diag_cfg_get = -99;
static int diag_cfg_set = -99;
static int diag_bcast_opt = -99;
static int diag_tx_bind = -99;
static int diag_ctrl_errno = 0;

static u32 diag_ctrl_tx = 0;
static int diag_ctrl_last = 0;
static u32 diag_vid_rx = 0;
static u32 diag_vid_ok = 0;
static u32 diag_vid_frames_done = 0;
static u32 diag_dec_err = 0;
static int diag_last_vid_len = 0;
static u32 diag_last_vid_magic = 0;
static u32 diag_aud_rx = 0;
static u32 diag_aud_ok = 0;

// =========================================================================
// Desenho de UI 640x480 direto no buffer CT16 (zero conflito com debug.h)
// =========================================================================
static void fb_clear(u16 col) {
    for (int i = 0; i < MAX_W * MAX_H; i++) {
        tex_ct16_buf[i] = col;
    }
}

static void fb_fill_rect(int x, int y, int w, int h, u16 col) {
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > MAX_W) w = MAX_W - x;
    if (y + h > MAX_H) h = MAX_H - y;
    if (w <= 0 || h <= 0) return;
    for (int yy = y; yy < y + h; yy++) {
        u16 *row = tex_ct16_buf + yy * MAX_W + x;
        for (int xx = 0; xx < w; xx++) {
            row[xx] = col;
        }
    }
}

static void fb_draw_char(int x, int y, char c, u16 fg, u16 bg, int draw_bg) {
    if (c < 32 || c > 126) c = ' ';
    const u8 *glyph = FONT8X8[(int)c - 32];
    for (int row = 0; row < 8; row++) {
        int py = y + row * 2;
        if (py < 0 || py + 1 >= MAX_H) continue;
        u8 bits = glyph[row];
        u16 *dst0 = tex_ct16_buf + py * MAX_W;
        u16 *dst1 = dst0 + MAX_W;
        for (int col = 0; col < 8; col++) {
            int px = x + col;
            if (px < 0 || px >= MAX_W) continue;
            if (bits & (1U << col)) {
                dst0[px] = fg;
                dst1[px] = fg;
            } else if (draw_bg) {
                dst0[px] = bg;
                dst1[px] = bg;
            }
        }
    }
}

static void fb_draw_str(int col_x, int row_y, const char *s, u16 fg, u16 bg, int draw_bg) {
    int x = 16 + col_x * 8;
    int y = 12 + row_y * 18;
    while (*s) {
        if (*s == '\n') {
            x = 16 + col_x * 8;
            y += 18;
        } else {
            if (x + 8 <= MAX_W) {
                fb_draw_char(x, y, *s, fg, bg, draw_bg);
            }
            x += 8;
        }
        s++;
    }
}

static void present_ui_buffer(GSGLOBAL *gsGlobal, GSTEXTURE *tex) {
    tex->Mem = (u32 *)tex_ct16_buf;
    tex->Width = MAX_W;
    tex->Height = MAX_H;
    tex->TBW = MAX_W / 64;
    tex->PSM = GS_PSM_CT16;
    tex->Filter = GS_FILTER_NEAREST;

    FlushCache(0);
    gsKit_texture_upload(gsGlobal, tex);
    gsKit_prim_sprite_texture(gsGlobal, tex,
        0.0f, 0.0f,
        0.5f, 0.5f,
        (float)gsGlobal->Width, (float)gsGlobal->Height,
        (float)MAX_W - 0.5f, (float)MAX_H - 0.5f,
        1, GS_SETREG_RGBAQ(0x80, 0x80, 0x80, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);
    gsKit_finish();
}
// =========================================================================

static u8 pack_pc_cfg(int profile_idx, int in_menu, int audio_enabled, int pc_720p) {
    return (u8)(0x80U |
                (pc_720p ? 0x40U : 0x00U) |
                (audio_enabled ? 0x20U : 0x00U) |
                (in_menu ? 0x10U : 0x00U) |
                ((u8)profile_idx & 0x07U));
}

static u64 now_us(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (u64)tv.tv_sec * 1000000ULL + (u64)tv.tv_usec;
}

static void sleep_ms(u32 ms) {
    u64 end = now_us() + ((u64)ms * 1000ULL);
    while (now_us() < end) {
        nopdelay();
    }
}

static void format_ipv4(u32 addr, char *out, size_t out_len) {
    snprintf(out, out_len, "%u.%u.%u.%u",
             (unsigned)(addr & 0xFFU),
             (unsigned)((addr >> 8) & 0xFFU),
             (unsigned)((addr >> 16) & 0xFFU),
             (unsigned)((addr >> 24) & 0xFFU));
}

static int sock_readable(int fd, int timeout_us) {
    if (fd < 0) {
        return 0;
    }
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(fd, &rfds);
    struct timeval tv;
    tv.tv_sec = timeout_us / 1000000;
    tv.tv_usec = timeout_us % 1000000;
    return (select(fd + 1, &rfds, NULL, NULL, &tv) > 0) ? 1 : 0;
}

static void drain_udp(int fd, void *buf, size_t buf_len) {
    if (fd < 0) {
        return;
    }
    int guard = 0;
    while (guard++ < 256 && sock_readable(fd, 0)) {
        int n = recvfrom(fd, buf, buf_len, RECV_FLAGS, NULL, NULL);
        if (n <= 0) {
            break;
        }
    }
}

static int lock_pc_ip(u32 pc_ip, struct sockaddr_in *addr_pc) {
    if (pc_ip == 0 || pc_ip == 0xFFFFFFFFU || pc_ip == g_ps2_ip) {
        return 0;
    }
    if (!g_pc_discovered || g_pc_ip != pc_ip) {
        g_pc_ip = pc_ip;
        g_pc_discovered = 1;
        addr_pc->sin_family = AF_INET;
        addr_pc->sin_port = htons(CTRL_PORT);
        addr_pc->sin_addr.s_addr = pc_ip;
        format_ipv4(pc_ip, g_pc_ip_str, sizeof(g_pc_ip_str));
        return 1;
    }
    return 0;
}

static void clear_pc_ip(void) {
    g_pc_discovered = 0;
    g_pc_ip = 0;
    strncpy(g_pc_ip_str, "AUTO (LAN)", sizeof(g_pc_ip_str) - 1);
    g_pc_ip_str[sizeof(g_pc_ip_str) - 1] = '\0';
}

// Drena sock_rx no menu, mas se ja chegar PS2J do PC, trava o IP do PC na hora
static int peek_drain_video_udp(int sock_rx, struct sockaddr_in *addr_pc) {
    if (sock_rx < 0) {
        return 0;
    }
    int changed = 0;
    int guard = 0;
    while (guard++ < 256 && sock_readable(sock_rx, 0)) {
        struct sockaddr_in src;
        socklen_t srclen = sizeof(src);
        memset(&src, 0, sizeof(src));
        int n = recvfrom(sock_rx, &vpkt, sizeof(vpkt), RECV_FLAGS,
                         (struct sockaddr *)&src, &srclen);
        if (n <= 0) {
            break;
        }
        if (n >= VIDEO_HDR_SIZE && vpkt.magic == MAGIC_VIDEO_JPG) {
            if (lock_pc_ip(src.sin_addr.s_addr, addr_pc)) {
                changed = 1;
            }
        }
    }
    return changed;
}

static int check_eth_link(void) {
#if defined(NETMAN_NETIF_IOCTL_GET_LINK_STATUS)
    return NetManIoctl(NETMAN_NETIF_IOCTL_GET_LINK_STATUS, NULL, 0, NULL, 0);
#else
    return -999;
#endif
}

static void init_iop(void) {
    SifInitRpc(0);
    while (!SifIopReset("", 0)) {};
    while (!SifIopSync()) {};
    SifInitRpc(0);
    SifInitIopHeap();
    SifLoadFileInit();

    sbv_patch_enable_lmb();
    sbv_patch_disable_prefix_check();

    SifLoadModule("rom0:SIO2MAN", 0, NULL);
    SifLoadModule("rom0:PADMAN", 0, NULL);
    mod_id_libsd = SifLoadModule("rom0:LIBSD", 0, NULL);

    mod_id_aud = SifExecModuleBuffer(audsrv_irx, size_audsrv_irx, 0, NULL, &mod_ret_aud);
    mod_id_dev9 = SifExecModuleBuffer(ps2dev9_irx, size_ps2dev9_irx, 0, NULL, &mod_ret_dev9);
    mod_id_netman = SifExecModuleBuffer(netman_irx, size_netman_irx, 0, NULL, &mod_ret_netman);
    mod_id_smap = SifExecModuleBuffer(smap_irx, size_smap_irx, 0, NULL, &mod_ret_smap);
}

static void init_audio(void) {
    if (audio_ok) {
        return;
    }
    diag_aud_init = audsrv_init();
    if (diag_aud_init != 0) {
        audio_ok = 0;
        return;
    }
    struct audsrv_fmt_t fmt;
    fmt.bits = 16;
    fmt.freq = AUDIO_FREQ;
    fmt.channels = AUDIO_CHANNELS;
    diag_aud_fmt = audsrv_set_format(&fmt);
    if (diag_aud_fmt == 0) {
        audsrv_set_volume(0); // comeca em mudo; nunca reinicializa depois
        audio_ok = 1;
    }
}

static void set_audio_active(int enabled) {
    audio_mute = !enabled;
    aud_head = 0;
    aud_count = 0;
    aud_has_seq = 0;
    aud_started = 0;
    if (audio_ok) {
        audsrv_set_volume(enabled ? MAX_VOLUME : 0);
    }
}

static void init_net_stack(void) {
    if (net_stack_inited) {
        return;
    }
    if (mod_id_dev9 < 0 || mod_id_netman < 0 || mod_id_smap < 0) {
        link_status = -2;
        strncpy(g_dhcp_tag, "ERR", sizeof(g_dhcp_tag) - 1);
        strncpy(g_ps2_ip_str, "ERRO IRX REDE", sizeof(g_ps2_ip_str) - 1);
        return;
    }
    struct ip4_addr ip0, nm0, gw0;
    ip0.addr = 0;
    nm0.addr = 0;
    gw0.addr = 0;
    diag_netman_ret = NetManInit();
    diag_net_init_ret = ps2ipInit(&ip0, &nm0, &gw0);
    net_stack_inited = 1;
    g_dhcp_state = 1;
    g_link_tries = 0;
    strncpy(g_dhcp_tag, "LINK", sizeof(g_dhcp_tag) - 1);
    strncpy(g_ps2_ip_str, "AGUARDANDO CABO", sizeof(g_ps2_ip_str) - 1);
}

static void ensure_sockets_open(int *net_ready,
                                int *sock_rx, int *bind_rx,
                                int *sock_aud, int *bind_aud,
                                int *sock_tx) {
    if (*sock_rx < 0) {
        *sock_rx = socket(AF_INET, SOCK_DGRAM, 0);
    }
    if (*sock_rx >= 0 && *bind_rx != 0) {
        struct sockaddr_in addr_rx;
        memset(&addr_rx, 0, sizeof(addr_rx));
        addr_rx.sin_family = AF_INET;
        addr_rx.sin_port = htons(VIDEO_PORT);
        addr_rx.sin_addr.s_addr = htonl(INADDR_ANY);
        *bind_rx = bind(*sock_rx, (struct sockaddr *)&addr_rx, sizeof(addr_rx));
    }

    if (*sock_aud < 0) {
        *sock_aud = socket(AF_INET, SOCK_DGRAM, 0);
    }
    if (*sock_aud >= 0 && *bind_aud != 0) {
        struct sockaddr_in addr_aud;
        memset(&addr_aud, 0, sizeof(addr_aud));
        addr_aud.sin_family = AF_INET;
        addr_aud.sin_port = htons(AUDIO_PORT);
        addr_aud.sin_addr.s_addr = htonl(INADDR_ANY);
        *bind_aud = bind(*sock_aud, (struct sockaddr *)&addr_aud, sizeof(addr_aud));
    }

    if (*sock_tx < 0) {
        *sock_tx = socket(AF_INET, SOCK_DGRAM, 0);
    }
    if (*sock_tx >= 0) {
#ifdef SO_BROADCAST
        int bcast_en = 1;
        diag_bcast_opt = setsockopt(*sock_tx, SOL_SOCKET, SO_BROADCAST,
                                    &bcast_en, sizeof(bcast_en));
#else
        diag_bcast_opt = -999;
#endif
        if (diag_tx_bind != 0) {
            struct sockaddr_in addr_tx;
            memset(&addr_tx, 0, sizeof(addr_tx));
            addr_tx.sin_family = AF_INET;
            addr_tx.sin_port = htons(0);
            addr_tx.sin_addr.s_addr = htonl(INADDR_ANY);
            diag_tx_bind = bind(*sock_tx, (struct sockaddr *)&addr_tx, sizeof(addr_tx));
        }
    }

    *net_ready = (*sock_rx >= 0 && *bind_rx == 0 &&
                  *sock_aud >= 0 && *bind_aud == 0 &&
                  *sock_tx >= 0);
}

// Maquina de estados DHCP nao-bloqueante. Retorna 1 quando o texto de status/IP mudou.
static int poll_network_dhcp(int *net_ready,
                             int *sock_rx, int *bind_rx,
                             int *sock_aud, int *bind_aud,
                             int *sock_tx) {
    u64 t_now = now_us();
    if (g_dhcp_state != 0 && (t_now - g_last_dhcp_poll_us) < 250000ULL) {
        return 0;
    }
    g_last_dhcp_poll_us = t_now;

    if (g_dhcp_state == 0) {
        if (mod_id_dev9 < 0 || mod_id_netman < 0 || mod_id_smap < 0) {
            if (strcmp(g_dhcp_tag, "ERR") != 0) {
                init_net_stack();
                return 1;
            }
            return 0;
        }
        init_net_stack();
        return 1;
    }

    link_status = check_eth_link();
    int link_up = 0;
#if defined(NETMAN_NETIF_ETH_LINK_STATE_UP)
    link_up = (link_status == NETMAN_NETIF_ETH_LINK_STATE_UP);
#else
    g_link_tries++;
    link_up = (g_link_tries >= 4);
#endif

    t_ip_info ip_info;

    if (g_dhcp_state == 1) {
        if (!link_up) {
            return 0;
        }
        memset(&ip_info, 0, sizeof(ip_info));
        diag_cfg_get = ps2ip_getconfig("sm0", &ip_info);
        if (diag_cfg_get > 0) {
            ip_info.dhcp_enabled = 1;
            ip_info.ipaddr.addr = 0;
            ip_info.netmask.addr = 0;
            ip_info.gw.addr = 0;
            diag_cfg_set = ps2ip_setconfig(&ip_info);
            g_dhcp_state = 2;
            g_dhcp_req_us = t_now;
            strncpy(g_dhcp_tag, "WAIT", sizeof(g_dhcp_tag) - 1);
            strncpy(g_ps2_ip_str, "OBTENDO DHCP...", sizeof(g_ps2_ip_str) - 1);
            return 1;
        }
        return 0;
    }

    if (g_dhcp_state == 2) {
        if (!link_up) {
            g_dhcp_state = 1;
            g_ps2_ip = 0;
            g_bcast_ip = 0;
            strncpy(g_bcast_ip_str, "-", sizeof(g_bcast_ip_str) - 1);
            strncpy(g_dhcp_tag, "LINK", sizeof(g_dhcp_tag) - 1);
            strncpy(g_ps2_ip_str, "SEM CABO", sizeof(g_ps2_ip_str) - 1);
            return 1;
        }

        memset(&ip_info, 0, sizeof(ip_info));
        if (ps2ip_getconfig("sm0", &ip_info) > 0 &&
            ip_info.ipaddr.addr != 0 &&
            ip_info.netmask.addr != 0) {
            g_ps2_ip = ip_info.ipaddr.addr;
            g_ps2_mask = ip_info.netmask.addr;
            g_ps2_gw = ip_info.gw.addr;
            g_bcast_ip = (g_ps2_ip & g_ps2_mask) | (~g_ps2_mask);
            format_ipv4(g_ps2_ip, g_ps2_ip_str, sizeof(g_ps2_ip_str));
            format_ipv4(g_bcast_ip, g_bcast_ip_str, sizeof(g_bcast_ip_str));
            strncpy(g_dhcp_tag, "DHCP", sizeof(g_dhcp_tag) - 1);
            g_dhcp_state = 3;
            g_last_link_chk_us = t_now;
            ensure_sockets_open(net_ready, sock_rx, bind_rx, sock_aud, bind_aud, sock_tx);
            return 1;
        }

        // Sem resposta DHCP apos 12s -> pede renovacao novamente (nunca usa IP fixo)
        if (t_now >= g_dhcp_req_us && (t_now - g_dhcp_req_us) >= 12000000ULL) {
            memset(&ip_info, 0, sizeof(ip_info));
            diag_cfg_get = ps2ip_getconfig("sm0", &ip_info);
            if (diag_cfg_get > 0) {
                ip_info.dhcp_enabled = 1;
                ip_info.ipaddr.addr = 0;
                ip_info.netmask.addr = 0;
                ip_info.gw.addr = 0;
                diag_cfg_set = ps2ip_setconfig(&ip_info);
            }
            g_dhcp_req_us = t_now;
            strncpy(g_dhcp_tag, "RETRY", sizeof(g_dhcp_tag) - 1);
            strncpy(g_ps2_ip_str, "SEM DHCP (RETRY)", sizeof(g_ps2_ip_str) - 1);
            return 1;
        }
        return 0;
    }

    // g_dhcp_state == 3 (pronto)
    if (!(*net_ready)) {
        ensure_sockets_open(net_ready, sock_rx, bind_rx, sock_aud, bind_aud, sock_tx);
    }

    if (t_now >= g_last_link_chk_us && (t_now - g_last_link_chk_us) >= 2000000ULL) {
        g_last_link_chk_us = t_now;
        if (!link_up) {
            g_ps2_ip = 0;
            g_bcast_ip = 0;
            clear_pc_ip();
            g_dhcp_state = 1;
            strncpy(g_bcast_ip_str, "-", sizeof(g_bcast_ip_str) - 1);
            strncpy(g_dhcp_tag, "LINK", sizeof(g_dhcp_tag) - 1);
            strncpy(g_ps2_ip_str, "SEM CABO", sizeof(g_ps2_ip_str) - 1);
            return 1;
        }
        memset(&ip_info, 0, sizeof(ip_info));
        if (ps2ip_getconfig("sm0", &ip_info) > 0) {
            if (ip_info.ipaddr.addr == 0) {
                g_ps2_ip = 0;
                g_bcast_ip = 0;
                clear_pc_ip();
                g_dhcp_state = 2;
                g_dhcp_req_us = t_now;
                strncpy(g_bcast_ip_str, "-", sizeof(g_bcast_ip_str) - 1);
                strncpy(g_dhcp_tag, "WAIT", sizeof(g_dhcp_tag) - 1);
                strncpy(g_ps2_ip_str, "OBTENDO DHCP...", sizeof(g_ps2_ip_str) - 1);
                return 1;
            }
            if (ip_info.ipaddr.addr != g_ps2_ip || ip_info.netmask.addr != g_ps2_mask) {
                g_ps2_ip = ip_info.ipaddr.addr;
                g_ps2_mask = ip_info.netmask.addr;
                g_ps2_gw = ip_info.gw.addr;
                g_bcast_ip = (g_ps2_ip & g_ps2_mask) | (~g_ps2_mask);
                format_ipv4(g_ps2_ip, g_ps2_ip_str, sizeof(g_ps2_ip_str));
                format_ipv4(g_bcast_ip, g_bcast_ip_str, sizeof(g_bcast_ip_str));
                return 1;
            }
        }
    }
    return 0;
}

static void pump_audio(int sock_aud, int play_enabled) {
    if (sock_aud < 0) {
        return;
    }

    int guard = 0;
    while (guard++ < 16) {
        if (!sock_readable(sock_aud, 0)) {
            break;
        }

        int na = recvfrom(sock_aud, apkt, sizeof(apkt), RECV_FLAGS, NULL, NULL);
        if (na <= 0) {
            break;
        }
        diag_aud_rx++;

        if (na < AUDIO_HDR_SIZE) {
            continue;
        }

        u32 magic = 0;
        u16 seq = 0, plen = 0;
        memcpy(&magic, apkt, 4);
        memcpy(&seq, apkt + 4, 2);
        memcpy(&plen, apkt + 6, 2);

        if (magic != MAGIC_AUDIO_PCM ||
            plen == 0 || plen > AUDIO_BUF_MAX ||
            (plen & 1U) != 0 ||
            na != (int)(AUDIO_HDR_SIZE + plen)) {
            continue;
        }
        diag_aud_ok++;

        if (!play_enabled || !audio_ok || audio_mute) {
            continue;
        }

        if (aud_has_seq) {
            short sdiff = (short)(seq - aud_last_rx_seq);
            if (sdiff <= 0 && sdiff > -1000) {
                continue;
            }
        }
        aud_last_rx_seq = seq;
        aud_has_seq = 1;

        if (aud_count == MAX_AUD_SLOTS) {
            aud_head = (aud_head + 1) % MAX_AUD_SLOTS;
            aud_count--;
        }
        int tail = (aud_head + aud_count) % MAX_AUD_SLOTS;
        memcpy(aud_ring[tail].data, apkt + AUDIO_HDR_SIZE, plen);
        aud_ring[tail].len = plen;
        aud_ring[tail].seq = seq;
        aud_count++;
    }

    if (!play_enabled || !audio_ok || audio_mute) {
        aud_head = 0;
        aud_count = 0;
        aud_started = 0;
        return;
    }

    if (!aud_started) {
        if (aud_count < MIN_AUD_PREBUF) {
            return;
        }
        aud_started = 1;
    }

    while (aud_count > 0) {
        int len = (int)aud_ring[aud_head].len;
        int queued = audsrv_queued();
        int avail = audsrv_available();
        if (queued < 0 || avail < 0) {
            break;
        }
        if (queued > MAX_AUD_QUEUED || avail < len) {
            break;
        }
        audsrv_play_audio((const char *)aud_ring[aud_head].data, len);
        aud_head = (aud_head + 1) % MAX_AUD_SLOTS;
        aud_count--;
    }

    if (aud_count == 0 && audsrv_queued() == 0) {
        aud_started = 0;
    }
}

static int try_lock_dualshock(void) {
    int state = padGetState(0, 0);
    if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
        if (padSetMainMode(0, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK) == 1) {
            return 1;
        }
    }
    return 0;
}

static void sanitize_axes(const struct padButtonStatus *b, u8 *lx, u8 *ly, u8 *rx, u8 *ry) {
    u8 mode_type = (b->mode >> 4) & 0x0F;
    if (mode_type != 0x07) {
        *lx = 128;
        *ly = 128;
        *rx = 128;
        *ry = 128;
        return;
    }
    if ((b->ljoy_h == 0 && b->ljoy_v == 0 && b->rjoy_h == 0 && b->rjoy_v == 0) ||
        (b->ljoy_h == 255 && b->ljoy_v == 255 && b->rjoy_h == 255 && b->rjoy_v == 255)) {
        *lx = 128;
        *ly = 128;
        *rx = 128;
        *ry = 128;
        return;
    }
    *lx = b->ljoy_h;
    *ly = b->ljoy_v;
    *rx = b->rjoy_h;
    *ry = b->rjoy_v;
}

static int send_ctrl(int sock_tx, const struct sockaddr_in *addr_pc,
                     u16 btns, u8 lx, u8 ly, u8 rx, u8 ry,
                     u16 fps_x10, u16 dec_ms, u8 video_mode, u8 cfg_byte) {
    if (sock_tx < 0 || g_dhcp_state != 3) {
        diag_ctrl_errno = -1;
        return -1;
    }
    CtrlPacket cpkt;
    memset(&cpkt, 0, sizeof(cpkt));
    cpkt.magic = MAGIC_CTRL;
    cpkt.buttons = btns;
    cpkt.ljoy_h = lx;
    cpkt.ljoy_v = ly;
    cpkt.rjoy_h = rx;
    cpkt.rjoy_v = ry;
    cpkt.ps2_fps_x10 = fps_x10;
    cpkt.dec_ms = dec_ms;
    cpkt.video_mode = video_mode;
    cpkt.reserved = cfg_byte;

    int s = -1;
    errno = 0;

    if (g_pc_discovered && g_pc_ip != 0) {
        s = sendto(sock_tx, &cpkt, sizeof(cpkt), 0,
                   (const struct sockaddr *)addr_pc, sizeof(*addr_pc));
    } else {
        // Apenas 1 broadcast na sub-rede (reduz trafego no Wi-Fi)
        struct sockaddr_in baddr;
        memset(&baddr, 0, sizeof(baddr));
        baddr.sin_family = AF_INET;
        baddr.sin_port = htons(CTRL_PORT);
        baddr.sin_addr.s_addr = (g_bcast_ip != 0) ? g_bcast_ip : 0xFFFFFFFFU;
        s = sendto(sock_tx, &cpkt, sizeof(cpkt), 0,
                   (const struct sockaddr *)&baddr, sizeof(baddr));
    }

    diag_ctrl_tx++;
    diag_ctrl_last = s;
    diag_ctrl_errno = (s < 0) ? errno : 0;
    return s;
}

static void render_menu_gs(GSGLOBAL *gsGlobal, GSTEXTURE *tex,
                           int cursor, int vm_idx, int aspect_mode,
                           int tv_size_idx, int filter_linear,
                           int profile_idx, int pc_720p,
                           int audio_enabled, int pad_ready) {
    u16 c_bg     = RGB16(10, 14, 24);
    u16 c_hdr_bg = RGB16(20, 44, 88);
    u16 c_sel_bg = RGB16(28, 76, 130);
    u16 c_white  = RGB16(245, 248, 255);
    u16 c_cyan   = RGB16(100, 225, 255);
    u16 c_yellow = RGB16(255, 220, 90);
    u16 c_green  = RGB16(110, 245, 145);
    u16 c_gray   = RGB16(175, 188, 205);

    fb_clear(c_bg);
    fb_fill_rect(12, 8, MAX_W - 24, 58, c_hdr_bg);

    char line[96];
    fb_draw_str(0, 0, "==========================================================================", c_cyan, c_hdr_bg, 0);
    fb_draw_str(0, 1, "               PCPS2STREAM BY DASHJEEP (v8.6 DHCP-MENU)                   ", c_white, c_hdr_bg, 0);
    fb_draw_str(0, 2, "==========================================================================", c_cyan, c_hdr_bg, 0);

    snprintf(line, sizeof(line), "  PS2: %s (%s) | PC: %s",
             g_ps2_ip_str, g_dhcp_tag, g_pc_ip_str);
    fb_draw_str(0, 3, line, (g_dhcp_state == 3) ? c_green : c_yellow, c_bg, 0);

    fb_draw_str(0, 4, "  Cima/Baixo: navegar | Esq/Dir: mudar | [X/START]: iniciar", c_gray, c_bg, 0);

    const char *vm_label = "480p (Progressivo)              ";
    if (vm_idx == 1) {
        vm_label = "480i (Entrelacado seguro)       ";
    } else if (vm_idx == 2) {
        vm_label = "576p (PAL Progressivo)          ";
    }

    const char *names[7] = {"Video  ", "Tela   ", "Tam. TV", "Filtro ", "Perfil ", "Res. PC", "Audio  "};
    const char *vals[7] = {
        vm_label,
        ASPECT_LABELS[aspect_mode],
        TV_SIZE_LABELS[tv_size_idx],
        FILTER_LABELS[filter_linear],
        PROFILE_LABELS[profile_idx],
        PC_RES_LABELS[pc_720p ? 0 : 1],
        AUDIO_LABELS[audio_enabled]
    };

    for (int i = 0; i < 7; i++) {
        int row = 6 + i;
        int sel = (cursor == i);
        if (sel) {
            fb_fill_rect(14, 10 + row * 18, MAX_W - 28, 18, c_sel_bg);
        }
        snprintf(line, sizeof(line), " %s %s : < %s >", sel ? ">>" : "  ", names[i], vals[i]);
        fb_draw_str(0, row, line, sel ? c_yellow : c_white, sel ? c_sel_bg : c_bg, 0);
    }

    // Caixa visual de previa do tamanho na TV
    int bw = TV_BOX_COLS[tv_size_idx];
    int bh = TV_BOX_ROWS[tv_size_idx];
    int left_col = 37 - (bw / 2);
    for (int r = 0; r < 6; r++) {
        memset(line, ' ', 74);
        line[74] = '\0';
        if (r < bh) {
            int c0 = left_col;
            int c1 = c0 + bw - 1;
            if (c0 < 2) c0 = 2;
            if (c1 > 72) c1 = 72;
            if (r == 0 || r == bh - 1) {
                line[c0] = '+';
                for (int c = c0 + 1; c < c1; c++) line[c] = '-';
                line[c1] = '+';
            } else {
                line[c0] = '|';
                line[c1] = '|';
                if (r == bh / 2) {
                    const char *tag = (tv_size_idx == 0) ? "100% CHEIA" :
                                      (tv_size_idx == 1) ? "85% GRANDE" :
                                      (tv_size_idx == 2) ? "75% MEDIA"  :
                                      (tv_size_idx == 3) ? "65% LOW-SCR" : "55% MINI";
                    int tlen = (int)strlen(tag);
                    int tc = c0 + ((bw - tlen) / 2);
                    if (tc > c0 && tc + tlen < c1) {
                        memcpy(line + tc, tag, (size_t)tlen);
                    }
                }
            }
        }
        fb_draw_str(0, 14 + r, line, c_cyan, c_bg, 0);
    }

    int est_fps = PROFILE_EST_FPS[profile_idx];
    const char *look_desc = "Textos nitidos + JPEG 16-bit rapido!";
    if (!pc_720p) {
        look_desc = "1080p nativa (letras menores que em 720p)";
    } else if (profile_idx == 0) {
        look_desc = "GTA V: LEITURA 640x360 + Filtro NITIDO!";
    } else if (audio_enabled) {
        look_desc = "Audio 12kHz Mono direto do fone USB/desktop!";
    }

    snprintf(line, sizeof(line), "  Previa: ~%2d FPS | %s", est_fps, look_desc);
    fb_draw_str(0, 20, line, c_green, c_bg, 0);
    fb_draw_str(0, 22, "  Atalhos no jogo: SELECT+L3(480p/i) R3(Filtro) R1(Tela) L1(Som)", c_gray, c_bg, 0);
    fb_draw_str(0, 23,
                pad_ready ? "  Controle pronto! Ajuste e aperte X ou START."
                          : "  Aguardando controle DualShock na Porta 1...",
                pad_ready ? c_green : c_yellow, c_bg, 0);

    present_ui_buffer(gsGlobal, tex);
}

static void ask_startup_menu(GSGLOBAL *gsGlobal, GSTEXTURE *tex,
                             int *pad_locked, int *vmode,
                             int *aspect, int *tv_size,
                             int *filter, int *profile,
                             int *pc720p, int *audio,
                             int *net_ready, int *sock_tx, int *bind_rx,
                             int *sock_rx, int *sock_aud, int *bind_aud,
                             struct sockaddr_in *addr_pc) {
    struct padButtonStatus buttons;

#ifdef GS_MODE_DTV_576P
    const int num_vmodes = 3;
#else
    const int num_vmodes = 2;
#endif

    int cursor = 4;
    int vm_idx = (*vmode == VMODE_480I) ? 1 : ((*vmode == VMODE_576P && num_vmodes == 3) ? 2 : 0);
    int aspect_mode = (*aspect >= 0 && *aspect <= 2) ? *aspect : ASP_STRETCH;
    int tv_size_idx = (*tv_size >= 0 && *tv_size < NUM_TV_SIZES) ? *tv_size : 0;
    int filter_linear = (*filter != 0) ? 1 : 0;
    int profile_idx = (*profile >= 0 && *profile < NUM_PROFILES) ? *profile : 2;
    int pc_720p = (*pc720p != 0) ? 1 : 0;
    int audio_enabled = (*audio != 0) ? 1 : 0;

    int state0 = padGetState(0, 0);
    int pad_ready = (state0 == PAD_STATE_STABLE || state0 == PAD_STATE_FINDCTP1);

    render_menu_gs(gsGlobal, tex, cursor, vm_idx, aspect_mode, tv_size_idx,
                   filter_linear, profile_idx, pc_720p, audio_enabled, pad_ready);

    int released = 0;
    u16 prev_btns = 0;
    u64 last_hb_us = now_us();
    u64 last_lock_us = last_hb_us;

    while (1) {
        u64 t_now = now_us();
        int need_redraw = 0;

        // Sobe a pilha e consulta DHCP em segundo plano para exibir o IP real ja no menu
        if (poll_network_dhcp(net_ready, sock_rx, bind_rx, sock_aud, bind_aud, sock_tx)) {
            need_redraw = 1;
        }

        if (*net_ready && g_dhcp_state == 3) {
            if (peek_drain_video_udp(*sock_rx, addr_pc)) {
                need_redraw = 1;
            }
            drain_udp(*sock_aud, apkt, sizeof(apkt));

            u64 hb_interval = g_pc_discovered ? 200000ULL : 1000000ULL;
            if (*sock_tx >= 0 && (t_now - last_hb_us) >= hb_interval) {
                last_hb_us = t_now;
                u8 menu_cfg = pack_pc_cfg(profile_idx, 1, audio_enabled, pc_720p);
                send_ctrl(*sock_tx, addr_pc, 0, 128, 128, 128, 128, 0, 0, (u8)VMODE_480P, menu_cfg);
            }
        }

        int state = padGetState(0, 0);
        int now_ready = (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1);

        if (!now_ready) {
            *pad_locked = 0;
        } else if (!(*pad_locked) && (t_now - last_lock_us) >= 1000000ULL) {
            last_lock_us = t_now;
            try_lock_dualshock();
        }

        if (now_ready != pad_ready) {
            pad_ready = now_ready;
            need_redraw = 1;
        }

        if (now_ready) {
            memset(&buttons, 0, sizeof(buttons));
            if (padRead(0, 0, &buttons) != 0 && buttons.ok == 0) {
                if (((buttons.mode >> 4) & 0x0F) == 0x07) {
                    *pad_locked = 1;
                }
                u16 paddata = 0xFFFF ^ buttons.btns;
                u16 nav_mask = PAD_CROSS | PAD_START | PAD_UP | PAD_DOWN |
                               PAD_LEFT | PAD_RIGHT | PAD_L3 | PAD_R3;

                if (!released) {
                    if ((paddata & nav_mask) == 0) {
                        released = 1;
                        prev_btns = paddata;
                    }
                } else {
                    u16 pressed = paddata & (u16)(~prev_btns);
                    prev_btns = paddata;

                    if (pressed & PAD_UP) {
                        cursor = (cursor + 6) % 7;
                        need_redraw = 1;
                    } else if (pressed & PAD_DOWN) {
                        cursor = (cursor + 1) % 7;
                        need_redraw = 1;
                    } else if (pressed & PAD_LEFT) {
                        if (cursor == 0) vm_idx = (vm_idx + num_vmodes - 1) % num_vmodes;
                        else if (cursor == 1) aspect_mode = (aspect_mode + 2) % 3;
                        else if (cursor == 2) tv_size_idx = (tv_size_idx + NUM_TV_SIZES - 1) % NUM_TV_SIZES;
                        else if (cursor == 3) filter_linear = !filter_linear;
                        else if (cursor == 4) profile_idx = (profile_idx + NUM_PROFILES - 1) % NUM_PROFILES;
                        else if (cursor == 5) pc_720p = !pc_720p;
                        else if (cursor == 6) audio_enabled = !audio_enabled;
                        need_redraw = 1;
                    } else if (pressed & PAD_RIGHT) {
                        if (cursor == 0) vm_idx = (vm_idx + 1) % num_vmodes;
                        else if (cursor == 1) aspect_mode = (aspect_mode + 1) % 3;
                        else if (cursor == 2) tv_size_idx = (tv_size_idx + 1) % NUM_TV_SIZES;
                        else if (cursor == 3) filter_linear = !filter_linear;
                        else if (cursor == 4) profile_idx = (profile_idx + 1) % NUM_PROFILES;
                        else if (cursor == 5) pc_720p = !pc_720p;
                        else if (cursor == 6) audio_enabled = !audio_enabled;
                        need_redraw = 1;
                    } else if (pressed & (PAD_CROSS | PAD_START)) {
                        sleep_ms(100);
                        if (*net_ready) {
                            peek_drain_video_udp(*sock_rx, addr_pc);
                            drain_udp(*sock_aud, apkt, sizeof(apkt));
                        }
                        *vmode = (vm_idx == 0) ? VMODE_480P : (vm_idx == 1 ? VMODE_480I : VMODE_576P);
                        *aspect = aspect_mode;
                        *tv_size = tv_size_idx;
                        *filter = filter_linear;
                        *profile = profile_idx;
                        *pc720p = pc_720p;
                        *audio = audio_enabled;
                        return;
                    }
                }
            }
        }

        if (need_redraw) {
            render_menu_gs(gsGlobal, tex, cursor, vm_idx, aspect_mode, tv_size_idx,
                           filter_linear, profile_idx, pc_720p, audio_enabled, pad_ready);
        }
        sleep_ms(16);
    }
}

static void setup_screen(GSGLOBAL *gsGlobal, int video_mode, GSTEXTURE *tex, int *vram_allocated) {
    if (*vram_allocated) {
        gsKit_finish();
        dmaKit_wait(DMA_CHANNEL_GIF, 0);
    }
    gsKit_vram_clear(gsGlobal);
    *vram_allocated = 0;

#ifdef GS_MODE_DTV_576P
    if (video_mode == VMODE_576P) {
        gsGlobal->Mode = GS_MODE_DTV_576P;
        gsGlobal->Interlace = GS_NONINTERLACED;
        gsGlobal->Field = GS_FRAME;
        gsGlobal->Width = 720;
        gsGlobal->Height = 576;
    } else
#endif
    if (video_mode == VMODE_480P) {
        gsGlobal->Mode = GS_MODE_DTV_480P;
        gsGlobal->Interlace = GS_NONINTERLACED;
        gsGlobal->Field = GS_FRAME;
        gsGlobal->Width = 640;
        gsGlobal->Height = 480;
    } else {
        gsGlobal->Mode = GS_MODE_NTSC;
        gsGlobal->Interlace = GS_INTERLACED;
        gsGlobal->Field = GS_FIELD;
        gsGlobal->Width = 640;
        gsGlobal->Height = 448;
    }

    gsGlobal->PSM = GS_PSM_CT32;
    gsGlobal->PSMZ = GS_PSMZ_16S;
    gsGlobal->DoubleBuffering = GS_SETTING_OFF;
    gsGlobal->ZBuffering = GS_SETTING_OFF;
    gsGlobal->PrimAlphaEnable = GS_SETTING_OFF;

    gsKit_init_screen(gsGlobal);
    gsKit_mode_switch(gsGlobal, GS_ONESHOT);

    tex->PSM = GS_PSM_CT16;
    tex->Vram = gsKit_vram_alloc(gsGlobal,
        gsKit_texture_size(MAX_W, MAX_H, GS_PSM_CT16),
        GSKIT_ALLOC_USERBUFFER);
    *vram_allocated = 1;
}

static void draw_texture(GSGLOBAL *gsGlobal, GSTEXTURE *tex, int aspect_mode, float tv_scale) {
    float full_w = (float)gsGlobal->Width;
    float full_h = (float)gsGlobal->Height;
    float box_w = full_w * tv_scale;
    float box_h = full_h * tv_scale;

    float x0 = (full_w - box_w) * 0.5f;
    float x1 = x0 + box_w;
    float y0 = (full_h - box_h) * 0.5f;
    float y1 = y0 + box_h;

    float u0 = 0.5f;
    float u1 = (float)tex->Width - 0.5f;
    float v0 = 0.5f;
    float v1 = (float)tex->Height - 0.5f;

    if (aspect_mode == ASP_BARS && (tex->Width * 3U > tex->Height * 4U)) {
        float bar = box_h * 0.125f;
        y0 += bar;
        y1 -= bar;
    } else if (aspect_mode == ASP_CROP43 && (tex->Width * 3U > tex->Height * 4U)) {
        float target_w = (float)tex->Height * (4.0f / 3.0f);
        float crop_x = ((float)tex->Width - target_w) * 0.5f;
        if (crop_x > 0.0f) {
            u0 = crop_x + 0.5f;
            u1 = (float)tex->Width - crop_x - 0.5f;
        }
    }

    FlushCache(0);
    gsKit_texture_upload(gsGlobal, tex);
    gsKit_prim_sprite_texture(gsGlobal, tex,
        x0, y0,
        u0, v0,
        x1, y1,
        u1, v1,
        1, GS_SETREG_RGBAQ(0x80, 0x80, 0x80, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);
    gsKit_finish();
}

static void draw_diag_gs(GSGLOBAL *gsGlobal, GSTEXTURE *tex,
                         int sock_rx, int bind_rx, int sock_aud, int bind_aud,
                         int sock_tx, int pad_state, int profile_idx,
                         int pc_720p, int tv_size_idx, int audio_enabled,
                         const char *status_msg) {
    u16 c_bg     = RGB16(10, 14, 24);
    u16 c_hdr_bg = RGB16(20, 44, 88);
    u16 c_white  = RGB16(245, 248, 255);
    u16 c_cyan   = RGB16(100, 225, 255);
    u16 c_yellow = RGB16(255, 220, 90);
    u16 c_green  = RGB16(110, 245, 145);

    link_status = check_eth_link();
    fb_clear(c_bg);
    fb_fill_rect(12, 8, MAX_W - 24, 58, c_hdr_bg);

    char line[96];
    fb_draw_str(0, 0, "==========================================================================", c_cyan, c_hdr_bg, 0);
    fb_draw_str(0, 1, "               PCPS2STREAM BY DASHJEEP (v8.6 DHCP-MENU)                   ", c_white, c_hdr_bg, 0);
    fb_draw_str(0, 2, "==========================================================================", c_cyan, c_hdr_bg, 0);

    snprintf(line, sizeof(line), "  PS2: %s (%s) -> PC: %s", g_ps2_ip_str, g_dhcp_tag, g_pc_ip_str);
    fb_draw_str(0, 3, line, c_yellow, c_bg, 0);

    snprintf(line, sizeof(line), "  %s | Bcast: %s", status_msg, g_bcast_ip_str);
    fb_draw_str(0, 4, line, c_cyan, c_bg, 0);

    snprintf(line, sizeof(line), "  IRX sd:%d aud:%d/%d d9:%d/%d nm:%d/%d sm:%d/%d",
             mod_id_libsd, mod_id_aud, mod_ret_aud, mod_id_dev9, mod_ret_dev9,
             mod_id_netman, mod_ret_netman, mod_id_smap, mod_ret_smap);
    fb_draw_str(0, 5, line, c_white, c_bg, 0);

    snprintf(line, sizeof(line), "  AudHW:%d(i=%d,f=%d) %s 12kHz Link:%d Pad:%d",
             audio_ok, diag_aud_init, diag_aud_fmt,
             audio_enabled ? "ON " : "OFF", link_status, pad_state);
    fb_draw_str(0, 6, line, c_white, c_bg, 0);

    snprintf(line, sizeof(line), "  SockRX:%d(b=%d) AUD:%d(b=%d) TX:%d(b=%d,bc=%d)",
             sock_rx, bind_rx, sock_aud, bind_aud, sock_tx, diag_tx_bind, diag_bcast_opt);
    fb_draw_str(0, 7, line, c_white, c_bg, 0);

    snprintf(line, sizeof(line), "  nm:%d ip:%d cfg:%d/%d | Perf:%d PC:%s TV:%d",
             diag_netman_ret, diag_net_init_ret, diag_cfg_get, diag_cfg_set,
             profile_idx, pc_720p ? "720p " : "1080p", tv_size_idx);
    fb_draw_str(0, 8, line, c_cyan, c_bg, 0);

    snprintf(line, sizeof(line), "  CTRL_TX : %-6lu sendto=%d err=%d (%s)",
             (unsigned long)diag_ctrl_tx, diag_ctrl_last, diag_ctrl_errno,
             g_pc_discovered ? "UNICAST" : "BCAST");
    fb_draw_str(0, 10, line, c_green, c_bg, 0);

    snprintf(line, sizeof(line), "  VID_RX  : %-8lu  PS2J_OK: %-8lu",
             (unsigned long)diag_vid_rx, (unsigned long)diag_vid_ok);
    fb_draw_str(0, 11, line, c_green, c_bg, 0);

    snprintf(line, sizeof(line), "  VID_LAST: len=%-4d  magic=0x%08lX",
             diag_last_vid_len, (unsigned long)diag_last_vid_magic);
    fb_draw_str(0, 12, line, c_white, c_bg, 0);

    snprintf(line, sizeof(line), "  FRAMES  : ok=%-6lu  dec_err=%-6lu",
             (unsigned long)diag_vid_frames_done, (unsigned long)diag_dec_err);
    fb_draw_str(0, 13, line, c_white, c_bg, 0);

    snprintf(line, sizeof(line), "  AUD_RX  : %-8lu  PS2A_OK: %-8lu",
             (unsigned long)diag_aud_rx, (unsigned long)diag_aud_ok);
    fb_draw_str(0, 14, line, c_white, c_bg, 0);

    fb_draw_str(0, 17, "  server.py: use 0.0.0.0 ou o IP PS2 acima | L3+R3+START: menu", c_yellow, c_bg, 0);

    present_ui_buffer(gsGlobal, tex);
}

int main(int argc, char *argv[]) {
    init_iop();
    sleep_ms(50);

    // Inicializa audsrv UMA unica vez no boot em mudo (evita travar ao mexer no menu/L1)
    init_audio();

    padInit(0);
    padPortOpen(0, 0, padBuf);
    int pad_locked = 0;

    // Config padrao: 480p, STRETCH, 100%, SUAVE, HD-LITE, 1280x720, Audio OFF
    int video_mode = VMODE_480P;
    int aspect_mode = ASP_STRETCH;
    int tv_size_idx = 0;
    int filter_linear = 1;
    int profile_idx = 2; // HD-LITE
    int pc_720p = 1;
    int audio_enabled = 0;

    int net_ready = 0;
    int vram_allocated = 0;
    int last_video_mode = video_mode;

    int sock_rx = -1, bind_rx = -1;
    int sock_aud = -1, bind_aud = -1;
    int sock_tx = -1;
    struct sockaddr_in addr_pc;
    memset(&addr_pc, 0, sizeof(addr_pc));

    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);
    GSGLOBAL *gsGlobal = gsKit_init_global();

    GSTEXTURE tex;
    memset(&tex, 0, sizeof(GSTEXTURE));
    tex.PSM = GS_PSM_CT16;
    tex.Mem = (u32 *)tex_ct16_buf;

    setup_screen(gsGlobal, video_mode, &tex, &vram_allocated);

    struct padButtonStatus buttons;

    while (1) {
        ask_startup_menu(gsGlobal, &tex, &pad_locked, &video_mode, &aspect_mode,
                         &tv_size_idx, &filter_linear, &profile_idx, &pc_720p,
                         &audio_enabled, &net_ready, &sock_tx, &bind_rx,
                         &sock_rx, &sock_aud, &bind_aud, &addr_pc);

        if (video_mode != last_video_mode) {
            setup_screen(gsGlobal, video_mode, &tex, &vram_allocated);
            last_video_mode = video_mode;
        }

        float tv_scale = TV_SIZE_SCALES[tv_size_idx];
        u8 cfg_byte = pack_pc_cfg(profile_idx, 0, audio_enabled, pc_720p);

        if (net_ready) {
            peek_drain_video_udp(sock_rx, &addr_pc);
            drain_udp(sock_aud, apkt, sizeof(apkt));
        }

        set_audio_active(audio_enabled);

        diag_vid_rx = 0;
        diag_vid_ok = 0;
        diag_vid_frames_done = 0;
        diag_dec_err = 0;
        diag_last_vid_len = 0;
        diag_last_vid_magic = 0;
        diag_aud_rx = 0;
        diag_aud_ok = 0;

        if (net_ready && g_dhcp_state == 3) {
            send_ctrl(sock_tx, &addr_pc, 0, 128, 128, 128, 128, 0, 0, (u8)video_mode, cfg_byte);
        }

        const char *init_msg = (g_dhcp_state != 3) ? "Aguardando IP via DHCP..."
                             : (g_pc_discovered ? "Conectando ao PC..." : "Buscando PC na LAN...");
        draw_diag_gs(gsGlobal, &tex, sock_rx, bind_rx, sock_aud, bind_aud,
                     sock_tx, padGetState(0, 0), profile_idx, pc_720p,
                     tv_size_idx, audio_enabled, init_msg);

        int got_first_frame = 0;
        int has_asm = 0;
        u16 asm_frame = 0;
        u8 asm_total = 0;
        u8 asm_count = 0;
        u16 asm_last_len = 0;

        int has_ready = 0;
        u32 ready_bytes = 0;

        int prev_toggle_vid = 0;
        int prev_toggle_flt = 0;
        int prev_toggle_asp = 0;
        int prev_toggle_mute = 0;
        u32 idle_ticks = 0;
        u32 diag_ticks = 0;

        u64 session_start_us = now_us();
        u64 stat_start_us = session_start_us;
        u64 last_ctrl_us = session_start_us;
        u64 last_diag_us = session_start_us;
        u64 last_lock_us = session_start_us;
        u64 last_vid_rx_us = session_start_us;
        u32 stat_frames = 0;
        u64 stat_dec_us = 0;
        u16 cur_fps_x10 = 0;
        u16 cur_dec_ms = 0;

        while (1) {
            // Se iniciou antes do DHCP concluir, segue tentando ate pegar IP
            if (!got_first_frame) {
                poll_network_dhcp(&net_ready, &sock_rx, &bind_rx, &sock_aud, &bind_aud, &sock_tx);
            }

            if (net_ready && g_dhcp_state == 3 && sock_readable(sock_rx, 2000)) {
                int vguard = 0;
                while (vguard++ < 64) {
                    struct sockaddr_in src_addr;
                    socklen_t src_len = sizeof(src_addr);
                    memset(&src_addr, 0, sizeof(src_addr));

                    int n = recvfrom(sock_rx, &vpkt, sizeof(vpkt), RECV_FLAGS,
                                     (struct sockaddr *)&src_addr, &src_len);
                    if (n <= 0) {
                        break;
                    }
                    diag_vid_rx++;
                    diag_last_vid_len = n;
                    if (n >= 4) {
                        memcpy(&diag_last_vid_magic, &vpkt.magic, 4);
                    }

                    if (n >= VIDEO_HDR_SIZE &&
                        vpkt.magic == MAGIC_VIDEO_JPG &&
                        vpkt.total_pkts > 0 && vpkt.total_pkts <= MAX_CHUNKS &&
                        vpkt.pkt_idx < vpkt.total_pkts &&
                        vpkt.payload_len > 0 && vpkt.payload_len <= CHUNK_SIZE &&
                        n == (int)(VIDEO_HDR_SIZE + vpkt.payload_len)) {

                        diag_vid_ok++;
                        last_vid_rx_us = now_us();
                        lock_pc_ip(src_addr.sin_addr.s_addr, &addr_pc);

                        int accept = 1;
                        if (!has_asm) {
                            asm_frame = vpkt.frame_id;
                            asm_total = vpkt.total_pkts;
                            asm_count = 0;
                            asm_last_len = 0;
                            memset(got_mask, 0, asm_total);
                            has_asm = 1;
                        } else if (vpkt.frame_id != asm_frame) {
                            short diff = (short)(vpkt.frame_id - asm_frame);
                            if (diff < 0 && diff > -1000) {
                                accept = 0;
                            } else {
                                asm_frame = vpkt.frame_id;
                                asm_total = vpkt.total_pkts;
                                asm_count = 0;
                                asm_last_len = 0;
                                memset(got_mask, 0, asm_total);
                            }
                        }

                        if (accept && vpkt.total_pkts == asm_total && !got_mask[vpkt.pkt_idx]) {
                            if (vpkt.pkt_idx < asm_total - 1 && vpkt.payload_len != CHUNK_SIZE) {
                                accept = 0;
                            }
                        } else {
                            accept = 0;
                        }

                        if (accept) {
                            u32 off = (u32)vpkt.pkt_idx * CHUNK_SIZE;
                            memcpy(jpg_asm + off, vpkt.payload, vpkt.payload_len);
                            got_mask[vpkt.pkt_idx] = 1;
                            asm_count++;
                            if (vpkt.pkt_idx == asm_total - 1) {
                                asm_last_len = vpkt.payload_len;
                            }

                            if (asm_count == asm_total && asm_last_len > 0) {
                                u32 total_bytes = ((u32)(asm_total - 1) * CHUNK_SIZE) + asm_last_len;
                                if (total_bytes <= MAX_JPEG_BYTES) {
                                    u8 *tmp = jpg_ready;
                                    jpg_ready = jpg_asm;
                                    jpg_asm = tmp;
                                    ready_bytes = total_bytes;
                                    has_ready = 1;
                                    diag_vid_frames_done++;
                                }
                                has_asm = 0;
                                asm_count = 0;
                            }
                        }
                    }

                    if (!sock_readable(sock_rx, 0)) {
                        break;
                    }
                }
            } else {
                idle_ticks++;
                if (!net_ready || g_dhcp_state != 3) {
                    sleep_ms(20);
                }
            }

            if (net_ready && g_dhcp_state == 3) {
                pump_audio(sock_aud, got_first_frame && audio_enabled);
            }

            int drew = 0;
            if (has_ready) {
                has_ready = 0;
                idle_ticks = 0;

                u64 t0 = now_us();
                int jw = 0, jh = 0;
                int ok = decode_jpeg_to_ct16(jpg_ready, ready_bytes, tex_ct16_buf, &jw, &jh);

                if (net_ready && g_dhcp_state == 3) {
                    pump_audio(sock_aud, got_first_frame && audio_enabled);
                }

                if (ok && jw > 0 && jw <= MAX_W && jh > 0 && jh <= MAX_H) {
                    if (!got_first_frame) {
                        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x00, 0x00, 0x80, 0x00));
                        gsKit_queue_exec(gsGlobal);
                        gsKit_finish();
                        got_first_frame = 1;
                    }

                    tex.Mem = (u32 *)tex_ct16_buf;
                    tex.Width = (u32)jw;
                    tex.Height = (u32)jh;
                    tex.TBW = (u32)((jw + 63) / 64);
                    tex.PSM = GS_PSM_CT16;
                    tex.Filter = filter_linear ? GS_FILTER_LINEAR : GS_FILTER_NEAREST;

                    draw_texture(gsGlobal, &tex, aspect_mode, tv_scale);

                    drew = 1;
                    u64 t1 = now_us();
                    if (t1 >= t0 && (t1 - t0) < 5000000ULL) {
                        stat_dec_us += (t1 - t0);
                    }
                    stat_frames++;
                } else {
                    diag_dec_err++;
                }
            }

            u64 t_now = now_us();

            // Tolerancia de 6s sem PS2J antes de voltar a anunciar (evita cair em broadcast no Wi-Fi)
            if (g_pc_discovered && t_now >= last_vid_rx_us && (t_now - last_vid_rx_us) >= 6000000ULL) {
                clear_pc_ip();
                last_vid_rx_us = t_now;
            }

            if (t_now >= stat_start_us && (t_now - stat_start_us) >= 1000000ULL) {
                u64 dt = t_now - stat_start_us;
                cur_fps_x10 = (u16)((stat_frames * 10000000ULL) / dt);
                cur_dec_ms = stat_frames > 0 ? (u16)((stat_dec_us / stat_frames) / 1000ULL) : 0;
                stat_start_us = t_now;
                stat_frames = 0;
                stat_dec_us = 0;
            }

            int pad_state = padGetState(0, 0);
            int pad_online = (pad_state == PAD_STATE_STABLE || pad_state == PAD_STATE_FINDCTP1);

            if (!pad_online) {
                pad_locked = 0;
            } else if (!pad_locked && (t_now - last_lock_us) >= 1000000ULL) {
                last_lock_us = t_now;
                try_lock_dualshock();
            }

            int send_now = 0;
            if (net_ready && g_dhcp_state == 3) {
                if (got_first_frame && g_pc_discovered) {
                    send_now = drew ||
                               (t_now >= last_ctrl_us && (t_now - last_ctrl_us) >= 16000ULL) ||
                               (idle_ticks >= 16);
                } else {
                    u64 interval = g_pc_discovered ? 250000ULL : 1000000ULL;
                    send_now = (t_now >= last_ctrl_us && (t_now - last_ctrl_us) >= interval);
                }
            }
            if (idle_ticks >= 16) {
                idle_ticks = 0;
            }

            int pad_valid = 0;
            if (pad_online) {
                memset(&buttons, 0, sizeof(buttons));
                if (padRead(0, 0, &buttons) != 0 && buttons.ok == 0) {
                    pad_valid = 1;
                    if (((buttons.mode >> 4) & 0x0F) == 0x07) {
                        pad_locked = 1;
                    }
                    u16 paddata = 0xFFFF ^ buttons.btns;

                    // Volta ao menu de configuracoes no proprio gsKit sem travar (trava 500ms)
                    if ((t_now >= session_start_us && (t_now - session_start_us) >= 500000ULL) &&
                        (paddata & PAD_L3) && (paddata & PAD_R3) && (paddata & PAD_START)) {
                        if (net_ready && g_dhcp_state == 3) {
                            u8 menu_cfg = pack_pc_cfg(profile_idx, 1, audio_enabled, pc_720p);
                            for (int k = 0; k < 3; k++) {
                                send_ctrl(sock_tx, &addr_pc, 0, 128, 128, 128, 128,
                                          0, 0, (u8)video_mode, menu_cfg);
                                sleep_ms(10);
                            }
                        }
                        break;
                    }

                    if (got_first_frame) {
                        int tv_now = ((paddata & PAD_SELECT) && (paddata & PAD_L3));
                        if (tv_now && !prev_toggle_vid) {
                            video_mode = (video_mode == VMODE_480I) ? VMODE_480P : VMODE_480I;
                            setup_screen(gsGlobal, video_mode, &tex, &vram_allocated);
                            last_video_mode = video_mode;
                            gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x00, 0x00, 0x80, 0x00));
                            gsKit_queue_exec(gsGlobal);
                            gsKit_finish();
                            draw_texture(gsGlobal, &tex, aspect_mode, tv_scale);
                        }
                        prev_toggle_vid = tv_now;

                        int tf_now = ((paddata & PAD_SELECT) && (paddata & PAD_R3));
                        if (tf_now && !prev_toggle_flt) {
                            filter_linear = !filter_linear;
                            tex.Filter = filter_linear ? GS_FILTER_LINEAR : GS_FILTER_NEAREST;
                            draw_texture(gsGlobal, &tex, aspect_mode, tv_scale);
                        }
                        prev_toggle_flt = tf_now;

                        int ta_now = ((paddata & PAD_SELECT) && (paddata & PAD_R1));
                        if (ta_now && !prev_toggle_asp) {
                            aspect_mode = (aspect_mode + 1) % 3;
                            gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x00, 0x00, 0x80, 0x00));
                            gsKit_queue_exec(gsGlobal);
                            gsKit_finish();
                            draw_texture(gsGlobal, &tex, aspect_mode, tv_scale);
                        }
                        prev_toggle_asp = ta_now;

                        int tm_now = ((paddata & PAD_SELECT) && (paddata & PAD_L1));
                        if (tm_now && !prev_toggle_mute) {
                            audio_enabled = !audio_enabled;
                            if (net_ready) {
                                drain_udp(sock_aud, apkt, sizeof(apkt));
                            }
                            set_audio_active(audio_enabled);
                            cfg_byte = pack_pc_cfg(profile_idx, 0, audio_enabled, pc_720p);
                        }
                        prev_toggle_mute = tm_now;
                    }

                    if (send_now) {
                        u8 lx, ly, rx, ry;
                        sanitize_axes(&buttons, &lx, &ly, &rx, &ry);
                        last_ctrl_us = t_now;
                        send_ctrl(sock_tx, &addr_pc, paddata,
                                  lx, ly, rx, ry,
                                  cur_fps_x10, cur_dec_ms, (u8)video_mode, cfg_byte);
                    }
                }
            }

            if (!pad_valid && send_now) {
                last_ctrl_us = t_now;
                send_ctrl(sock_tx, &addr_pc, 0, 128, 128, 128, 128,
                          cur_fps_x10, cur_dec_ms, (u8)video_mode, cfg_byte);
            }

            if (!got_first_frame) {
                diag_ticks++;
                if ((t_now >= last_diag_us && (t_now - last_diag_us) >= 300000ULL) || diag_ticks >= 140) {
                    last_diag_us = t_now;
                    diag_ticks = 0;
                    const char *msg = (g_dhcp_state != 3) ? "Aguardando IP via DHCP..."
                                    : (g_pc_discovered ? "Conectando ao PC..." : "Buscando PC na LAN...");
                    draw_diag_gs(gsGlobal, &tex, sock_rx, bind_rx, sock_aud, bind_aud,
                                 sock_tx, pad_state, profile_idx, pc_720p,
                                 tv_size_idx, audio_enabled, msg);
                }
            }
        }

        // Silencia audio e sincroniza o GS antes de voltar ao menu
        set_audio_active(0);
        gsKit_finish();
        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x00, 0x00, 0x80, 0x00));
        gsKit_queue_exec(gsGlobal);
        gsKit_finish();
        sleep_ms(60);
    }

    return 0;
}
