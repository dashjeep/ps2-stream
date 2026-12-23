#include <tamtypes.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <iopheap.h>
#include <iopcontrol.h>
#include <sbv_patches.h>
#include <stdio.h>
#include <string.h>
#include <malloc.h>
#include <sys/time.h>
#include <libpad.h>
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

// Fase 2: 512x288 comprimido em BC1 4x4 (73.728 bytes/frame max, 4x mais pixels)
#define STREAM_W          512
#define STREAM_H          288
#define TEX_ALLOC_H       512 // Potencia de 2 para alinhamento seguro no GS
#define TEX_MEM_BYTES     (STREAM_W * TEX_ALLOC_H * 2) // 524.288 bytes

#define BLOCKS_X          (STREAM_W / 4)  // 128 blocos de 4x4 por faixa
#define STRIPS            (STREAM_H / 4)  // 72 faixas de 4 linhas
#define CHUNK_SIZE        (BLOCKS_X * 8)  // 1.024 bytes por pacote UDP

#define PS2_IP            "192.168.1.180"
#define PS2_MASK          "255.255.255.0"
#define PS2_GW            "192.168.1.1"
#define PC_IP             "192.168.1.150"

#define VIDEO_PORT        5555
#define CTRL_PORT         5556

#define MAGIC_VIDEO_BC1   0x50533257 // "PS2W" (BC1 v2)
#define MAGIC_CTRL        0x50533243 // "PS2C"
#define FLAG_END_OF_FRAME 0x01

typedef struct __attribute__((packed)) {
    u32 magic;
    u16 frame_id;
    u8  pkt_idx;
    u8  flags;
    u8  payload[CHUNK_SIZE];
} VideoPacket;

typedef struct __attribute__((packed)) {
    u32 magic;
    u16 buttons;
    u8  ljoy_h;
    u8  ljoy_v;
    u8  rjoy_h;
    u8  rjoy_v;
    u8  reserved[6];
} CtrlPacket;

static char padBuf[256] __attribute__((aligned(64)));
static u8 lerp13[32][32];

static void init_lerp13(void) {
    for (int a = 0; a < 32; a++) {
        for (int b = 0; b < 32; b++) {
            lerp13[a][b] = (u8)((2 * a + b + 1) / 3);
        }
    }
}

static u32 parse_ipv4(const char *s) {
    u32 out = 0, val = 0;
    int shift = 0;
    while (1) {
        if (*s >= '0' && *s <= '9') {
            val = val * 10 + (u32)(*s - '0');
        } else if (*s == '.' || *s == '\0') {
            if (shift < 32) {
                out |= (val & 0xFF) << shift;
            }
            val = 0;
            shift += 8;
            if (*s == '\0' || shift >= 32) {
                break;
            }
        }
        s++;
    }
    return out;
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

    int ret;
    SifExecModuleBuffer(ps2dev9_irx, size_ps2dev9_irx, 0, NULL, &ret);
    SifExecModuleBuffer(netman_irx, size_netman_irx, 0, NULL, &ret);
    SifExecModuleBuffer(smap_irx, size_smap_irx, 0, NULL, &ret);
}

static void init_network(void) {
    struct ip4_addr ip, nm, gw;
    ip.addr = parse_ipv4(PS2_IP);
    nm.addr = parse_ipv4(PS2_MASK);
    gw.addr = parse_ipv4(PS2_GW);

    ps2ipInit(&ip, &nm, &gw);
}

static int try_lock_dualshock(void) {
    int state = padGetState(0, 0);
    if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
        padSetMainMode(0, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
        return 1;
    }
    return 0;
}

static void send_ctrl(int sock_tx, const struct sockaddr_in *addr_pc,
                      u16 btns, u8 lx, u8 ly, u8 rx, u8 ry) {
    CtrlPacket cpkt;
    memset(&cpkt, 0, sizeof(cpkt));
    cpkt.magic = MAGIC_CTRL;
    cpkt.buttons = btns;
    cpkt.ljoy_h = lx;
    cpkt.ljoy_v = ly;
    cpkt.rjoy_h = rx;
    cpkt.rjoy_v = ry;
    sendto(sock_tx, &cpkt, sizeof(cpkt), 0,
           (const struct sockaddr *)addr_pc, sizeof(*addr_pc));
}

static void decode_bc1_strip(u8 strip_idx, const u8 *payload, u16 *frame_buf) {
    if (strip_idx >= STRIPS) return;

    u16 *row0 = frame_buf + ((u32)strip_idx * 4U * STREAM_W);
    u16 *row1 = row0 + STREAM_W;
    u16 *row2 = row1 + STREAM_W;
    u16 *row3 = row2 + STREAM_W;

    for (int bx = 0; bx < BLOCKS_X; bx++) {
        const u8 *src = payload + (bx * 8);
        u16 c0 = (u16)src[0] | ((u16)src[1] << 8);
        u16 c1 = (u16)src[2] | ((u16)src[3] << 8);
        int x = bx * 4;

        u16 *d0 = row0 + x;
        u16 *d1 = row1 + x;
        u16 *d2 = row2 + x;
        u16 *d3 = row3 + x;

        if (c0 == c1) {
            d0[0] = c0; d0[1] = c0; d0[2] = c0; d0[3] = c0;
            d1[0] = c0; d1[1] = c0; d1[2] = c0; d1[3] = c0;
            d2[0] = c0; d2[1] = c0; d2[2] = c0; d2[3] = c0;
            d3[0] = c0; d3[1] = c0; d3[2] = c0; d3[3] = c0;
            continue;
        }

        u32 r0 = c0 & 31U;
        u32 g0 = (c0 >> 5) & 31U;
        u32 b0 = (c0 >> 10) & 31U;

        u32 r1 = c1 & 31U;
        u32 g1 = (c1 >> 5) & 31U;
        u32 b1 = (c1 >> 10) & 31U;

        u16 pal[4];
        pal[0] = c0;
        pal[1] = c1;
        pal[2] = (u16)(0x8000U |
                       ((u32)lerp13[b0][b1] << 10) |
                       ((u32)lerp13[g0][g1] << 5) |
                       (u32)lerp13[r0][r1]);
        pal[3] = (u16)(0x8000U |
                       ((u32)lerp13[b1][b0] << 10) |
                       ((u32)lerp13[g1][g0] << 5) |
                       (u32)lerp13[r1][r0]);

        u32 bits = (u32)src[4] |
                   ((u32)src[5] << 8) |
                   ((u32)src[6] << 16) |
                   ((u32)src[7] << 24);

        d0[0] = pal[bits & 3U];
        d0[1] = pal[(bits >> 2) & 3U];
        d0[2] = pal[(bits >> 4) & 3U];
        d0[3] = pal[(bits >> 6) & 3U];
        bits >>= 8;

        d1[0] = pal[bits & 3U];
        d1[1] = pal[(bits >> 2) & 3U];
        d1[2] = pal[(bits >> 4) & 3U];
        d1[3] = pal[(bits >> 6) & 3U];
        bits >>= 8;

        d2[0] = pal[bits & 3U];
        d2[1] = pal[(bits >> 2) & 3U];
        d2[2] = pal[(bits >> 4) & 3U];
        d2[3] = pal[(bits >> 6) & 3U];
        bits >>= 8;

        d3[0] = pal[bits & 3U];
        d3[1] = pal[(bits >> 2) & 3U];
        d3[2] = pal[(bits >> 4) & 3U];
        d3[3] = pal[(bits >> 6) & 3U];
    }
}

int main(int argc, char *argv[]) {
    init_lerp13();
    init_iop();

    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);

    GSGLOBAL *gsGlobal = gsKit_init_global();
    gsGlobal->Mode = GS_MODE_NTSC;
    gsGlobal->Interlace = GS_INTERLACED;
    gsGlobal->Field = GS_FIELD;
    gsGlobal->Width = 640;
    gsGlobal->Height = 448;
    gsGlobal->PSM = GS_PSM_CT16S;
    gsGlobal->PSMZ = GS_PSMZ_16S;
    gsGlobal->DoubleBuffering = GS_SETTING_OFF;
    gsGlobal->ZBuffering = GS_SETTING_OFF;

    gsKit_init_screen(gsGlobal);
    gsKit_mode_switch(gsGlobal, GS_ONESHOT);

    // Azul escuro = subindo rede e controle
    gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x20, 0x60, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);

    init_network();

    padInit(0);
    padPortOpen(0, 0, padBuf);
    int pad_locked = try_lock_dualshock();

    GSTEXTURE tex;
    memset(&tex, 0, sizeof(GSTEXTURE));
    tex.Width = STREAM_W;
    tex.Height = STREAM_H;
    tex.PSM = GS_PSM_CT16S;
    tex.Filter = GS_FILTER_LINEAR;
    tex.Mem = (u32 *)memalign(128, TEX_MEM_BYTES);
    if (!tex.Mem) {
        // Vermelho = falha ao alocar buffer de imagem
        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x80, 0x00, 0x00, 0x80, 0x00));
        gsKit_queue_exec(gsGlobal);
        while (1) {};
    }
    memset(tex.Mem, 0, TEX_MEM_BYTES);
    tex.Vram = gsKit_vram_alloc(gsGlobal,
        gsKit_texture_size(tex.Width, tex.Height, tex.PSM),
        GSKIT_ALLOC_USERBUFFER);

    int sock_rx = socket(AF_INET, SOCK_DGRAM, 0);
#if defined(SOL_SOCKET) && defined(SO_RCVBUF)
    int rcvbuf = 131072;
    setsockopt(sock_rx, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
#endif
    struct sockaddr_in addr_rx;
    memset(&addr_rx, 0, sizeof(addr_rx));
    addr_rx.sin_family = AF_INET;
    addr_rx.sin_port = htons(VIDEO_PORT);
    addr_rx.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock_rx, (struct sockaddr *)&addr_rx, sizeof(addr_rx));

    int sock_tx = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in addr_pc;
    memset(&addr_pc, 0, sizeof(addr_pc));
    addr_pc.sin_family = AF_INET;
    addr_pc.sin_port = htons(CTRL_PORT);
    addr_pc.sin_addr.s_addr = parse_ipv4(PC_IP);

    // Amarelo = PS2 pronto em 192.168.1.180 (Fase 2 BC1), aguardando server.py
    gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x70, 0x55, 0x00, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);

    static VideoPacket vpkt __attribute__((aligned(16)));
    struct padButtonStatus buttons;
    u16 *frame_buf = (u16 *)tex.Mem;

    int got_first_frame = 0;
    int has_cur_frame = 0;
    u16 cur_frame = 0;
    int dirty_any = 0;
    u32 idle_ticks = 0;

    while (1) {
        int updated = 0;
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(sock_rx, &rfds);
        struct timeval wait_tv = {0, 2000}; // 2 ms max

        if (select(sock_rx + 1, &rfds, NULL, NULL, &wait_tv) > 0) {
            while (1) {
                int n = recvfrom(sock_rx, &vpkt, sizeof(vpkt), 0, NULL, NULL);
                if (n == (int)sizeof(VideoPacket) &&
                    vpkt.magic == MAGIC_VIDEO_BC1 &&
                    vpkt.pkt_idx < STRIPS) {
                    if (!has_cur_frame) {
                        cur_frame = vpkt.frame_id;
                        has_cur_frame = 1;
                    } else if (vpkt.frame_id != cur_frame) {
                        if (dirty_any) {
                            updated = 1; // Desenha mesmo se pacote final anterior se perdeu
                        }
                        cur_frame = vpkt.frame_id;
                        dirty_any = 0;
                    }

                    decode_bc1_strip(vpkt.pkt_idx, vpkt.payload, frame_buf);
                    dirty_any = 1;
                    got_first_frame = 1;

                    if (vpkt.flags & FLAG_END_OF_FRAME) {
                        updated = 1;
                        dirty_any = 0;
                    }
                }

                fd_set peek;
                FD_ZERO(&peek);
                FD_SET(sock_rx, &peek);
                struct timeval zero = {0, 0};
                if (select(sock_rx + 1, &peek, NULL, NULL, &zero) <= 0) {
                    break;
                }
            }
        } else {
            idle_ticks++;
        }

        // Upload imediato para o GS sem bloquear em VSync (menor atraso possivel)
        if (updated) {
            idle_ticks = 0;
            FlushCache(0);
            gsKit_texture_upload(gsGlobal, &tex);
            gsKit_prim_sprite_texture(gsGlobal, &tex,
                0.0f, 0.0f,
                0.5f, 0.5f,
                (float)gsGlobal->Width, (float)gsGlobal->Height,
                (float)tex.Width - 0.5f, (float)tex.Height - 0.5f,
                1, GS_SETREG_RGBAQ(0x80, 0x80, 0x80, 0x80, 0x00));
            gsKit_queue_exec(gsGlobal);
        }

        if (!pad_locked && (idle_ticks % 200 == 0)) {
            pad_locked = try_lock_dualshock();
        }

        // Controle em ~60 Hz: envia em todo frame desenhado ou a cada ~16 ms se ocioso
        int send_now = updated || (idle_ticks > 0 && (idle_ticks % 8 == 0));
        int state = padGetState(0, 0);
        if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
            if (padRead(0, 0, &buttons) != 0) {
                u16 paddata = 0xFFFF ^ buttons.btns;

                // Atalho L3 + R3 + START encerra o app
                if ((paddata & PAD_L3) && (paddata & PAD_R3) && (paddata & PAD_START)) {
                    break;
                }

                if (send_now) {
                    send_ctrl(sock_tx, &addr_pc, paddata,
                              buttons.ljoy_h, buttons.ljoy_v,
                              buttons.rjoy_h, buttons.rjoy_v);
                }
            }
        } else if (!got_first_frame && send_now) {
            send_ctrl(sock_tx, &addr_pc, 0, 128, 128, 128, 128);
        }
    }

    free(tex.Mem);
    lwip_close(sock_rx);
    lwip_close(sock_tx);
    ps2ipDeinit();
    NetManDeinit();
    SifExitRpc();
    return 0;
}
