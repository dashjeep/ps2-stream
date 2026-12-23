#include <tamtypes.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <iopheap.h>
#include <iopcontrol.h>
#include <sbv_patches.h>
#include <debug.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include <sys/time.h>
#include <libpad.h>
#include <netman.h>
#include <ps2ip.h>
#include <gsKit.h>
#include <dmaKit.h>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#define STBI_NO_FAILURE_STRINGS
#include "stb_image.h"

extern unsigned char ps2dev9_irx[];
extern unsigned int size_ps2dev9_irx;
extern unsigned char netman_irx[];
extern unsigned int size_netman_irx;
extern unsigned char smap_irx[];
extern unsigned int size_smap_irx;

// Fase 4: Menu inicial Progressive Scan + JPEG dinamico ate 640x360 (CT32)
#define MAX_W             640
#define MAX_H             360
#define TEX_ALLOC_H       512 // Margem segura em RAM para uploads do GS
#define TEX_MEM_BYTES     (MAX_W * TEX_ALLOC_H * 4)

#define CHUNK_SIZE        1400
#define MAX_CHUNKS        250
#define MAX_JPEG_BYTES    (MAX_CHUNKS * CHUNK_SIZE)

#define PS2_IP            "192.168.1.180"
#define PS2_MASK          "255.255.255.0"
#define PS2_GW            "192.168.1.1"
#define PC_IP             "192.168.1.150"

#define VIDEO_PORT        5555
#define CTRL_PORT         5556

#define MAGIC_VIDEO_JPG   0x5053324A // "PS2J"
#define MAGIC_CTRL        0x50533243 // "PS2C"
#define VIDEO_HDR_SIZE    12

#define VMODE_480I        0
#define VMODE_480P        1
#define VMODE_576P        2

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
    u8  video_mode; // 0 = 480i, 1 = 480p, 2 = 576p
    u8  reserved;
} CtrlPacket;

static char padBuf[256] __attribute__((aligned(64)));
static VideoPacket vpkt __attribute__((aligned(16)));
static u8 jpg_asm[MAX_JPEG_BYTES] __attribute__((aligned(16)));
static u8 jpg_ready[MAX_JPEG_BYTES] __attribute__((aligned(16)));
static u8 got_mask[MAX_CHUNKS];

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

static int ask_video_mode(int *pad_locked) {
    struct padButtonStatus buttons;
    int released = 0;

    init_scr();
    scr_clear();
    scr_setXY(2, 2);
    scr_printf("==============================================\n");
    scr_printf("          PStream PS2 - Fase 4 (JPEG)         \n");
    scr_printf("==============================================\n\n");
    scr_printf("  IP do PS2: %s   ->   PC: %s\n\n", PS2_IP, PC_IP);
    scr_printf("  Ativar Progressive Scan?\n\n");
    scr_printf("    [ X ] SIM  - 480p progressivo (mais nitido)\n");
    scr_printf("    [ O ] NAO  - 480i padrao (mais compativel)\n");
#ifdef GS_MODE_DTV_576P
    scr_printf("    [^ ] 576p  - PAL progressivo (experimental)\n");
#endif
    scr_printf("\n  Atalhos durante o streaming:\n");
    scr_printf("    SELECT + L3     : Alternar 480p / 480i\n");
    scr_printf("    SELECT + R3     : Filtro Suave / Nitido\n");
    scr_printf("    SELECT + R1     : Tela Cheia / Barras 4:3\n");
    scr_printf("    L3 + R3 + START : Sair do aplicativo\n\n");
    scr_printf("  Aguardando controle na Porta 1...\n");

    sleep_ms(300);

    int status_printed = 0;
    while (1) {
        if (!(*pad_locked)) {
            *pad_locked = try_lock_dualshock();
        }

        int state = padGetState(0, 0);
        if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
            if (!status_printed) {
                scr_setXY(2, 19);
                scr_printf("  Controle pronto! Pressione sua escolha...  \n");
                status_printed = 1;
            }

            if (padRead(0, 0, &buttons) != 0) {
                u16 paddata = 0xFFFF ^ buttons.btns;
                u16 choice_mask = PAD_CROSS | PAD_CIRCLE | PAD_TRIANGLE;

                // Garante que o botao usado para abrir o ELF ja foi solto
                if (!released) {
                    if ((paddata & choice_mask) == 0) {
                        released = 1;
                    }
                } else {
                    if (paddata & PAD_CROSS) {
                        scr_setXY(2, 21);
                        scr_printf("  Iniciando em 480p (Progressive Scan)...    \n");
                        sleep_ms(200);
                        return VMODE_480P;
                    }
                    if (paddata & PAD_CIRCLE) {
                        scr_setXY(2, 21);
                        scr_printf("  Iniciando em 480i (padrao)...              \n");
                        sleep_ms(200);
                        return VMODE_480I;
                    }
#ifdef GS_MODE_DTV_576P
                    if (paddata & PAD_TRIANGLE) {
                        scr_setXY(2, 21);
                        scr_printf("  Iniciando em 576p (experimental)...        \n");
                        sleep_ms(200);
                        return VMODE_576P;
                    }
#endif
                }
            }
        }
        sleep_ms(16);
    }
}

static void setup_screen(GSGLOBAL *gsGlobal, int video_mode, GSTEXTURE *tex) {
    gsKit_vram_clear(gsGlobal);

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

    tex->Vram = gsKit_vram_alloc(gsGlobal,
        gsKit_texture_size(MAX_W, MAX_H, GS_PSM_CT32),
        GSKIT_ALLOC_USERBUFFER);
}

static void send_ctrl(int sock_tx, const struct sockaddr_in *addr_pc,
                      u16 btns, u8 lx, u8 ly, u8 rx, u8 ry,
                      u16 fps_x10, u16 dec_ms, u8 video_mode) {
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
    sendto(sock_tx, &cpkt, sizeof(cpkt), 0,
           (const struct sockaddr *)addr_pc, sizeof(*addr_pc));
}

static void draw_texture(GSGLOBAL *gsGlobal, GSTEXTURE *tex, int aspect_bars) {
    float y0 = 0.0f;
    float y1 = (float)gsGlobal->Height;

    if (aspect_bars) {
        // Mantem proporcao 16:9 quando a TV estiver configurada em 4:3
        float bar = (float)gsGlobal->Height * 0.125f;
        y0 = bar;
        y1 = (float)gsGlobal->Height - bar;
    }

    FlushCache(0);
    gsKit_texture_upload(gsGlobal, tex);
    gsKit_prim_sprite_texture(gsGlobal, tex,
        0.0f, y0,
        0.5f, 0.5f,
        (float)gsGlobal->Width, y1,
        (float)tex->Width - 0.5f, (float)tex->Height - 0.5f,
        1, GS_SETREG_RGBAQ(0x80, 0x80, 0x80, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);
}

int main(int argc, char *argv[]) {
    init_iop();

    padInit(0);
    padPortOpen(0, 0, padBuf);
    int pad_locked = try_lock_dualshock();

    // Menu inicial Sim/Nao em modo seguro (480i) antes de ativar Progressive Scan
    int video_mode = ask_video_mode(&pad_locked);
    int filter_linear = 1;
    int aspect_bars = 0;

    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);

    GSGLOBAL *gsGlobal = gsKit_init_global();
    GSTEXTURE tex;
    memset(&tex, 0, sizeof(GSTEXTURE));
    tex.PSM = GS_PSM_CT32;
    tex.Filter = GS_FILTER_LINEAR;
    tex.Mem = (u32 *)memalign(128, TEX_MEM_BYTES);

    setup_screen(gsGlobal, video_mode, &tex);

    // Azul escuro = subindo rede
    gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x20, 0x60, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);

    if (!tex.Mem) {
        // Vermelho = falha ao alocar buffer de imagem
        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x80, 0x00, 0x00, 0x80, 0x00));
        gsKit_queue_exec(gsGlobal);
        while (1) {};
    }
    memset(tex.Mem, 0, TEX_MEM_BYTES);

    init_network();

    int sock_rx = socket(AF_INET, SOCK_DGRAM, 0);
#if defined(SOL_SOCKET) && defined(SO_RCVBUF)
    int rcvbuf = 196608;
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

    // Amarelo = PS2 pronto em 192.168.1.180 (Fase 4), aguardando server.py
    gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x70, 0x55, 0x00, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);

    struct padButtonStatus buttons;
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
    u32 idle_ticks = 0;

    u64 stat_start_us = now_us();
    u64 last_ctrl_us = stat_start_us;
    u32 stat_frames = 0;
    u64 stat_dec_us = 0;
    u16 cur_fps_x10 = 0;
    u16 cur_dec_ms = 0;

    while (1) {
        // 1. Drena todos os pacotes UDP na fila e guarda apenas o JPEG completo mais recente
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(sock_rx, &rfds);
        struct timeval wait_tv = {0, 1000}; // 1 ms max

        if (select(sock_rx + 1, &rfds, NULL, NULL, &wait_tv) > 0) {
            while (1) {
                int n = recvfrom(sock_rx, &vpkt, sizeof(vpkt), 0, NULL, NULL);
                if (n >= VIDEO_HDR_SIZE &&
                    vpkt.magic == MAGIC_VIDEO_JPG &&
                    vpkt.total_pkts > 0 && vpkt.total_pkts <= MAX_CHUNKS &&
                    vpkt.pkt_idx < vpkt.total_pkts &&
                    vpkt.payload_len > 0 && vpkt.payload_len <= CHUNK_SIZE &&
                    n == (int)(VIDEO_HDR_SIZE + vpkt.payload_len)) {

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
                                memcpy(jpg_ready, jpg_asm, total_bytes);
                                ready_bytes = total_bytes;
                                has_ready = 1;
                            }
                            has_asm = 0;
                            asm_count = 0;
                        }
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

        // 2. Decodifica o JPEG mais recente e envia para o GS em 32-bit
        int drew = 0;
        if (has_ready) {
            has_ready = 0;
            idle_ticks = 0;

            u64 t0 = now_us();
            int jw = 0, jh = 0, comp = 0;
            unsigned char *pixels = stbi_load_from_memory(
                jpg_ready, (int)ready_bytes, &jw, &jh, &comp, 4);

            if (pixels && jw > 0 && jw <= MAX_W && jh > 0 && jh <= MAX_H) {
                memcpy(tex.Mem, pixels, (size_t)jw * (size_t)jh * 4U);
                stbi_image_free(pixels);

                tex.Width = (u32)jw;
                tex.Height = (u32)jh;
                tex.TBW = (u32)((jw + 63) / 64);
                tex.PSM = GS_PSM_CT32;
                tex.Filter = filter_linear ? GS_FILTER_LINEAR : GS_FILTER_NEAREST;

                draw_texture(gsGlobal, &tex, aspect_bars);
                got_first_frame = 1;
                drew = 1;

                u64 t1 = now_us();
                if (t1 >= t0 && (t1 - t0) < 5000000ULL) {
                    stat_dec_us += (t1 - t0);
                }
                stat_frames++;
            } else if (pixels) {
                stbi_image_free(pixels);
            }
        }

        u64 t_now = now_us();
        if (t_now >= stat_start_us && (t_now - stat_start_us) >= 1000000ULL) {
            u64 dt = t_now - stat_start_us;
            cur_fps_x10 = (u16)((stat_frames * 10000000ULL) / dt);
            cur_dec_ms = stat_frames > 0 ? (u16)((stat_dec_us / stat_frames) / 1000ULL) : 0;
            stat_start_us = t_now;
            stat_frames = 0;
            stat_dec_us = 0;
        }

        // 3. Controle ~60 Hz + atalhos ao vivo
        if (!pad_locked && (idle_ticks % 200 == 0)) {
            pad_locked = try_lock_dualshock();
        }

        int send_now = drew ||
                       (t_now > last_ctrl_us && (t_now - last_ctrl_us) >= 16000ULL) ||
                       (idle_ticks > 0 && (idle_ticks % 16 == 0));

        int state = padGetState(0, 0);
        if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
            if (padRead(0, 0, &buttons) != 0) {
                u16 paddata = 0xFFFF ^ buttons.btns;

                // Sair: L3 + R3 + START
                if ((paddata & PAD_L3) && (paddata & PAD_R3) && (paddata & PAD_START)) {
                    break;
                }

                // Alternar Progressive Scan: SELECT + L3 (se em 576p, volta para 480i)
                int tv_now = ((paddata & PAD_SELECT) && (paddata & PAD_L3));
                if (tv_now && !prev_toggle_vid) {
                    video_mode = (video_mode == VMODE_480I) ? VMODE_480P : VMODE_480I;
                    setup_screen(gsGlobal, video_mode, &tex);
                    if (got_first_frame) {
                        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x00, 0x00, 0x80, 0x00));
                        draw_texture(gsGlobal, &tex, aspect_bars);
                    } else {
                        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x70, 0x55, 0x00, 0x80, 0x00));
                        gsKit_queue_exec(gsGlobal);
                    }
                }
                prev_toggle_vid = tv_now;

                // Alternar filtro Linear / Nearest: SELECT + R3
                int tf_now = ((paddata & PAD_SELECT) && (paddata & PAD_R3));
                if (tf_now && !prev_toggle_flt) {
                    filter_linear = !filter_linear;
                    tex.Filter = filter_linear ? GS_FILTER_LINEAR : GS_FILTER_NEAREST;
                    if (got_first_frame) {
                        draw_texture(gsGlobal, &tex, aspect_bars);
                    }
                }
                prev_toggle_flt = tf_now;

                // Alternar Tela cheia / Barras 4:3: SELECT + R1
                int ta_now = ((paddata & PAD_SELECT) && (paddata & PAD_R1));
                if (ta_now && !prev_toggle_asp) {
                    aspect_bars = !aspect_bars;
                    if (got_first_frame) {
                        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x00, 0x00, 0x80, 0x00));
                        draw_texture(gsGlobal, &tex, aspect_bars);
                    }
                }
                prev_toggle_asp = ta_now;

                if (send_now) {
                    last_ctrl_us = t_now;
                    send_ctrl(sock_tx, &addr_pc, paddata,
                              buttons.ljoy_h, buttons.ljoy_v,
                              buttons.rjoy_h, buttons.rjoy_v,
                              cur_fps_x10, cur_dec_ms, (u8)video_mode);
                }
            }
        } else if (!got_first_frame && send_now) {
            last_ctrl_us = t_now;
            send_ctrl(sock_tx, &addr_pc, 0, 128, 128, 128, 128,
                      cur_fps_x10, cur_dec_ms, (u8)video_mode);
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
