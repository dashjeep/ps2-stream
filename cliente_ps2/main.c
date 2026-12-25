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
#include <audsrv.h>
#include <netman.h>
#include <ps2ip.h>
#include <gsKit.h>
#include <dmaKit.h>

// Aloca pixels ja alinhados em 16 bytes para upload DMA direto (sem memcpy extra)
#define STBI_MALLOC(sz)       memalign(16, (sz))
#define STBI_REALLOC(p,sz)    realloc((p), (sz))
#define STBI_FREE(p)          free((p))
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
extern unsigned char audsrv_irx[];
extern unsigned int size_audsrv_irx;

// Fase 6.1: Mesmo protocolo da Fase 6 (Zero-Copy + Audio 24kHz) + Rede segura + Diagnostico na TV
#define MAX_W             640
#define MAX_H             480
#define TEX_ALLOC_H       512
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
#define AUDIO_PORT        5557

#define MAGIC_VIDEO_JPG   0x5053324A // "PS2J"
#define MAGIC_CTRL        0x50533243 // "PS2C"
#define MAGIC_AUDIO_PCM   0x50533241 // "PS2A"
#define VIDEO_HDR_SIZE    12
#define AUDIO_HDR_SIZE    8

#define AUDIO_FREQ        24000
#define AUDIO_BUF_MAX     1400
#define MAX_AUD_SLOTS     6
#define MAX_AUD_QUEUED    7680

#define VMODE_480I        0
#define VMODE_480P        1
#define VMODE_576P        2

#ifdef MSG_DONTWAIT
#define RECV_FLAGS        MSG_DONTWAIT
#else
#define RECV_FLAGS        0
#endif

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
    u8  reserved;
} CtrlPacket;

typedef struct {
    u8  data[AUDIO_BUF_MAX];
    u16 len;
    u16 seq;
} AudSlot;

static char padBuf[256] __attribute__((aligned(64)));
static VideoPacket vpkt __attribute__((aligned(16)));
static u8 apkt[AUDIO_HDR_SIZE + AUDIO_BUF_MAX] __attribute__((aligned(16)));

static u8 jpg_buf0[MAX_JPEG_BYTES] __attribute__((aligned(16)));
static u8 jpg_buf1[MAX_JPEG_BYTES] __attribute__((aligned(16)));
static u8 *jpg_asm = jpg_buf0;
static u8 *jpg_ready = jpg_buf1;
static u8 got_mask[MAX_CHUNKS];

static AudSlot aud_ring[MAX_AUD_SLOTS] __attribute__((aligned(16)));
static int aud_head = 0;
static int aud_count = 0;
static int aud_has_seq = 0;
static u16 aud_last_rx_seq = 0;
static int audio_ok = 0;
static int audio_mute = 0;

// Diagnostico de boot/rede
static int mod_id_aud = -99, mod_ret_aud = -99;
static int mod_id_dev9 = -99, mod_ret_dev9 = -99;
static int mod_id_netman = -99, mod_ret_netman = -99;
static int mod_id_smap = -99, mod_ret_smap = -99;
static int link_status = -1;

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

static int check_eth_link(void) {
#if defined(NETMAN_NETIF_IOCTL_GET_LINK_STATUS)
    return NetManIoctl(NETMAN_NETIF_IOCTL_GET_LINK_STATUS, NULL, 0, NULL, 0);
#else
    return -1;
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
    SifLoadModule("rom0:LIBSD", 0, NULL);

    mod_id_aud = SifExecModuleBuffer(audsrv_irx, size_audsrv_irx, 0, NULL, &mod_ret_aud);
    mod_id_dev9 = SifExecModuleBuffer(ps2dev9_irx, size_ps2dev9_irx, 0, NULL, &mod_ret_dev9);
    mod_id_netman = SifExecModuleBuffer(netman_irx, size_netman_irx, 0, NULL, &mod_ret_netman);
    mod_id_smap = SifExecModuleBuffer(smap_irx, size_smap_irx, 0, NULL, &mod_ret_smap);
}

static void init_audio(void) {
    if (audsrv_init() != 0) {
        audio_ok = 0;
        return;
    }
    struct audsrv_fmt_t fmt;
    fmt.bits = 16;
    fmt.freq = AUDIO_FREQ;
    fmt.channels = 2;
    if (audsrv_set_format(&fmt) == 0) {
        audsrv_set_volume(MAX_VOLUME);
        audio_ok = 1;
    }
}

static void init_network(void) {
    struct ip4_addr ip, nm, gw;
    ip.addr = parse_ipv4(PS2_IP);
    nm.addr = parse_ipv4(PS2_MASK);
    gw.addr = parse_ipv4(PS2_GW);

    ps2ipInit(&ip, &nm, &gw);

    // Da tempo para o PHY/cabo subir antes de abrir/enviar UDP
    int tries = 0;
    while (tries < 20) {
        link_status = check_eth_link();
#if defined(NETMAN_NETIF_ETH_LINK_STATE_UP)
        if (link_status == NETMAN_NETIF_ETH_LINK_STATE_UP) {
            break;
        }
#else
        if (tries >= 6) {
            break;
        }
#endif
        sleep_ms(200);
        tries++;
    }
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
            (plen & 3U) != 0 ||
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
        return;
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
    scr_printf("  PStream PS2 - Fase 6.1 (Diagnostico + Audio)\n");
    scr_printf("==============================================\n\n");
    scr_printf("  IP do PS2: %s   ->   PC: %s\n\n", PS2_IP, PC_IP);
    scr_printf("  Ativar Progressive Scan?\n\n");
    scr_printf("    [ X ] SIM  - 480p progressivo (mais nitido)\n");
    scr_printf("    [ O ] NAO  - 480i padrao (mais seguro)\n");
#ifdef GS_MODE_DTV_576P
    scr_printf("    [^ ] 576p  - PAL progressivo (experimental)\n");
#endif
    scr_printf("\n  Atalhos:\n");
    scr_printf("    SELECT + L3     : Alternar 480p / 480i\n");
    scr_printf("    SELECT + R3     : Filtro Nitido / Suave\n");
    scr_printf("    SELECT + R1     : Tela Cheia / Barras 4:3\n");
    scr_printf("    SELECT + L1     : Mudo / Som\n");
    scr_printf("    L3 + R3 + START : Voltar para o LUNA\n\n");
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
                scr_setXY(2, 21);
                scr_printf("  Controle pronto! Pressione X ou O...      \n");
                status_printed = 1;
            }

            if (padRead(0, 0, &buttons) != 0) {
                u16 paddata = 0xFFFF ^ buttons.btns;
                u16 choice_mask = PAD_CROSS | PAD_CIRCLE | PAD_TRIANGLE;

                if (!released) {
                    if ((paddata & choice_mask) == 0) {
                        released = 1;
                    }
                } else {
                    if (paddata & PAD_CROSS) {
                        sleep_ms(150);
                        return VMODE_480P;
                    }
                    if (paddata & PAD_CIRCLE) {
                        sleep_ms(150);
                        return VMODE_480I;
                    }
#ifdef GS_MODE_DTV_576P
                    if (paddata & PAD_TRIANGLE) {
                        sleep_ms(150);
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

static int send_ctrl(int sock_tx, const struct sockaddr_in *addr_pc,
                     u16 btns, u8 lx, u8 ly, u8 rx, u8 ry,
                     u16 fps_x10, u16 dec_ms, u8 video_mode) {
    if (sock_tx < 0) {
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
    int s = sendto(sock_tx, &cpkt, sizeof(cpkt), 0,
                   (const struct sockaddr *)addr_pc, sizeof(*addr_pc));
    diag_ctrl_tx++;
    diag_ctrl_last = s;
    return s;
}

static void draw_texture(GSGLOBAL *gsGlobal, GSTEXTURE *tex, int aspect_bars) {
    float y0 = 0.0f;
    float y1 = (float)gsGlobal->Height;
    if (aspect_bars) {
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

static void draw_diag(int sock_rx, int bind_rx, int sock_aud, int bind_aud,
                      int sock_tx, int pad_state) {
    link_status = check_eth_link();
    scr_setXY(2, 6);
    scr_printf("IRX aud:%d/%d  d9:%d/%d  nm:%d/%d  sm:%d/%d    \n",
               mod_id_aud, mod_ret_aud, mod_id_dev9, mod_ret_dev9,
               mod_id_netman, mod_ret_netman, mod_id_smap, mod_ret_smap);
    scr_printf("AudioInit: %d   Link: %d   PadState: %d        \n",
               audio_ok, link_status, pad_state);
    scr_printf("SockRX:%d (bind=%d)  AUD:%d (bind=%d)  TX:%d  \n",
               sock_rx, bind_rx, sock_aud, bind_aud, sock_tx);
    scr_printf("\n");
    scr_printf("CTRL_TX : %-8lu  (ultimo sendto=%d)          \n",
               (unsigned long)diag_ctrl_tx, diag_ctrl_last);
    scr_printf("VID_RX  : %-8lu  PS2J_OK: %-8lu             \n",
               (unsigned long)diag_vid_rx, (unsigned long)diag_vid_ok);
    scr_printf("VID_LAST: len=%-4d  magic=0x%08lX               \n",
               diag_last_vid_len, (unsigned long)diag_last_vid_magic);
    scr_printf("FRAMES  : ok=%-6lu  dec_err=%-6lu              \n",
               (unsigned long)diag_vid_frames_done, (unsigned long)diag_dec_err);
    scr_printf("AUD_RX  : %-8lu  PS2A_OK: %-8lu             \n",
               (unsigned long)diag_aud_rx, (unsigned long)diag_aud_ok);
    scr_printf("\n");
    scr_printf("Sair para o LUNA: L3 + R3 + START               \n");
}

static void exit_to_luna(void) {
    if (audio_ok) {
        audsrv_stop_audio();
        audsrv_quit();
    }
    ps2ipDeinit();
    NetManDeinit();
    padPortClose(0, 0);
    SifExitRpc();

    LoadExecPS2("mc0:/APP_LUNA/LUNA.ELF", 0, NULL);
    LoadExecPS2("mc0:/app_luna/luna.elf", 0, NULL);
    LoadExecPS2("mc0:/BOOT/BOOT.ELF", 0, NULL);
}

int main(int argc, char *argv[]) {
    init_iop();

    padInit(0);
    padPortOpen(0, 0, padBuf);
    int pad_locked = try_lock_dualshock();

    int video_mode = ask_video_mode(&pad_locked);
    int filter_linear = 0;
    int aspect_bars = 0;

    scr_clear();
    scr_setXY(2, 2);
    scr_printf("==============================================\n");
    scr_printf("  PStream Fase 6.1 - Diagnostico de Rede      \n");
    scr_printf("==============================================\n");
    scr_printf("  PS2 %s -> PC %s (Subindo rede...)\n", PS2_IP, PC_IP);

    init_audio();
    init_network();

    int sock_rx = socket(AF_INET, SOCK_DGRAM, 0);
    int bind_rx = -1;
    if (sock_rx >= 0) {
        struct sockaddr_in addr_rx;
        memset(&addr_rx, 0, sizeof(addr_rx));
        addr_rx.sin_family = AF_INET;
        addr_rx.sin_port = htons(VIDEO_PORT);
        addr_rx.sin_addr.s_addr = htonl(INADDR_ANY);
        bind_rx = bind(sock_rx, (struct sockaddr *)&addr_rx, sizeof(addr_rx));
    }

    int sock_aud = socket(AF_INET, SOCK_DGRAM, 0);
    int bind_aud = -1;
    if (sock_aud >= 0) {
        struct sockaddr_in addr_aud;
        memset(&addr_aud, 0, sizeof(addr_aud));
        addr_aud.sin_family = AF_INET;
        addr_aud.sin_port = htons(AUDIO_PORT);
        addr_aud.sin_addr.s_addr = htonl(INADDR_ANY);
        bind_aud = bind(sock_aud, (struct sockaddr *)&addr_aud, sizeof(addr_aud));
    }

    int sock_tx = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in addr_pc;
    memset(&addr_pc, 0, sizeof(addr_pc));
    addr_pc.sin_family = AF_INET;
    addr_pc.sin_port = htons(CTRL_PORT);
    addr_pc.sin_addr.s_addr = parse_ipv4(PC_IP);

    // Dispara 1 pacote imediato para anunciar ARP/IP ao PC e ao roteador
    send_ctrl(sock_tx, &addr_pc, 0, 128, 128, 128, 128, 0, 0, (u8)video_mode);
    draw_diag(sock_rx, bind_rx, sock_aud, bind_aud, sock_tx, padGetState(0, 0));

    GSGLOBAL *gsGlobal = NULL;
    GSTEXTURE tex;
    memset(&tex, 0, sizeof(GSTEXTURE));
    tex.PSM = GS_PSM_CT32;
    tex.Filter = GS_FILTER_NEAREST;

    u32 *tex_fallback = NULL;
    unsigned char *active_pixels = NULL;
    int gs_active = 0;

    struct padButtonStatus buttons;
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

    u64 stat_start_us = now_us();
    u64 last_ctrl_us = stat_start_us;
    u64 last_diag_us = stat_start_us;
    u32 stat_frames = 0;
    u64 stat_dec_us = 0;
    u16 cur_fps_x10 = 0;
    u16 cur_dec_ms = 0;

    while (1) {
        if (sock_readable(sock_rx, 2000)) {
            int vguard = 0;
            while (vguard++ < 64) {
                int n = recvfrom(sock_rx, &vpkt, sizeof(vpkt), RECV_FLAGS, NULL, NULL);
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
        }

        // So toca no audsrv depois que o primeiro quadro estiver na tela
        pump_audio(sock_aud, gs_active);

        int drew = 0;
        if (has_ready) {
            has_ready = 0;
            idle_ticks = 0;

            u64 t0 = now_us();
            int jw = 0, jh = 0, comp = 0;
            unsigned char *pixels = stbi_load_from_memory(
                jpg_ready, (int)ready_bytes, &jw, &jh, &comp, 4);

            pump_audio(sock_aud, gs_active);

            if (pixels && jw > 0 && jw <= MAX_W && jh > 0 && jh <= MAX_H) {
                if (!gs_active) {
                    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
                    dmaKit_chan_init(DMA_CHANNEL_GIF);
                    gsGlobal = gsKit_init_global();
                    tex_fallback = (u32 *)memalign(128, TEX_MEM_BYTES);
                    if (tex_fallback) {
                        memset(tex_fallback, 0, TEX_MEM_BYTES);
                    }
                    setup_screen(gsGlobal, video_mode, &tex);
                    gs_active = 1;
                }

                unsigned char *prev_pixels = active_pixels;
                if (((unsigned long)pixels & 0xFU) == 0) {
                    tex.Mem = (u32 *)pixels;
                    active_pixels = pixels;
                } else if (tex_fallback) {
                    memcpy(tex_fallback, pixels, (size_t)jw * (size_t)jh * 4U);
                    stbi_image_free(pixels);
                    tex.Mem = tex_fallback;
                    active_pixels = NULL;
                } else {
                    stbi_image_free(pixels);
                    active_pixels = NULL;
                    diag_dec_err++;
                    continue;
                }

                tex.Width = (u32)jw;
                tex.Height = (u32)jh;
                tex.TBW = (u32)((jw + 63) / 64);
                tex.PSM = GS_PSM_CT32;
                tex.Filter = filter_linear ? GS_FILTER_LINEAR : GS_FILTER_NEAREST;

                draw_texture(gsGlobal, &tex, aspect_bars);

                if (prev_pixels) {
                    stbi_image_free(prev_pixels);
                }

                drew = 1;
                u64 t1 = now_us();
                if (t1 >= t0 && (t1 - t0) < 5000000ULL) {
                    stat_dec_us += (t1 - t0);
                }
                stat_frames++;
            } else {
                if (pixels) {
                    stbi_image_free(pixels);
                }
                diag_dec_err++;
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

        if (!pad_locked && (idle_ticks % 200 == 0)) {
            pad_locked = try_lock_dualshock();
        }

        int pad_state = padGetState(0, 0);
        int send_now = drew ||
                       (t_now >= last_ctrl_us && (t_now - last_ctrl_us) >= (gs_active ? 16000ULL : 200000ULL)) ||
                       (idle_ticks >= 16);
        if (idle_ticks >= 16) {
            idle_ticks = 0;
        }

        if (pad_state == PAD_STATE_STABLE || pad_state == PAD_STATE_FINDCTP1) {
            if (padRead(0, 0, &buttons) != 0) {
                u16 paddata = 0xFFFF ^ buttons.btns;

                if ((paddata & PAD_L3) && (paddata & PAD_R3) && (paddata & PAD_START)) {
                    break;
                }

                if (gs_active) {
                    int tv_now = ((paddata & PAD_SELECT) && (paddata & PAD_L3));
                    if (tv_now && !prev_toggle_vid) {
                        video_mode = (video_mode == VMODE_480I) ? VMODE_480P : VMODE_480I;
                        setup_screen(gsGlobal, video_mode, &tex);
                        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x00, 0x00, 0x80, 0x00));
                        draw_texture(gsGlobal, &tex, aspect_bars);
                    }
                    prev_toggle_vid = tv_now;

                    int tf_now = ((paddata & PAD_SELECT) && (paddata & PAD_R3));
                    if (tf_now && !prev_toggle_flt) {
                        filter_linear = !filter_linear;
                        tex.Filter = filter_linear ? GS_FILTER_LINEAR : GS_FILTER_NEAREST;
                        draw_texture(gsGlobal, &tex, aspect_bars);
                    }
                    prev_toggle_flt = tf_now;

                    int ta_now = ((paddata & PAD_SELECT) && (paddata & PAD_R1));
                    if (ta_now && !prev_toggle_asp) {
                        aspect_bars = !aspect_bars;
                        gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x00, 0x00, 0x80, 0x00));
                        draw_texture(gsGlobal, &tex, aspect_bars);
                    }
                    prev_toggle_asp = ta_now;

                    int tm_now = ((paddata & PAD_SELECT) && (paddata & PAD_L1));
                    if (tm_now && !prev_toggle_mute) {
                        audio_mute = !audio_mute;
                        aud_head = 0;
                        aud_count = 0;
                        if (audio_ok && audio_mute) {
                            audsrv_stop_audio();
                        }
                    }
                    prev_toggle_mute = tm_now;
                }

                if (send_now) {
                    last_ctrl_us = t_now;
                    send_ctrl(sock_tx, &addr_pc, paddata,
                              buttons.ljoy_h, buttons.ljoy_v,
                              buttons.rjoy_h, buttons.rjoy_v,
                              cur_fps_x10, cur_dec_ms, (u8)video_mode);
                }
            } else if (!gs_active && send_now) {
                last_ctrl_us = t_now;
                send_ctrl(sock_tx, &addr_pc, 0, 128, 128, 128, 128,
                          cur_fps_x10, cur_dec_ms, (u8)video_mode);
            }
        } else if (!gs_active && send_now) {
            last_ctrl_us = t_now;
            send_ctrl(sock_tx, &addr_pc, 0, 128, 128, 128, 128,
                      cur_fps_x10, cur_dec_ms, (u8)video_mode);
        }

        if (!gs_active) {
            diag_ticks++;
            if ((t_now >= last_diag_us && (t_now - last_diag_us) >= 250000ULL) || diag_ticks >= 120) {
                last_diag_us = t_now;
                diag_ticks = 0;
                draw_diag(sock_rx, bind_rx, sock_aud, bind_aud, sock_tx, pad_state);
            }
        }
    }

    if (active_pixels) {
        stbi_image_free(active_pixels);
    }
    if (tex_fallback) {
        free(tex_fallback);
    }
    if (sock_rx >= 0) lwip_close(sock_rx);
    if (sock_aud >= 0) lwip_close(sock_aud);
    if (sock_tx >= 0) lwip_close(sock_tx);
    exit_to_luna();
    return 0;
}
