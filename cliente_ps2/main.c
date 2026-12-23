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

#define STREAM_W        256
#define STREAM_H        144
#define FRAME_BYTES     (STREAM_W * STREAM_H * 2) // 73.728 bytes (RGB555)
#define CHUNK_SIZE      1024
#define TOTAL_CHUNKS    (FRAME_BYTES / CHUNK_SIZE) // 72 pacotes por quadro

#define PS2_IP          "192.168.1.180"
#define PS2_MASK        "255.255.255.0"
#define PS2_GW          "192.168.1.1"
#define PC_IP           "192.168.1.150"

#define VIDEO_PORT      5555
#define CTRL_PORT       5556

#define MAGIC_VIDEO     0x50533256 // "PS2V"
#define MAGIC_CTRL      0x50533243 // "PS2C"

typedef struct __attribute__((packed)) {
    u32 magic;
    u16 frame_id;
    u8  pkt_idx;
    u8  total_pkts;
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

static void init_iop(void) {
    SifInitRpc(0);
    while (!SifIopReset("", 0)) {};
    while (!SifIopSync()) {};
    SifInitRpc(0);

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
    ip.addr = inet_addr(PS2_IP);
    nm.addr = inet_addr(PS2_MASK);
    gw.addr = inet_addr(PS2_GW);

    NetManInit();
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

int main(int argc, char *argv[]) {
    init_iop();
    init_network();

    padInit(0);
    padPortOpen(0, 0, padBuf);
    int pad_locked = try_lock_dualshock();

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

    // Azul escuro = inicializando sockets
    gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x00, 0x20, 0x60, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);

    GSTEXTURE tex;
    memset(&tex, 0, sizeof(GSTEXTURE));
    tex.Width = STREAM_W;
    tex.Height = STREAM_H;
    tex.PSM = GS_PSM_CT16S;
    tex.Filter = GS_FILTER_LINEAR;
    tex.Mem = (u32 *)memalign(128, FRAME_BYTES);
    memset(tex.Mem, 0, FRAME_BYTES);
    tex.Vram = gsKit_vram_alloc(gsGlobal,
        gsKit_texture_size(tex.Width, tex.Height, tex.PSM),
        GSKIT_ALLOC_USERBUFFER);

    int sock_rx = socket(AF_INET, SOCK_DGRAM, 0);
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
    addr_pc.sin_addr.s_addr = inet_addr(PC_IP);

    // Amarelo = PS2 pronto em 192.168.1.180, aguardando server.py
    gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x70, 0x55, 0x00, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);

    VideoPacket vpkt;
    CtrlPacket cpkt;
    struct padButtonStatus buttons;
    u8 *frame_buf = (u8 *)tex.Mem;
    int got_first_frame = 0;
    u32 loop_tick = 0;

    while (1) {
        // 1. Drena todos os pacotes UDP disponíveis sem travar (select com timeout 0)
        int updated = 0;
        while (1) {
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(sock_rx, &rfds);
            struct timeval zero = {0, 0};
            if (select(sock_rx + 1, &rfds, NULL, NULL, &zero) <= 0) break;

            int n = recvfrom(sock_rx, &vpkt, sizeof(vpkt), 0, NULL, NULL);
            if (n == (int)sizeof(VideoPacket) &&
                vpkt.magic == MAGIC_VIDEO &&
                vpkt.pkt_idx < TOTAL_CHUNKS) {
                memcpy(frame_buf + (vpkt.pkt_idx * CHUNK_SIZE),
                       vpkt.payload, CHUNK_SIZE);
                if (vpkt.pkt_idx == TOTAL_CHUNKS - 1) {
                    updated = 1;
                    got_first_frame = 1;
                }
            }
        }

        // 2. Desenha quadro na tela quando chega o último pacote
        if (updated) {
            FlushCache(0);
            gsKit_texture_upload(gsGlobal, &tex);
            gsKit_prim_sprite_texture(gsGlobal, &tex,
                0.0f, 0.0f,
                0.0f, 0.0f,
                (float)gsGlobal->Width, (float)gsGlobal->Height,
                (float)tex.Width, (float)tex.Height,
                1, GS_SETREG_RGBAQ(0x80, 0x80, 0x80, 0x80, 0x00));
            gsKit_queue_exec(gsGlobal);
        }

        // 3. Tenta ativar modo analógico caso ainda não tenha travado no boot
        if (!pad_locked && (loop_tick % 100 == 0)) {
            pad_locked = try_lock_dualshock();
        }

        // 4. Lê o DualShock 2 e manda para o PC
        loop_tick++;
        int state = padGetState(0, 0);
        if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
            if (padRead(0, 0, &buttons) != 0) {
                u16 paddata = 0xFFFF ^ buttons.btns;

                if ((paddata & PAD_L3) && (paddata & PAD_R3) && (paddata & PAD_START)) {
                    break;
                }

                if (updated || (loop_tick % 200 == 0)) {
                    memset(&cpkt, 0, sizeof(cpkt));
                    cpkt.magic = MAGIC_CTRL;
                    cpkt.buttons = paddata;
                    cpkt.ljoy_h = buttons.ljoy_h;
                    cpkt.ljoy_v = buttons.ljoy_v;
                    cpkt.rjoy_h = buttons.rjoy_h;
                    cpkt.rjoy_v = buttons.rjoy_v;

                    sendto(sock_tx, &cpkt, sizeof(cpkt), 0,
                           (struct sockaddr *)&addr_pc, sizeof(addr_pc));
                }
            }
        } else if (!got_first_frame && (loop_tick % 500 == 0)) {
            memset(&cpkt, 0, sizeof(cpkt));
            cpkt.magic = MAGIC_CTRL;
            cpkt.ljoy_h = 128; cpkt.ljoy_v = 128;
            cpkt.rjoy_h = 128; cpkt.rjoy_v = 128;
            sendto(sock_tx, &cpkt, sizeof(cpkt), 0,
                   (struct sockaddr *)&addr_pc, sizeof(addr_pc));
        }
    }

    lwip_close(sock_rx);
    lwip_close(sock_tx);
    return 0;
}
