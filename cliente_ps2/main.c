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
#define TEX_ALLOC_H     256 // Potencia de 2 para evitar leitura DMA alem do buffer
#define FRAME_BYTES     (STREAM_W * STREAM_H * 2) // 73.728 bytes (RGB555)
#define TEX_MEM_BYTES   (STREAM_W * TEX_ALLOC_H * 2) // 131.072 bytes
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

    // ps2ipInit ja chama NetManInit(), inicializa lwIP e registra o smap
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

int main(int argc, char *argv[]) {
    init_iop();

    // Inicializa video primeiro para dar retorno visual imediato na TV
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

    // Amarelo = PS2 pronto em 192.168.1.180, aguardando server.py
    gsKit_clear(gsGlobal, GS_SETREG_RGBAQ(0x70, 0x55, 0x00, 0x80, 0x00));
    gsKit_queue_exec(gsGlobal);

    VideoPacket vpkt;
    struct padButtonStatus buttons;
    u8 *frame_buf = (u8 *)tex.Mem;
    int got_first_frame = 0;
    u32 idle_ticks = 0;

    while (1) {
        // Espera ate 2 ms pelo proximo pacote (evita travar EE/IOP em 100%)
        int updated = 0;
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(sock_rx, &rfds);
        struct timeval wait_tv = {0, 2000};

        if (select(sock_rx + 1, &rfds, NULL, NULL, &wait_tv) > 0) {
            while (1) {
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

                // Verifica sem bloquear se ainda ha pacotes na fila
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

        // Envia quadro para o GS quando o pacote 71 fecha o frame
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

        // Trava modo analogico caso o controle tenha estabilizado depois do boot
        if (!pad_locked && (idle_ticks % 250 == 0)) {
            pad_locked = try_lock_dualshock();
        }

        // Envia controle a cada frame recebido ou heartbeat (~2 Hz quando ocioso)
        int send_now = updated || (idle_ticks > 0 && (idle_ticks % 250 == 0));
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
