#define _DEFAULT_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/select.h>
#include <termios.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <arpa/inet.h>
#ifndef HEADLESS_ONLY
#include <SDL2/SDL.h>
#include "lvgl.h"
#endif
#include "audio_bridge.h"
#include "btn_store.h"
#include "cat_engine.h"
#include "panel_json.h"
#ifndef HEADLESS_ONLY
#include "ui_panel.h"
#endif
#include "sim_http.h"
#include "sim_amp_ws.h"
#include "sim_amp_serial.h"
#include "sim_audio.h"
#ifndef HEADLESS_ONLY
#include "sim_hid_sc60.h"
#endif
#include "sim_rtlsdr.h"
#include "amp_client.h"
#include "remote_link.h"

#define SIM_JSON_PATH       "buttons.json"
#define SIM_HTTP_PORT       8080
#define SIM_SERIAL_RETRY_MS 2000U

static int s_serial_fd = -1;
static const char *s_serial_dev = NULL;
static uint32_t s_serial_last_try_ms = 0;
static bool s_serial_err_logged = false;
static bool s_serial_tx_fault = false;
#ifdef HEADLESS_ONLY
static bool s_headless = true;
#else
static bool s_headless = false;
static bool s_sim_quiesced = false;
#endif
static volatile sig_atomic_t s_quit = 0;
static bool s_last_rig_online = false;
static bool s_last_sdr_present = false;
static uint32_t s_last_sdr_probe_ms = 0;
static uint32_t s_last_audio_retry_ms = 0;
static bool s_audio_inited = false;
static bool s_log_cat = false;

static void on_sig_quit(int sig)
{
    (void)sig;
    s_quit = 1;
}

static uint32_t sim_now_ms(void)
{
#ifndef HEADLESS_ONLY
    if (!s_headless) {
        return SDL_GetTicks();
    }
#endif
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L));
}

static void get_lan_ipv4_url(char *out, size_t out_sz, uint16_t port)
{
    struct ifaddrs *ifaddr = NULL;
    char best[INET_ADDRSTRLEN] = "";
    if (getifaddrs(&ifaddr) == 0) {
        for (struct ifaddrs *ifa = ifaddr; ifa != NULL; ifa = ifa->ifa_next) {
            if (!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET) continue;
            if ((ifa->ifa_flags & IFF_LOOPBACK) || !(ifa->ifa_flags & IFF_UP)) continue;
            char ip[INET_ADDRSTRLEN];
            struct sockaddr_in *sa = (struct sockaddr_in *)ifa->ifa_addr;
            if (!inet_ntop(AF_INET, &sa->sin_addr, ip, sizeof(ip))) continue;
            if (strncmp(ip, "169.254.", 8) == 0) {
                if (best[0] == '\0') snprintf(best, sizeof(best), "%s", ip);
                continue;
            }
            snprintf(best, sizeof(best), "%s", ip);
            break;
        }
        freeifaddrs(ifaddr);
    }
    if (best[0] != '\0') {
        snprintf(out, out_sz, "%s:%u", best, (unsigned)port);
    } else {
        snprintf(out, out_sz, "localhost:%u", (unsigned)port);
    }
}

static int open_serial_38400(const char *dev, bool log_err)
{
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        if (log_err) perror("open serial");
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd, &tty) != 0) {
        if (log_err) perror("tcgetattr");
        close(fd);
        return -1;
    }

    cfsetospeed(&tty, B38400);
    cfsetispeed(&tty, B38400);

    tty.c_cflag = (tty.c_cflag & ~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS | HUPCL))
                  | CS8 | CLOCAL | CREAD;
    tty.c_iflag = 0;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    /* VMIN=1 with O_NONBLOCK ensures empty-buffer read() returns EAGAIN, not 0 */
    tty.c_cc[VMIN]  = 1;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        if (log_err) perror("tcsetattr");
        close(fd);
        return -1;
    }

    tcflush(fd, TCIOFLUSH);
    return fd;
}

static void close_radio_serial(uint32_t now_ms, const char *reason)
{
    if (s_serial_fd >= 0) {
        close(s_serial_fd);
        s_serial_fd = -1;
    }
    s_serial_last_try_ms = now_ms;
    s_serial_err_logged = false;
    s_serial_tx_fault = false;
    cat_engine_set_polling(false, 125);
    if (s_serial_dev && reason) {
        printf("[CAT SER] Disconnected from %s (%s) - retrying every 2s\n",
               s_serial_dev, reason);
        fflush(stdout);
    }
}

static void try_open_radio_serial(uint32_t now_ms)
{
    if (!s_serial_dev || s_serial_fd >= 0) return;
    s_serial_last_try_ms = now_ms;
    int fd = open_serial_38400(s_serial_dev, !s_serial_err_logged);
    if (fd < 0) {
        if (!s_serial_err_logged) {
            s_serial_err_logged = true;
            printf("[CAT SER] Waiting for %s (retrying every 2s)...\n", s_serial_dev);
            fflush(stdout);
        }
        return;
    }
    s_serial_fd = fd;
    s_serial_err_logged = false;
    s_serial_tx_fault = false;
    cat_engine_set_polling(true, 125);
    printf("Connected to serial port %s @ 38400 8N1\n", s_serial_dev);
    fflush(stdout);
}

static void poll_radio_serial(uint32_t now_ms)
{
    if (!s_serial_dev) return;
    if (s_serial_fd < 0) {
        if ((now_ms - s_serial_last_try_ms) >= SIM_SERIAL_RETRY_MS) {
            try_open_radio_serial(now_ms);
        }
        return;
    }
    if (s_serial_tx_fault) {
        close_radio_serial(now_ms, "write error");
        return;
    }

    struct pollfd pfd;
    pfd.fd = s_serial_fd;
    pfd.events = POLLIN;
    pfd.revents = 0;
    int pr = poll(&pfd, 1, 0);
    if (pr < 0) {
        if (errno == EINTR) return;
        close_radio_serial(now_ms, "poll error");
        return;
    }
    if (pr == 0) return;
    if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
        close_radio_serial(now_ms, "port hangup");
        return;
    }
    if (!(pfd.revents & POLLIN)) return;

    uint8_t rx_buf[128];
    for (int iter = 0; iter < 8 && s_serial_fd >= 0; iter++) {
        ssize_t n = read(s_serial_fd, rx_buf, sizeof(rx_buf));
        if (n > 0) {
            cat_engine_rx_bytes(rx_buf, (size_t)n, now_ms);
        } else if (n == 0) {
            pfd.fd = s_serial_fd;
            pfd.events = POLLIN;
            pfd.revents = 0;
            if (poll(&pfd, 1, 0) > 0 && (pfd.revents & (POLLHUP | POLLERR | POLLNVAL))) {
                close_radio_serial(now_ms, "port hangup");
                return;
            }
            break;
        } else if (errno == EINTR) {
            continue;
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        } else {
            close_radio_serial(now_ms, "read error");
            return;
        }
    }
}

static int serial_transport_tx(const char *data, size_t len, void *user_ctx)
{
    int fd = *(int *)user_ctx;
    if (fd < 0) return 0;
    ssize_t n = write(fd, data, len);
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        s_serial_tx_fault = true;
    }
    return (n == (ssize_t)len) ? 0 : -1;
}

#ifndef HEADLESS_ONLY
static void on_ui_btn_cat_tx(const char *cat_cmd)
{
    if (btn_store_get_cfg()->remote.role == REMOTE_ROLE_CLIENT) {
        if (s_log_cat) {
            printf("[REMOTE CAT TX] %s\n", cat_cmd);
            fflush(stdout);
        }
        remote_link_send_cat(cat_cmd, strlen(cat_cmd));
        return;
    }
    if (s_log_cat) {
        printf("[CAT TX 38400] %s\n", cat_cmd);
        fflush(stdout);
    }
    cat_engine_send_cmd(cat_cmd);
}
#endif

static void update_dvs_rx_mute(const cat_rig_state_t *st)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    bool mute = (cfg->remote.role != REMOTE_ROLE_CLIENT) &&
                st && st->online && st->dvs_in_tx && st->dvs_mute_tx;
    audio_bridge_set_rx_mute(mute);
}

static bool compute_want_audio(void)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    if (!cfg->headset.enabled || cfg->remote.no_audio) {
        return false;
    }
    if (cfg->remote.role == REMOTE_ROLE_SERVER) {
        const cat_rig_state_t *rig = cat_engine_get_state();
        const remote_status_t *rs  = remote_link_get_status();
        return (rig && rig->online) &&
               (rs && rs->connected && rs->codec != REMOTE_CODEC_NONE);
    }
    return true;
}

static void sync_sim_audio(uint32_t now_ms)
{
    if (!s_audio_inited) return;
    const panel_cfg_t *cfg = btn_store_get_cfg();
    bool want = compute_want_audio();
    if (!want) {
        sim_audio_configure(false, cfg->remote.role);
        return;
    }
    if (!sim_audio_is_active()) {
        s_last_audio_retry_ms = now_ms;
    }
    sim_audio_configure(true, cfg->remote.role);
}

static void configure_amp_transport(bool active)
{
    panel_cfg_t *cfg = btn_store_get_cfg();
    if (!active) {
        sim_amp_ws_configure(false, cfg->amp.ip);
        sim_amp_serial_configure(false, cfg->amp.serial_dev);
        return;
    }
    if (cfg->amp.transport == AMP_TRANSPORT_SERIAL) {
        sim_amp_ws_configure(false, cfg->amp.ip);
        amp_client_set_transport(AMP_LINK_SERIAL,
                                 sim_amp_serial_send_raw, NULL,
                                 sim_amp_serial_force_close, NULL);
        sim_amp_serial_configure(true, cfg->amp.serial_dev);
    } else {
        sim_amp_serial_configure(false, cfg->amp.serial_dev);
        amp_client_set_transport(AMP_LINK_WS,
                                 sim_amp_ws_send_bin, NULL,
                                 sim_amp_ws_force_close, NULL);
        sim_amp_ws_configure(true, cfg->amp.ip);
    }
}

static void on_rig_state_changed(const cat_rig_state_t *st, void *user_ctx)
{
    (void)user_ctx;
    update_dvs_rx_mute(st);
    bool rig_on = (st && st->online);
    uint32_t now_ms = sim_now_ms();
    if (rig_on != s_last_rig_online) {
        s_last_rig_online = rig_on;
        const panel_cfg_t *cfg = btn_store_get_cfg();
        bool local_amp = cfg->amp.enabled && rig_on && (cfg->remote.role != REMOTE_ROLE_CLIENT);
        configure_amp_transport(local_amp);
        sync_sim_audio(now_ms);
    }
    remote_link_on_local_rig_state(st, now_ms);
#ifndef HEADLESS_ONLY
    if (!s_headless) {
        ui_panel_update_rig_state(st);
    }
    sim_hid_sc60_set_tx_led(st && st->is_tx);
#endif
}

#ifndef HEADLESS_ONLY
static void on_sc60_phone_toggle(void)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    const cat_rig_state_t *st = cat_engine_get_state();
    if (!cfg->headset.enabled || (st && st->swr_tripped)) return;
    if (cfg->remote.role == REMOTE_ROLE_CLIENT && remote_link_is_other_tx_active()) {
        printf("[SC60] Ignored headset button (another station is transmitting)\n");
        fflush(stdout);
        return;
    }

    const char *cmd = (st && st->is_tx) ? cfg->headset.cmd_mox_off : cfg->headset.cmd_mox_on;
    if (cmd && cmd[0] != '\0') {
        char full_cmd[80];
        size_t clen = strlen(cmd);
        if (clen > 0 && cmd[clen - 1] == ';') {
            snprintf(full_cmd, sizeof(full_cmd), "%sTX;", cmd);
        } else {
            snprintf(full_cmd, sizeof(full_cmd), "%s;TX;", cmd);
        }
        if (cfg->remote.role == REMOTE_ROLE_CLIENT) {
            if (s_log_cat) {
                printf("[SC60 REMOTE MOX CAT TX] %s\n", full_cmd);
                fflush(stdout);
            }
            remote_link_send_cat(full_cmd, strlen(full_cmd));
            return;
        }
        if (s_log_cat) {
            printf("[SC60 MOX CAT TX] %s\n", full_cmd);
            fflush(stdout);
        }
        cat_engine_send_cmd(full_cmd);
    }
}
#endif

static void on_amp_cat_tx(const char *cat_cmd, void *user_ctx)
{
    (void)user_ctx;
    printf("[AMP INTERLOCK CAT TX] %s\n", cat_cmd);
    fflush(stdout);
    cat_engine_send_cmd(cat_cmd);
}

static void on_amp_state_changed(const amp_status_t *st, void *user_ctx)
{
    (void)user_ctx;
    remote_link_on_local_amp_state(st, sim_now_ms());
#ifndef HEADLESS_ONLY
    if (!s_headless) {
        ui_panel_update_amp_state(st);
    }
#endif
}

static void on_sim_amp_remote_ctrl(uint8_t ctrl_type, void *user_ctx)
{
    (void)user_ctx;
    (void)remote_link_send_ctrl(ctrl_type, 0, 0);
}

static void on_sim_remote_scope_hw(bool active, uint32_t if_hz, uint32_t sample_rate_hz,
                                   int16_t gain_db10, int16_t ppm, void *user_ctx)
{
    (void)user_ctx;
    sim_rtlsdr_configure(active, if_hz, sample_rate_hz, gain_db10, ppm);
}

static void on_sim_remote_cat_rx(const char *cat_cmd, void *user_ctx)
{
    (void)user_ctx;
    if (s_log_cat) {
        printf("[REMOTE CAT RX] %s\n", cat_cmd);
        fflush(stdout);
    }
    cat_engine_send_cmd(cat_cmd);
}

static void on_sim_remote_status(const remote_status_t *st, void *user_ctx)
{
    (void)user_ctx;
    if (st && st->role == REMOTE_ROLE_SERVER) {
        bool want = compute_want_audio();
        if (want != sim_audio_is_active()) {
            uint32_t now_ms = sim_now_ms();
            if (!want || (now_ms - s_last_audio_retry_ms) >= 3000U || s_last_audio_retry_ms == 0U) {
                sync_sim_audio(now_ms);
            }
        }
    }
#ifndef HEADLESS_ONLY
    if (!s_headless) {
        ui_panel_update_remote_state(st);
    }
#endif
}

static void on_sim_cat_remote_ctrl(uint8_t ctrl_type, uint32_t arg0, uint32_t arg1, void *user_ctx)
{
    (void)user_ctx;
    (void)remote_link_send_ctrl(ctrl_type, arg0, arg1);
}

static int on_sim_cat_remote_tx(const char *data, size_t len, void *user_ctx)
{
    (void)user_ctx;
    return remote_link_send_cat(data, len);
}

static void on_sim_cat_rx_frame(const char *frame, size_t len, void *user_ctx)
{
    (void)user_ctx;
    remote_link_on_local_cat_frame(frame, len);
}

#ifndef HEADLESS_ONLY
static void on_sim_remote_cfg_changed(void)
{
    const panel_cfg_t *cfg = btn_store_get_cfg();
    bool local_amp = cfg->amp.enabled && cat_engine_get_state()->online &&
                     (cfg->remote.role != REMOTE_ROLE_CLIENT);
    configure_amp_transport(local_amp);
    uint32_t now_ms = sim_now_ms();
    remote_link_apply_config(&cfg->remote, now_ms);
    update_dvs_rx_mute(cat_engine_get_state());
    sync_sim_audio(now_ms);
    panel_json_save_file(SIM_JSON_PATH);
}

static void on_sim_http_toggle(bool enable)
{
    sim_http_set_enabled(enable);
    panel_json_save_file(SIM_JSON_PATH);
}

static void on_sim_standby(bool sleeping)
{
    printf("[STANDBY] Display %s\n", sleeping ? "SLEEPING (tap/swipe to wake)" : "AWAKE");
    fflush(stdout);
}

static void on_sim_quiesce(bool quiesce)
{
    if (s_headless || s_sim_quiesced == quiesce) return;
    const panel_cfg_t *cfg = btn_store_get_cfg();
    uint32_t now_ms = sim_now_ms();
    s_sim_quiesced = quiesce;
    if (quiesce) {
        printf("[QUIESCE] Tier 2 quiesce active (:9911 closed, HTTP/audio/amp paused - tap to wake)\n");
        fflush(stdout);
        remote_link_shutdown();
        sim_http_set_enabled(false);
        configure_amp_transport(false);
        sim_audio_configure(false, cfg->remote.role);
        cat_engine_set_polling(false, 125);
    } else {
        printf("[QUIESCE] Resuming from Tier 2 quiesce\n");
        fflush(stdout);
        cat_engine_set_polling(s_serial_fd >= 0, 125);
        remote_link_apply_config(&cfg->remote, now_ms);
        bool local_amp = cfg->amp.enabled && cat_engine_get_state()->online &&
                         (cfg->remote.role != REMOTE_ROLE_CLIENT);
        configure_amp_transport(local_amp);
        sync_sim_audio(now_ms);
        if (cfg->http_enabled) {
            sim_http_init(SIM_HTTP_PORT, SIM_JSON_PATH);
        }
    }
}

static void on_sim_scope_cfg(bool active, uint32_t if_hz, uint32_t sample_rate_hz,
                             int16_t gain_db10, int16_t ppm)
{
    sim_rtlsdr_configure(active, if_hz, sample_rate_hz, gain_db10, ppm);
}
#endif

static void print_cli_usage(const char *prog)
{
    printf(
        "Usage: %s [OPTIONS] [RADIO_SERIAL_DEV]\n"
        "\n"
        "FT-991A Remote HMI Controller & Headless Shack Server\n"
        "\n"
        "Positional arguments:\n"
        "  RADIO_SERIAL_DEV      FT-991A CAT serial port @ 38400 8N1 (e.g. /dev/ttyRADIO0)\n"
        "\n"
        "Options:\n"
        "  --server              Run headless CLI shack server (no SDL/LVGL GUI, role=SERVER)\n"
        "  --amp-serial <DEV>    Use SmartLinear amp via USB serial @ 115200 8N1 (e.g. /dev/ttyAMP0)\n"
        "  --amp-ws <IP>         Use SmartLinear amp via WebSocket (ws://<IP>/ws, safe timings)\n"
        "  --log-cat             Enable verbose CAT command logging (default: off)\n"
        "  -h, --help, -?        Show this help message and exit\n"
        "\n"
        "Notes:\n"
        "  - Config file: %s (also editable live via http://<host>:%u)\n"
        "  - Remote link: TCP/UDP port 9911 (configurable in %s)\n"
        "  - --amp-serial and --amp-ws are mutually exclusive startup overrides (not persisted\n"
        "    until saved from the Web Configurator).\n"
        "  - Env overrides: FT991A_AUDIO_DEV=<dev>, FT991A_AUDIO_SAMPLES=<240..2400>, SDL_AUDIODRIVER=alsa\n"
#ifdef HEADLESS_ONLY
        "  - Built with HEADLESS_ONLY=1 (CLI shack server only; --server is implicit).\n"
#endif
        "\n"
        "Examples:\n"
        "  %s --server /dev/ttyRADIO0 --amp-serial /dev/ttyAMP0\n"
        "  %s --server /dev/ttyRADIO0 --amp-ws 172.16.6.182\n"
        "  %s /dev/ttyRADIO0\n",
        prog, SIM_JSON_PATH, (unsigned)SIM_HTTP_PORT, SIM_JSON_PATH,
        prog, prog, prog);
}

int main(int argc, char **argv)
{
    const char *serial_dev = NULL;
    const char *cli_amp_serial = NULL;
    const char *cli_amp_ws = NULL;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-h") == 0 ||
            strcmp(argv[i], "--help") == 0 ||
            strcmp(argv[i], "-?") == 0) {
            print_cli_usage(argv[0]);
            return 0;
        } else if (strcmp(argv[i], "--server") == 0) {
            s_headless = true;
        } else if (strcmp(argv[i], "--log-cat") == 0) {
            s_log_cat = true;
        } else if (strcmp(argv[i], "--amp-serial") == 0) {
            if ((i + 1) >= argc || argv[i + 1][0] == '\0') {
                fprintf(stderr, "Error: --amp-serial requires a device path (try --help)\n");
                return 1;
            }
            cli_amp_serial = argv[++i];
        } else if (strcmp(argv[i], "--amp-ws") == 0) {
            if ((i + 1) >= argc || argv[i + 1][0] == '\0') {
                fprintf(stderr, "Error: --amp-ws requires an IP address (try --help)\n");
                return 1;
            }
            cli_amp_ws = argv[++i];
        } else if (argv[i][0] == '-') {
            fprintf(stderr, "Error: unknown option '%s' (try --help)\n", argv[i]);
            return 1;
        } else {
            serial_dev = argv[i];
        }
    }

    if (cli_amp_serial && cli_amp_ws) {
        fprintf(stderr, "Error: --amp-serial and --amp-ws are mutually exclusive\n");
        return 1;
    }

    signal(SIGINT,  on_sig_quit);
    signal(SIGTERM, on_sig_quit);

    s_serial_dev = serial_dev;

    btn_store_init_defaults();
    if (!panel_json_load_file(SIM_JSON_PATH)) {
        panel_json_save_file(SIM_JSON_PATH);
        printf("Created default %s\n", SIM_JSON_PATH);
    } else {
        printf("Loaded button banks from %s\n", SIM_JSON_PATH);
    }

    {
        panel_cfg_t *cfg = btn_store_get_cfg();
        if (cli_amp_serial) {
            cfg->amp.enabled = true;
            cfg->amp.transport = AMP_TRANSPORT_SERIAL;
            snprintf(cfg->amp.serial_dev, sizeof(cfg->amp.serial_dev), "%s", cli_amp_serial);
        } else if (cli_amp_ws) {
            cfg->amp.enabled = true;
            cfg->amp.transport = AMP_TRANSPORT_WS;
            snprintf(cfg->amp.ip, sizeof(cfg->amp.ip), "%s", cli_amp_ws);
        }
    }

    if (s_headless) {
        panel_cfg_t *cfg = btn_store_get_cfg();
        cfg->remote.role = REMOTE_ROLE_SERVER;
        printf("[SERVER] Headless CLI mode active (no GUI, role=SERVER, port=%u, amp=%s:%s%s)\n",
               (unsigned)(cfg->remote.port ? cfg->remote.port : REMOTE_DEFAULT_PORT),
               !cfg->amp.enabled ? "off" :
               (cfg->amp.transport == AMP_TRANSPORT_SERIAL ? "serial" : "ws"),
               !cfg->amp.enabled ? "-" :
               (cfg->amp.transport == AMP_TRANSPORT_SERIAL ? cfg->amp.serial_dev : cfg->amp.ip),
               s_log_cat ? ", cat_log=on" : "");
        fflush(stdout);
    }
#ifndef HEADLESS_ONLY
    else {
        lv_init();
        lv_tick_set_cb(SDL_GetTicks);

        lv_display_t *disp = lv_sdl_window_create(1024, 600);
        lv_sdl_window_set_title(disp, "JC1060P470C (1024x600) - FT-991A CAT Controller Simulator");
        lv_sdl_mouse_create();

        ui_panel_init(on_ui_btn_cat_tx);
        ui_panel_set_http_toggle_cb(on_sim_http_toggle);
        ui_panel_set_standby_cb(on_sim_standby);
        ui_panel_set_quiesce_cb(on_sim_quiesce);
        ui_panel_set_remote_cfg_cb(on_sim_remote_cfg_changed);
        ui_panel_set_scope_cfg_cb(on_sim_scope_cfg);
    }
#endif

    sim_rtlsdr_init();
    s_last_sdr_present = sim_rtlsdr_is_present();
#ifndef HEADLESS_ONLY
    if (!s_headless) {
        ui_panel_set_scope_available(s_last_sdr_present);
    }
#endif

    cat_engine_init(serial_transport_tx, &s_serial_fd);
    cat_engine_set_state_cb(on_rig_state_changed, NULL);
    cat_engine_set_remote_ctrl_cb(on_sim_cat_remote_ctrl, NULL);
    cat_engine_set_remote_cat_tx_cb(on_sim_cat_remote_tx, NULL);
    cat_engine_set_rx_frame_cb(on_sim_cat_rx_frame, NULL);
    cat_engine_set_polling(false, 125);
    if (s_serial_dev) {
        try_open_radio_serial(sim_now_ms());
    }
    sim_amp_ws_init();
    sim_amp_serial_init();
    amp_client_init(sim_amp_ws_send_bin, NULL, on_amp_cat_tx, NULL);
    amp_client_set_ws_close_cb(sim_amp_ws_force_close, NULL);
    amp_client_set_remote_ctrl_cb(on_sim_amp_remote_ctrl, NULL);
    amp_client_set_state_cb(on_amp_state_changed, NULL);

    remote_link_init(on_sim_remote_cat_rx, NULL);
    remote_link_set_status_cb(on_sim_remote_status, NULL);
    remote_link_set_scope_hw_cb(on_sim_remote_scope_hw, NULL);
    remote_link_set_local_sdr_present(s_last_sdr_present);
    remote_link_apply_config(&btn_store_get_cfg()->remote, sim_now_ms());
    {
        const panel_cfg_t *cfg = btn_store_get_cfg();
        configure_amp_transport(false);
        s_audio_inited = true;
        sim_audio_init(compute_want_audio(), cfg->remote.role);
#ifndef HEADLESS_ONLY
        if (!s_headless) {
            sim_hid_sc60_init(on_sc60_phone_toggle);
        }
#endif
    }

    if (btn_store_get_cfg()->http_enabled) {
        sim_http_init(SIM_HTTP_PORT, SIM_JSON_PATH);
    }

    {
        char lan_addr[64];
        get_lan_ipv4_url(lan_addr, sizeof(lan_addr), SIM_HTTP_PORT);
        if (s_headless) {
            printf("[SERVER] Web Configurator: http://%s\n", lan_addr);
            fflush(stdout);
        }
#ifndef HEADLESS_ONLY
        else {
            ui_panel_set_net_status(lan_addr);
        }
#endif
    }

    bool     sel_have = false;
    int      sel_rc = 0;
    fd_set   sel_rfds, sel_wfds;
    int      sel_serial_fd = -1;
    int      sel_amp_fd = -1;
    int      sel_aws_fd = -1;
    int      sel_wake_fd = -1;
    int      sel_rl_fds[16];
    int      sel_rl_n = 0;
    int      sel_http_fds[4];
    int      sel_http_n = 0;
    uint32_t last_aws_poll_ms = 0;
    FD_ZERO(&sel_rfds);
    FD_ZERO(&sel_wfds);

    while (!s_quit) {
#ifndef HEADLESS_ONLY
        if (!s_headless && s_sim_quiesced) {
            uint32_t sleep_ms = lv_timer_handler();
            if (sleep_ms > 25) sleep_ms = 25;
            usleep(sleep_ms * 1000);
            continue;
        }
#endif

        uint32_t now_ms = sim_now_ms();
        bool gated = (s_headless && sel_have);
        bool rdy   = (gated && sel_rc > 0);

        if (rdy && sel_wake_fd >= 0 && FD_ISSET(sel_wake_fd, &sel_rfds)) {
            sim_audio_drain_wake();
        }

        if (!gated || s_serial_fd < 0 || s_serial_tx_fault ||
            (rdy && sel_serial_fd >= 0 && sel_serial_fd == s_serial_fd &&
             FD_ISSET(sel_serial_fd, &sel_rfds))) {
            poll_radio_serial(now_ms);
        }

        int cur_aws_fd = sim_amp_ws_get_fd();
        if (!gated || cur_aws_fd < 0 ||
            (rdy && sel_aws_fd >= 0 && sel_aws_fd == cur_aws_fd &&
             (FD_ISSET(sel_aws_fd, &sel_rfds) || FD_ISSET(sel_aws_fd, &sel_wfds))) ||
            (now_ms - last_aws_poll_ms) >= 500U) {
            last_aws_poll_ms = now_ms;
            sim_amp_ws_poll(now_ms);
        }

        int cur_amp_fd = sim_amp_serial_get_fd();
        if (!gated || cur_amp_fd < 0 ||
            (rdy && sel_amp_fd >= 0 && sel_amp_fd == cur_amp_fd &&
             FD_ISSET(sel_amp_fd, &sel_rfds))) {
            sim_amp_serial_poll(now_ms);
        }
#ifndef HEADLESS_ONLY
        if (!s_headless) {
            sim_hid_sc60_poll(now_ms);
        }
#endif
        if (!sim_rtlsdr_is_live_hw() && (now_ms - s_last_sdr_probe_ms) >= 3000U) {
            s_last_sdr_probe_ms = now_ms;
            bool present = sim_rtlsdr_is_present();
            if (present != s_last_sdr_present) {
                s_last_sdr_present = present;
                remote_link_set_local_sdr_present(present);
#ifndef HEADLESS_ONLY
                if (!s_headless) {
                    ui_panel_set_scope_available(present);
                }
#endif
            }
        }
        sim_rtlsdr_poll(now_ms, cat_engine_get_state()->vfo_a_hz);

        if (gated) {
            int ready_rl[16];
            int ready_rl_n = 0;
            if (rdy) {
                for (int i = 0; i < sel_rl_n; i++) {
                    if (sel_rl_fds[i] >= 0 && FD_ISSET(sel_rl_fds[i], &sel_rfds)) {
                        ready_rl[ready_rl_n++] = sel_rl_fds[i];
                    }
                }
            }
            remote_link_tick_ex(now_ms, ready_rl, ready_rl_n);
        } else {
            remote_link_tick(now_ms);
        }
        amp_client_tick(now_ms);
        cat_engine_tick(now_ms);
        if (btn_store_get_cfg()->remote.role == REMOTE_ROLE_SERVER &&
            compute_want_audio() && !sim_audio_is_active() &&
            (now_ms - s_last_audio_retry_ms) >= 3000U) {
            sync_sim_audio(now_ms);
        }
#ifndef HEADLESS_ONLY
        if (!s_headless) {
            ui_panel_tick();
        }
#endif

        bool http_rdy = !gated;
        if (gated && rdy) {
            for (int i = 0; i < sel_http_n; i++) {
                if (sel_http_fds[i] >= 0 && FD_ISSET(sel_http_fds[i], &sel_rfds)) {
                    http_rdy = true;
                    break;
                }
            }
        }
        if (http_rdy && sim_http_poll()) {
            panel_cfg_t *cfg = btn_store_get_cfg();
            if (s_headless) {
                /* Headless CLI stays strictly in SERVER mode */
                cfg->remote.role = REMOTE_ROLE_SERVER;
            }
            bool local_amp = cfg->amp.enabled && cat_engine_get_state()->online && (cfg->remote.role != REMOTE_ROLE_CLIENT);
            configure_amp_transport(local_amp);
            remote_link_apply_config(&cfg->remote, now_ms);
            update_dvs_rx_mute(cat_engine_get_state());
            sync_sim_audio(now_ms);
#ifndef HEADLESS_ONLY
            if (!s_headless) {
                ui_panel_reload_all();
            }
#endif
        }

        if (s_headless) {
            FD_ZERO(&sel_rfds);
            FD_ZERO(&sel_wfds);
            int max_fd = -1;
            bool has_wfds = false;

            sel_serial_fd = s_serial_fd;
            if (sel_serial_fd >= 0) {
                FD_SET(sel_serial_fd, &sel_rfds);
                if (sel_serial_fd > max_fd) max_fd = sel_serial_fd;
            }
            sel_amp_fd = sim_amp_serial_get_fd();
            if (sel_amp_fd >= 0) {
                FD_SET(sel_amp_fd, &sel_rfds);
                if (sel_amp_fd > max_fd) max_fd = sel_amp_fd;
            }
            sel_aws_fd = sim_amp_ws_get_fd();
            if (sel_aws_fd >= 0) {
                FD_SET(sel_aws_fd, &sel_rfds);
                if (sim_amp_ws_is_connecting()) {
                    FD_SET(sel_aws_fd, &sel_wfds);
                    has_wfds = true;
                }
                if (sel_aws_fd > max_fd) max_fd = sel_aws_fd;
            }
            sel_wake_fd = sim_audio_get_wake_fd();
            if (sel_wake_fd >= 0) {
                FD_SET(sel_wake_fd, &sel_rfds);
                if (sel_wake_fd > max_fd) max_fd = sel_wake_fd;
            }
            sel_rl_n = remote_link_get_poll_fds(sel_rl_fds, 16);
            for (int i = 0; i < sel_rl_n; i++) {
                if (sel_rl_fds[i] >= 0) {
                    FD_SET(sel_rl_fds[i], &sel_rfds);
                    if (sel_rl_fds[i] > max_fd) max_fd = sel_rl_fds[i];
                }
            }
            sel_http_n = sim_http_get_poll_fds(sel_http_fds, 4);
            for (int i = 0; i < sel_http_n; i++) {
                if (sel_http_fds[i] >= 0) {
                    FD_SET(sel_http_fds[i], &sel_rfds);
                    if (sel_http_fds[i] > max_fd) max_fd = sel_http_fds[i];
                }
            }

            const cat_rig_state_t *rig_now = cat_engine_get_state();
            const remote_status_t *rs_now  = remote_link_get_status();
            uint32_t tmo_ms = remote_link_next_timeout_ms(sim_now_ms());
            if (sim_audio_is_active() && sel_wake_fd < 0 && tmo_ms > 5U) {
                tmo_ms = 5U; /* SDL2 fallback has no ALSA capture wake pipe */
            } else if (rig_now && rig_now->scope_mode && tmo_ms > 10U) {
                tmo_ms = 10U;
            } else if (rs_now && rs_now->connected && tmo_ms > 15U) {
                tmo_ms = 15U;
            } else if (tmo_ms > 25U) {
                tmo_ms = 25U;
            }
            if (s_serial_tx_fault && tmo_ms > 1U) {
                tmo_ms = 1U;
            }

            long tmo_us = (long)tmo_ms * 1000L;
            if (max_fd >= 0) {
                struct timeval tv = { 0, tmo_us };
                sel_rc = select(max_fd + 1, &sel_rfds, has_wfds ? &sel_wfds : NULL, NULL, &tv);
            } else {
                usleep((useconds_t)tmo_us);
                sel_rc = 0;
            }
            sel_have = true;
        }
#ifndef HEADLESS_ONLY
        else {
            uint32_t sleep_ms = lv_timer_handler();
            if (sleep_ms > 10) sleep_ms = 10;
            usleep(sleep_ms * 1000);
        }
#endif
    }

    printf("\n[SIM] Shutting down cleanly...\n");
    fflush(stdout);
    configure_amp_transport(false);
    remote_link_shutdown();
    sim_rtlsdr_shutdown();
#ifndef HEADLESS_ONLY
    if (!s_headless) {
        sim_hid_sc60_shutdown();
    }
#endif
    sim_audio_shutdown();
    if (s_serial_fd >= 0) {
        close(s_serial_fd);
    }
    return 0;
}

