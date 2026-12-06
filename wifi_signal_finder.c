#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_serial.h>
#include <furi_hal_vibro.h>
#include <gui/gui.h>
#include <input/input.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>

#define UART_BAUD 115200
#define MAX_APS 32
#define ESSID_MAX 33
#define BSSID_LEN 18
#define LINE_BUF_MAX 192
#define RX_RING_CAP 1024
#define RSSI_HIST_LEN 28
#define SORT_INTERVAL_TICKS 1500
#define LIVE_WINDOW_TICKS 1600
#define FINDER_REFRESH_TICKS 1150
#define STOP_TO_SCAN_GAP_TICKS 60

typedef enum {
    ScreenMainMenu = 0,
    ScreenApList,
    ScreenSelectAp,
    ScreenApInfo,
    ScreenFinder,
} ScreenMode;

typedef enum {
    MainItemScan = 0,
    MainItemListAp,
    MainItemSelectAp,
    MainItemInfo,
    MainItemFinder,
    MainItemAlert,
    MainItemReset,
    MainItemCount,
} MainMenuItem;

typedef enum {
    TempHold = 0,
    TempHot,
    TempColder,
} TempState;

typedef struct {
    bool used;
    char bssid[BSSID_LEN];
    char essid[ESSID_MAX];
    int16_t rssi;
    int16_t prev_rssi;
    int16_t peak_rssi;
    int16_t delta_rssi;
    int16_t hist[RSSI_HIST_LEN];
    uint8_t hist_count;
    uint8_t hist_pos;
    uint8_t channel;
    uint8_t temp_hold_ticks;
    TempState temp;
    uint32_t last_seen_tick;
} ApEntry;

typedef struct {
    FuriMutex* mutex;
    FuriThread* rx_thread;
    FuriHalSerialHandle* serial;
    FuriStreamBuffer* rx_stream;
    FuriMessageQueue* event_queue;
    ViewPort* view_port;
    Gui* gui;
    volatile bool running;

    ScreenMode screen;
    MainMenuItem main_idx;
    uint8_t scan_cmd_opt; // 0 = ap, 1 = stop
    bool scanning;
    bool vibro_enabled;
    uint32_t vibro_until_tick;

    ApEntry aps[MAX_APS];
    size_t ap_count;
    uint32_t last_sort_tick;
    uint32_t last_cycle_tick;
    bool pending_scan_after_stop;
    uint32_t stop_sent_tick;

    size_t list_cursor;
    size_t browse_idx;
    char selected_bssid[2][BSSID_LEN];
    uint8_t selected_count;
    char single_bssid[BSSID_LEN];

    uint8_t finder_focus;
    uint8_t info_focus;
    uint32_t anim_tick;

    char line_buf[LINE_BUF_MAX];
    size_t line_len;
} AppState;

static const char* rssi_quality_en(int16_t rssi) {
    if(rssi >= -50) return "Excellent";
    if(rssi >= -60) return "Very Good";
    if(rssi >= -70) return "Good";
    if(rssi >= -80) return "Fair";
    return "Weak";
}

static const char* rssi_quality_short(int16_t rssi) {
    if(rssi >= -50) return "EXC";
    if(rssi >= -60) return "V.GD";
    if(rssi >= -70) return "GOOD";
    if(rssi >= -80) return "FAIR";
    return "WEAK";
}

static uint16_t channel_to_freq_mhz(uint8_t ch) {
    if(ch >= 1 && ch <= 13) return (uint16_t)(2407 + (ch * 5));
    if(ch == 14) return 2484;
    if(ch >= 36 && ch <= 177) return (uint16_t)(5000 + (ch * 5));
    return 0;
}

static const char* temp_label(TempState t) {
    if(t == TempHot) return "HOT";
    if(t == TempColder) return "COLD";
    return "HOLD";
}

static void trim_ws(char* str) {
    if(!str) return;
    size_t len = strlen(str);
    while(len > 0 && (str[len - 1] == ' ' || str[len - 1] == '\r' || str[len - 1] == '\n' ||
                       str[len - 1] == '\t')) {
        str[len - 1] = '\0';
        len--;
    }
}

static const char* find_ci(const char* h, const char* n) {
    if(!h || !n || !n[0]) return NULL;
    size_t n_len = strlen(n);
    for(const char* p = h; *p; p++) {
        size_t i = 0;
        while(i < n_len && p[i] &&
              tolower((unsigned char)p[i]) == tolower((unsigned char)n[i])) {
            i++;
        }
        if(i == n_len) return p;
    }
    return NULL;
}

static void send_cmd(AppState* app, const char* cmd) {
    if(!app || !app->running || !app->serial || !cmd) return;
    furi_hal_serial_tx(app->serial, (const uint8_t*)cmd, strlen(cmd));
    const uint8_t eol[2] = {'\r', '\n'};
    furi_hal_serial_tx(app->serial, eol, sizeof(eol));
}

static void rx_cb(FuriHalSerialHandle* handle, FuriHalSerialRxEvent event, void* ctx) {
    AppState* app = ctx;
    if(!app || !app->running || !app->rx_stream || !handle) return;
    if(event & FuriHalSerialRxEventData) {
        uint8_t buf[32];
        size_t i = 0;
        while(i < sizeof(buf) && furi_hal_serial_async_rx_available(handle)) {
            buf[i++] = furi_hal_serial_async_rx(handle);
        }
        if(i > 0 && app->running && app->rx_stream) {
            furi_stream_buffer_send(app->rx_stream, buf, i, 0);
        }
    }
}

static bool is_valid_bssid_token(const char* s, size_t len) {
    if(!s || len < 11 || len >= BSSID_LEN) return false;
    bool has_hex = false;
    for(size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)s[i];
        if(isxdigit(c)) {
            has_hex = true;
        } else if(c != ':' && c != '-') {
            return false;
        }
    }
    return has_hex;
}

static bool parse_ap_line(
    const char* line,
    int16_t* rssi_out,
    uint8_t* ch_out,
    char* bssid_out,
    char* essid_out) {
    if(!line || !rssi_out || !ch_out || !bssid_out || !essid_out) return false;

    const char* p_rssi = find_ci(line, "RSSI:");
    const char* p_ch = find_ci(line, "Ch:");
    const char* p_bssid = find_ci(line, "BSSID:");
    const char* p_essid = find_ci(line, "ESSID:");
    if(!p_essid) p_essid = find_ci(line, "SSID:");
    if(!p_rssi || !p_ch || !p_bssid || !p_essid) return false;

    int rssi = 0;
    int ch = 0;
    if(sscanf(p_rssi + 5, "%d", &rssi) != 1) return false;
    if(sscanf(p_ch + 3, "%d", &ch) != 1) return false;
    if(rssi < -120 || rssi > 0 || ch <= 0 || ch > 200) return false;

    const char* b_start = p_bssid + 6;
    while(*b_start == ' ') b_start++;
    size_t b_len = 0;
    while(b_start[b_len] && b_start[b_len] != ' ' && b_len < BSSID_LEN - 1) {
        b_len++;
    }
    if(!is_valid_bssid_token(b_start, b_len)) return false;
    memcpy(bssid_out, b_start, b_len);
    bssid_out[b_len] = '\0';

    const char* e_start = (find_ci(p_essid, "ESSID:") == p_essid) ? (p_essid + 6) :
                                                                         (p_essid + 5);
    if(*e_start == ' ') e_start++;
    snprintf(essid_out, ESSID_MAX, "%s", e_start);
    trim_ws(essid_out);
    if(essid_out[0] == '\0') {
        snprintf(essid_out, ESSID_MAX, "<Hidden>");
    }

    *rssi_out = (int16_t)rssi;
    *ch_out = (uint8_t)ch;
    return true;
}

static int find_by_bssid_locked(const AppState* app, const char* bssid) {
    if(!app || !bssid || !bssid[0]) return -1;
    size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;
    for(size_t i = 0; i < n; i++) {
        if(app->aps[i].used && strncmp(app->aps[i].bssid, bssid, BSSID_LEN) == 0) {
            return (int)i;
        }
    }
    return -1;
}

static int get_selected_slot_by_bssid(const AppState* app, const char* bssid) {
    if(!app || !bssid || !bssid[0]) return -1;
    uint8_t sel = (app->selected_count <= 2) ? app->selected_count : 2;
    for(uint8_t s = 0; s < sel; s++) {
        if(app->selected_bssid[s][0] &&
           strncmp(app->selected_bssid[s], bssid, BSSID_LEN) == 0) {
            return (int)s;
        }
    }
    return -1;
}

static void toggle_selected_bssid_locked(AppState* app, const char* bssid) {
    if(!app || !bssid || !bssid[0]) return;
    char bssid_copy[BSSID_LEN];
    snprintf(bssid_copy, sizeof(bssid_copy), "%s", bssid);

    int ex = get_selected_slot_by_bssid(app, bssid_copy);
    if(ex >= 0) {
        for(uint8_t s = (uint8_t)ex; s + 1 < app->selected_count && s + 1 < 2; s++) {
            memmove(app->selected_bssid[s], app->selected_bssid[s + 1], BSSID_LEN);
        }
        if(app->selected_count > 0) {
            app->selected_count--;
            app->selected_bssid[app->selected_count][0] = '\0';
        }
        return;
    }

    if(app->selected_count < 2) {
        memcpy(app->selected_bssid[app->selected_count], bssid_copy, BSSID_LEN);
        app->selected_count++;
    } else {
        memcpy(app->selected_bssid[0], app->selected_bssid[1], BSSID_LEN);
        memcpy(app->selected_bssid[1], bssid_copy, BSSID_LEN);
    }
}

static void push_rssi_hist(ApEntry* ap, int16_t rssi) {
    if(!ap) return;
    ap->hist[ap->hist_pos] = rssi;
    ap->hist_pos = (uint8_t)((ap->hist_pos + 1) % RSSI_HIST_LEN);
    if(ap->hist_count < RSSI_HIST_LEN) {
        ap->hist_count++;
    }
}

static size_t list_total_rows(const AppState* app) {
    if(!app) return 0;
    size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;
    return (app->screen == ScreenApList) ? (n + 1) : n;
}

static void sort_locked(AppState* app) {
    if(!app || app->ap_count <= 1) return;
    size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;

    char cur_bssid[BSSID_LEN] = {0};
    if(app->screen == ScreenApList) {
        if(app->list_cursor > 0 && (app->list_cursor - 1) < n) {
            snprintf(cur_bssid, BSSID_LEN, "%s", app->aps[app->list_cursor - 1].bssid);
        }
    } else if(app->list_cursor < n) {
        snprintf(cur_bssid, BSSID_LEN, "%s", app->aps[app->list_cursor].bssid);
    }

    char browse_bssid[BSSID_LEN] = {0};
    if(app->browse_idx < n) {
        snprintf(browse_bssid, BSSID_LEN, "%s", app->aps[app->browse_idx].bssid);
    }

    for(size_t i = 0; i < n; i++) {
        for(size_t j = i + 1; j < n; j++) {
            if(app->aps[j].rssi > app->aps[i].rssi) {
                ApEntry tmp = app->aps[i];
                app->aps[i] = app->aps[j];
                app->aps[j] = tmp;
            }
        }
    }

    if(cur_bssid[0]) {
        int c = find_by_bssid_locked(app, cur_bssid);
        if(c >= 0) {
            app->list_cursor = (app->screen == ScreenApList) ? (size_t)(c + 1) : (size_t)c;
        } else {
            app->list_cursor = 0;
        }
    } else if(app->screen != ScreenApList) {
        app->list_cursor = 0;
    }

    if(browse_bssid[0]) {
        int b = find_by_bssid_locked(app, browse_bssid);
        app->browse_idx = (b >= 0) ? (size_t)b : 0;
    } else {
        app->browse_idx = 0;
    }

    if(app->selected_count > 0 && app->finder_focus >= app->selected_count) {
        app->finder_focus = 0;
    }
    if(app->selected_count > 0 && app->info_focus >= app->selected_count) {
        app->info_focus = 0;
    }
}

static void request_scan_cycle_locked(AppState* app) {
    if(!app || !app->scanning) return;
    uint32_t now = furi_get_tick();
    app->last_cycle_tick = now;
    app->pending_scan_after_stop = true;
    app->stop_sent_tick = now;
    send_cmd(app, "stopscan");
}

static void service_scan_cycle_locked(AppState* app, uint32_t now) {
    if(!app) return;
    if(!app->scanning) {
        app->pending_scan_after_stop = false;
        return;
    }
    if(app->pending_scan_after_stop && (now - app->stop_sent_tick) >= STOP_TO_SCAN_GAP_TICKS) {
        app->pending_scan_after_stop = false;
        app->last_cycle_tick = now;
        send_cmd(app, "scanap");
    }
}

static void upsert_locked(
    AppState* app,
    const char* bssid,
    const char* essid,
    int16_t rssi,
    uint8_t ch) {
    if(!app || !bssid || !essid) return;
    uint32_t now = furi_get_tick();

    size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;
    for(size_t i = 0; i < n; i++) {
        if(app->aps[i].used && strncmp(app->aps[i].bssid, bssid, BSSID_LEN) == 0) {
            ApEntry* ap = &app->aps[i];
            int16_t diff = (int16_t)(rssi - ap->rssi);
            ap->delta_rssi = diff;
            ap->prev_rssi = ap->rssi;
            ap->rssi = rssi;
            ap->channel = ch;
            ap->last_seen_tick = now;
            push_rssi_hist(ap, rssi);

            if(rssi > ap->peak_rssi) {
                ap->peak_rssi = rssi;
            }
            if(diff >= 1) {
                ap->temp = TempHot;
                ap->temp_hold_ticks = 8;
                if(app->vibro_enabled && app->screen == ScreenFinder && diff >= 2) {
                    app->vibro_until_tick = now + 55;
                }
            } else if(diff <= -1) {
                ap->temp = TempColder;
                ap->temp_hold_ticks = 8;
            } else if(ap->temp_hold_ticks > 0) {
                ap->temp_hold_ticks--;
            } else {
                ap->temp = TempHold;
            }

            if(strcmp(essid, "<Hidden>") != 0) {
                snprintf(ap->essid, ESSID_MAX, "%s", essid);
            }
            return;
        }
    }

    if(app->ap_count < MAX_APS) {
        ApEntry* e = &app->aps[app->ap_count++];
        memset(e, 0, sizeof(*e));
        e->used = true;
        snprintf(e->bssid, BSSID_LEN, "%s", bssid);
        snprintf(e->essid, ESSID_MAX, "%s", essid);
        e->rssi = rssi;
        e->prev_rssi = rssi;
        e->peak_rssi = rssi;
        e->delta_rssi = 0;
        e->channel = ch;
        e->temp_hold_ticks = 0;
        e->temp = TempHold;
        e->last_seen_tick = now;
        push_rssi_hist(e, rssi);
    }
}

static void restart_scan_locked(AppState* app) {
    if(!app) return;
    memset(app->aps, 0, sizeof(app->aps));
    app->ap_count = 0;
    app->list_cursor = 0;
    app->browse_idx = 0;
    app->selected_bssid[0][0] = '\0';
    app->selected_bssid[1][0] = '\0';
    app->selected_count = 0;
    app->single_bssid[0] = '\0';
    app->finder_focus = 0;
    app->info_focus = 0;
    app->scan_cmd_opt = 0;
    app->scanning = true;
    uint32_t now = furi_get_tick();
    app->last_sort_tick = now;
    request_scan_cycle_locked(app);
}

static void apply_scan_opt_locked(AppState* app) {
    if(!app) return;
    if(app->scan_cmd_opt == 0) {
        restart_scan_locked(app);
    } else {
        app->scanning = false;
        app->pending_scan_after_stop = false;
        send_cmd(app, "stopscan");
    }
}

static void process_line(AppState* app, char* line) {
    if(!app || !app->running || !line) return;
    trim_ws(line);
    if(!line[0]) return;
    int16_t rssi = 0;
    uint8_t ch = 0;
    char bssid[BSSID_LEN] = {0};
    char essid[ESSID_MAX] = {0};
    if(parse_ap_line(line, &rssi, &ch, bssid, essid)) {
        if(app->running && app->mutex &&
           furi_mutex_acquire(app->mutex, furi_ms_to_ticks(30)) == FuriStatusOk) {
            if(app->running) {
                upsert_locked(app, bssid, essid, rssi, ch);
            }
            furi_mutex_release(app->mutex);
        }
        if(app->running && app->view_port) {
            view_port_update(app->view_port);
        }
    }
}

static int32_t rx_thread_fn(void* ctx) {
    AppState* app = ctx;
    if(!app) return 0;
    uint8_t ch = 0;
    while(app->running && app->rx_stream) {
        size_t got = furi_stream_buffer_receive(app->rx_stream, &ch, 1, furi_ms_to_ticks(50));
        if(!app->running) break;
        if(got == 1) {
            if(ch == '\n') {
                app->line_buf[app->line_len] = '\0';
                process_line(app, app->line_buf);
                app->line_len = 0;
            } else if(ch != '\r') {
                if(app->line_len < LINE_BUF_MAX - 1) {
                    app->line_buf[app->line_len++] = (char)ch;
                } else {
                    app->line_len = 0;
                }
            }
        }
    }
    return 0;
}

static void draw_scrollbar(Canvas* c, size_t total, size_t pos) {
    const uint8_t x = 125;
    const uint8_t y = 1;
    const uint8_t h = 62;
    canvas_draw_line(c, x + 1, y, x + 1, y + h);
    if(total <= 1) {
        canvas_draw_box(c, x, y, 3, h);
        return;
    }
    if(pos >= total) pos = total - 1;
    uint8_t thumb_h = (uint8_t)(h / total);
    if(thumb_h < 6) thumb_h = 6;
    if(thumb_h > h) thumb_h = h;
    uint8_t max_travel = (uint8_t)(h - thumb_h);
    uint8_t thumb_y = (uint8_t)(y + ((pos * max_travel) / (total - 1)));
    canvas_draw_box(c, x, thumb_y, 3, thumb_h);
}

static void draw_marauder_row(
    Canvas* c,
    uint8_t y,
    bool selected,
    const char* label,
    const char* right_val,
    bool inline_selector) {
    const uint8_t row_h = 15;
    if(selected) {
        canvas_set_color(c, ColorBlack);
        canvas_draw_box(c, 0, y, 122, row_h);
        canvas_set_color(c, ColorWhite);
    } else {
        canvas_set_color(c, ColorBlack);
    }

    canvas_set_font(c, FontPrimary);
    canvas_draw_str(c, 4, y + 11, label);

    if(right_val && right_val[0]) {
        char buf[24];
        if(inline_selector) {
            snprintf(buf, sizeof(buf), "< %s >", right_val);
        } else {
            snprintf(buf, sizeof(buf), "%s >", right_val);
        }
        uint8_t w = canvas_string_width(c, buf);
        uint8_t x = (w < 114) ? (uint8_t)(120 - w) : 56;
        canvas_draw_str(c, x, y + 11, buf);
    }

    canvas_set_color(c, ColorBlack);
}

static void draw_name_fit(
    Canvas* c,
    uint8_t x,
    uint8_t y,
    uint8_t max_w,
    const char* text,
    bool scroll_active,
    uint32_t tick) {
    if(!text) return;
    char buf[ESSID_MAX];
    snprintf(buf, sizeof(buf), "%s", text);
    uint8_t text_w = canvas_string_width(c, buf);

    if(!scroll_active || text_w <= max_w) {
        while(canvas_string_width(c, buf) > max_w && strlen(buf) > 1) {
            buf[strlen(buf) - 1] = '\0';
        }
        canvas_draw_str(c, x, y, buf);
        return;
    }

    size_t len = strlen(buf);
    uint16_t shift = (uint16_t)((tick / 3) % (len + 4));
    if(shift < len) {
        canvas_draw_str(c, x, y, &buf[shift]);
    } else {
        canvas_draw_str(c, x, y, buf);
    }
}

static void draw_sparkline(Canvas* c, const ApEntry* ap, uint8_t x, uint8_t y, uint8_t w, uint8_t h) {
    canvas_draw_frame(c, x, y, w, h);
    if(!ap || ap->hist_count < 2 || w < 4 || h < 4) return;

    uint8_t count = ap->hist_count;
    if(count > RSSI_HIST_LEN) count = RSSI_HIST_LEN;
    uint8_t start = (uint8_t)((ap->hist_pos + RSSI_HIST_LEN - count) % RSSI_HIST_LEN);

    int16_t min_v = -95;
    int16_t max_v = -35;
    for(uint8_t k = 0; k < count; k++) {
        int16_t v = ap->hist[(start + k) % RSSI_HIST_LEN];
        if(v < min_v) min_v = v;
        if(v > max_v) max_v = v;
    }
    if(max_v - min_v < 8) {
        min_v = -90;
        max_v = -40;
    }

    uint8_t plot_x = (uint8_t)(x + 2);
    uint8_t plot_w = (uint8_t)(w - 4);
    uint8_t plot_top = (uint8_t)(y + 2);
    uint8_t plot_h = (uint8_t)(h - 4);

    uint8_t prev_px = 0;
    uint8_t prev_py = 0;
    for(uint8_t k = 0; k < count; k++) {
        int16_t v = ap->hist[(start + k) % RSSI_HIST_LEN];
        if(v < min_v) v = min_v;
        if(v > max_v) v = max_v;

        uint8_t px = (count > 1) ?
                         (uint8_t)(plot_x + (((uint32_t)k * plot_w) / (count - 1))) :
                         plot_x;
        uint8_t norm = (uint8_t)(((int32_t)(v - min_v) * plot_h) / (max_v - min_v));
        uint8_t py = (uint8_t)(plot_top + plot_h - norm);

        if(k > 0) {
            canvas_draw_line(c, prev_px, prev_py, px, py);
        }
        prev_px = px;
        prev_py = py;
    }
}

static void draw_radar_widget(Canvas* c, uint8_t cx, uint8_t cy, TempState temp, uint32_t tick) {
    canvas_draw_circle(c, cx, cy, 11);
    canvas_draw_circle(c, cx, cy, 6);

    canvas_draw_line(c, cx - 12, cy, cx - 8, cy);
    canvas_draw_line(c, cx + 8, cy, cx + 12, cy);
    canvas_draw_line(c, cx, cy - 12, cx, cy - 8);
    canvas_draw_line(c, cx, cy + 8, cx, cy + 12);

    uint8_t pulse_r = 2;
    if(temp == TempHot) {
        pulse_r = (uint8_t)(2 + (tick % 5));
    } else if(temp == TempColder) {
        pulse_r = (uint8_t)(6 - (tick % 4));
    }
    canvas_draw_circle(c, cx, cy, pulse_r);
    canvas_draw_dot(c, cx, cy);
}

static void draw_finder_detail(
    Canvas* c,
    const ApEntry* ap,
    const char* tag,
    uint32_t tick,
    uint32_t now_tick,
    bool scanning) {
    if(!ap) return;
    uint16_t mhz = channel_to_freq_mhz(ap->channel);
    bool is_live = ((now_tick - ap->last_seen_tick) <= LIVE_WINDOW_TICKS);
    const char* fresh = !scanning ? "PAUS" : (is_live ? "LIVE" : "SCAN");

    canvas_set_font(c, FontSecondary);
    char left_hdr[28];
    if(mhz > 0) {
        snprintf(left_hdr, sizeof(left_hdr), "%s %uMHz", tag, (unsigned)mhz);
    } else {
        snprintf(left_hdr, sizeof(left_hdr), "%s Ch:%u", tag, (unsigned)ap->channel);
    }
    canvas_draw_str(c, 0, 10, left_hdr);

    uint8_t fresh_w = canvas_string_width(c, fresh);
    uint8_t fresh_x = (fresh_w < 126) ? (uint8_t)(126 - fresh_w) : 0;
    canvas_draw_str(c, fresh_x, 10, fresh);
    canvas_draw_line(c, 0, 12, 127, 12);

    canvas_set_font(c, FontPrimary);
    draw_name_fit(c, 0, 23, 127, ap->essid, true, tick);

    canvas_set_font(c, FontBigNumbers);
    char rssi_b[12];
    snprintf(rssi_b, sizeof(rssi_b), "%d", ap->rssi);
    canvas_draw_str(c, 0, 45, rssi_b);

    canvas_set_font(c, FontSecondary);
    char trend_line[22];
    if(ap->delta_rssi > 0) {
        snprintf(trend_line, sizeof(trend_line), "%s +%d", temp_label(ap->temp), ap->delta_rssi);
    } else if(ap->delta_rssi < 0) {
        snprintf(trend_line, sizeof(trend_line), "%s %d", temp_label(ap->temp), ap->delta_rssi);
    } else {
        snprintf(trend_line, sizeof(trend_line), "%s 0", temp_label(ap->temp));
    }
    canvas_draw_str(c, 47, 32, trend_line);

    char sub[22];
    snprintf(sub, sizeof(sub), "Pk:%d %s", ap->peak_rssi, rssi_quality_short(ap->rssi));
    canvas_draw_str(c, 47, 43, sub);

    draw_radar_widget(c, 114, 36, ap->temp, tick);

    draw_sparkline(c, ap, 0, 49, 78, 15);
    char bot_r[16];
    snprintf(bot_r, sizeof(bot_r), "%ddBm", ap->rssi);
    uint8_t bot_w = canvas_string_width(c, bot_r);
    uint8_t bot_x = (bot_w < 46) ? (uint8_t)(127 - bot_w) : 81;
    canvas_draw_str(c, bot_x, 60, bot_r);
}

static void draw_ap_info_view(Canvas* c, const AppState* app, uint32_t now_tick) {
    if(!c || !app) return;
    canvas_set_font(c, FontSecondary);

    const ApEntry* ap = NULL;
    char title[36];
    size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;

    if(app->selected_count > 0) {
        uint8_t f = (app->info_focus < app->selected_count) ? app->info_focus : 0;
        int idx = find_by_bssid_locked(app, app->selected_bssid[f]);
        if(idx >= 0 && (size_t)idx < n) {
            ap = &app->aps[idx];
            snprintf(
                title,
                sizeof(title),
                "AP Info [%u/%u]",
                (unsigned)(f + 1),
                (unsigned)app->selected_count);
        }
    }

    if(!ap && n > 0) {
        size_t idx = (app->list_cursor > 0 && app->screen == ScreenApList) ? (app->list_cursor - 1) :
                     (app->list_cursor < n) ? app->list_cursor :
                                              0;
        ap = &app->aps[idx];
        snprintf(title, sizeof(title), "AP Info (Top)");
    } else if(!ap) {
        snprintf(title, sizeof(title), "AP Info");
    }

    canvas_draw_str(c, 0, 10, title);
    canvas_draw_line(c, 0, 12, 127, 12);

    if(!ap) {
        canvas_draw_str(c, 0, 28, "No AP data yet.");
        canvas_draw_str(c, 0, 42, "Start scan or select AP.");
        return;
    }

    draw_name_fit(c, 0, 22, 127, ap->essid, true, app->anim_tick);

    char mac_line[32];
    snprintf(mac_line, sizeof(mac_line), "MAC: %s", ap->bssid);
    canvas_draw_str(c, 0, 34, mac_line);

    uint16_t mhz = channel_to_freq_mhz(ap->channel);
    char ch_freq_line[44];
    if(mhz > 0) {
        snprintf(
            ch_freq_line,
            sizeof(ch_freq_line),
            "Ch:%u (%uMHz) %ddBm",
            (unsigned)ap->channel,
            (unsigned)mhz,
            ap->rssi);
    } else {
        snprintf(
            ch_freq_line,
            sizeof(ch_freq_line),
            "Ch:%u  RSSI:%d dBm",
            (unsigned)ap->channel,
            ap->rssi);
    }
    canvas_draw_str(c, 0, 46, ch_freq_line);

    uint32_t age_s = (now_tick - ap->last_seen_tick) / 1000;
    char qual_line[44];
    snprintf(
        qual_line,
        sizeof(qual_line),
        "%s | %s (%lus)",
        rssi_quality_en(ap->rssi),
        temp_label(ap->temp),
        (unsigned long)age_s);
    canvas_draw_str(c, 0, 58, qual_line);
}

static void draw_cb(Canvas* canvas, void* ctx) {
    AppState* app = ctx;
    if(!app || !app->running || !app->mutex) return;
    if(furi_mutex_acquire(app->mutex, furi_ms_to_ticks(25)) != FuriStatusOk) return;
    if(!app->running) {
        furi_mutex_release(app->mutex);
        return;
    }

    uint32_t now_tick = furi_get_tick();
    app->anim_tick++;
    canvas_clear(canvas);

    size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;

    if(app->screen == ScreenMainMenu) {
        char list_val[16];
        snprintf(list_val, sizeof(list_val), "ap (%zu)", n);

        char sel_val[16];
        snprintf(sel_val, sizeof(sel_val), "%u/2", (unsigned)app->selected_count);

        const char* scan_opt = (app->scan_cmd_opt == 0) ? "ap" : "stop";
        const char* alert_opt = app->vibro_enabled ? "vib" : "off";
        const char* labels[MainItemCount] = {
            "Scan", "List", "Select", "Info", "Finder", "Alert", "Reset"};
        const char* rvals[MainItemCount] = {
            scan_opt, list_val, sel_val, "ap", "hot/cold", alert_opt, "scan"};
        const bool sel_mode[MainItemCount] = {true, false, false, false, false, true, false};

        const size_t vis = 4;
        size_t start = (app->main_idx >= vis) ? (size_t)(app->main_idx - vis + 1) : 0;
        for(size_t row = 0; row < vis; row++) {
            size_t idx = start + row;
            if(idx >= MainItemCount) break;
            draw_marauder_row(
                canvas,
                (uint8_t)(row * 16),
                (idx == (size_t)app->main_idx),
                labels[idx],
                rvals[idx],
                sel_mode[idx]);
        }
        draw_scrollbar(canvas, MainItemCount, (size_t)app->main_idx);
        furi_mutex_release(app->mutex);
        return;
    }

    if(app->screen == ScreenApInfo) {
        draw_ap_info_view(canvas, app, now_tick);
        furi_mutex_release(app->mutex);
        return;
    }

    if(app->screen == ScreenApList || app->screen == ScreenSelectAp) {
        canvas_set_font(canvas, FontSecondary);
        char hdr[40];
        if(app->screen == ScreenSelectAp) {
            snprintf(hdr, sizeof(hdr), "Select ap (%u/2)", (unsigned)app->selected_count);
        } else {
            snprintf(
                hdr,
                sizeof(hdr),
                "List ap (%zu) %s",
                n,
                app->scanning ? "SCAN" : "PAUS");
        }
        canvas_draw_str(canvas, 0, 10, hdr);
        canvas_draw_line(canvas, 0, 12, 122, 12);

        size_t total_rows = list_total_rows(app);
        if(total_rows == 0) {
            canvas_set_font(canvas, FontPrimary);
            canvas_draw_str(canvas, 4, 30, app->scanning ? "Scanning APs..." : "Scan stopped");
            canvas_set_font(canvas, FontSecondary);
            canvas_draw_str(canvas, 4, 46, "Back: Menu  < / >: ap/stop");
            furi_mutex_release(app->mutex);
            return;
        }

        const size_t vis = 3;
        size_t start = (app->list_cursor >= vis) ? (app->list_cursor - vis + 1) : 0;
        for(size_t r = 0; r < vis; r++) {
            size_t row_idx = start + r;
            if(row_idx >= total_rows) break;
            bool is_cur = (row_idx == app->list_cursor);
            uint8_t ry = (uint8_t)(15 + r * 16);

            if(is_cur) {
                canvas_set_color(canvas, ColorBlack);
                canvas_draw_box(canvas, 0, ry, 122, 15);
                canvas_set_color(canvas, ColorWhite);
            } else {
                canvas_set_color(canvas, ColorBlack);
            }

            canvas_set_font(canvas, FontSecondary);
            if(app->screen == ScreenApList && row_idx == 0) {
                canvas_draw_str(canvas, 3, ry + 11, "[ Reset List & Scan ]");
            } else {
                size_t ap_i = (app->screen == ScreenApList) ? (row_idx - 1) : row_idx;
                if(ap_i < n) {
                    const ApEntry* ap = &app->aps[ap_i];
                    int slot = get_selected_slot_by_bssid(app, ap->bssid);
                    char prefix = (slot >= 0) ? (char)('1' + slot) : ' ';

                    char right_info[22];
                    snprintf(
                        right_info,
                        sizeof(right_info),
                        "%d %s",
                        ap->rssi,
                        rssi_quality_short(ap->rssi));
                    uint8_t right_w = canvas_string_width(canvas, right_info);

                    char left_prefix[4];
                    snprintf(left_prefix, sizeof(left_prefix), "%c", prefix);
                    uint8_t prefix_w = canvas_string_width(canvas, left_prefix);
                    canvas_draw_str(canvas, 2, ry + 11, left_prefix);

                    uint8_t name_x = (uint8_t)(2 + prefix_w + 1);
                    uint8_t right_x = (uint8_t)(120 - right_w);
                    uint8_t max_name_w =
                        (right_x > name_x + 4) ? (uint8_t)(right_x - name_x - 3) : 24;

                    draw_name_fit(
                        canvas,
                        name_x,
                        ry + 11,
                        max_name_w,
                        ap->essid,
                        is_cur,
                        app->anim_tick);
                    canvas_draw_str(canvas, right_x, ry + 11, right_info);
                }
            }
            canvas_set_color(canvas, ColorBlack);
        }
        draw_scrollbar(canvas, total_rows, app->list_cursor);
        furi_mutex_release(app->mutex);
        return;
    }

    // ScreenFinder
    if(app->single_bssid[0]) {
        int s_idx = find_by_bssid_locked(app, app->single_bssid);
        if(s_idx >= 0 && (size_t)s_idx < n) {
            draw_finder_detail(
                canvas, &app->aps[s_idx], "AP", app->anim_tick, now_tick, app->scanning);
            furi_mutex_release(app->mutex);
            return;
        }
    }

    if(app->selected_count == 0) {
        if(n > 0) {
            size_t b_idx = (app->browse_idx < n) ? app->browse_idx : 0;
            size_t shown_num = b_idx + 1;
            char btag[28];
            snprintf(btag, sizeof(btag), "#%zu/%zu", shown_num, n);
            draw_finder_detail(
                canvas, &app->aps[b_idx], btag, app->anim_tick, now_tick, app->scanning);
        } else {
            canvas_set_font(canvas, FontPrimary);
            canvas_draw_str(canvas, 4, 30, "No APs yet");
        }
        furi_mutex_release(app->mutex);
        return;
    }

    uint8_t f = (app->finder_focus < app->selected_count && app->finder_focus < 2) ?
                    app->finder_focus :
                    0;
    int f_idx = find_by_bssid_locked(app, app->selected_bssid[f]);
    if(f_idx >= 0 && (size_t)f_idx < n) {
        char ztag[12];
        snprintf(ztag, sizeof(ztag), "[%u]", (unsigned)(f + 1));
        draw_finder_detail(
            canvas, &app->aps[f_idx], ztag, app->anim_tick, now_tick, app->scanning);
    }

    furi_mutex_release(app->mutex);
}

static void reset_active_peak_locked(AppState* app) {
    if(!app) return;
    size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;
    ApEntry* ap = NULL;

    if(app->single_bssid[0]) {
        int idx = find_by_bssid_locked(app, app->single_bssid);
        if(idx >= 0 && (size_t)idx < n) ap = &app->aps[idx];
    } else if(app->selected_count > 0) {
        uint8_t f = (app->finder_focus < app->selected_count && app->finder_focus < 2) ?
                        app->finder_focus :
                        0;
        int idx = find_by_bssid_locked(app, app->selected_bssid[f]);
        if(idx >= 0 && (size_t)idx < n) ap = &app->aps[idx];
    } else if(n > 0) {
        size_t b_idx = (app->browse_idx < n) ? app->browse_idx : 0;
        ap = &app->aps[b_idx];
    }

    if(ap) {
        ap->peak_rssi = ap->rssi;
        ap->delta_rssi = 0;
        ap->temp_hold_ticks = 0;
        ap->temp = TempHold;
    }
}

static void input_cb(InputEvent* ev, void* ctx) {
    FuriMessageQueue* q = ctx;
    if(q && ev) {
        furi_message_queue_put(q, ev, 0);
    }
}

int32_t wifi_signal_finder_app(void* p) {
    UNUSED(p);
    AppState* app = malloc(sizeof(AppState));
    if(!app) return -1;
    memset(app, 0, sizeof(*app));
    app->running = true;
    app->scanning = true;
    app->vibro_enabled = true;
    uint32_t init_tick = furi_get_tick();
    app->last_sort_tick = init_tick;
    app->last_cycle_tick = init_tick;

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->rx_stream = furi_stream_buffer_alloc(RX_RING_CAP, 1);
    app->event_queue = furi_message_queue_alloc(16, sizeof(InputEvent));

    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if(app->serial) {
        furi_hal_serial_init(app->serial, UART_BAUD);
        furi_hal_serial_async_rx_start(app->serial, rx_cb, app, false);
    }

    app->rx_thread = furi_thread_alloc_ex("WifiFindRx", 8192, rx_thread_fn, app);
    if(app->rx_thread) {
        furi_thread_start(app->rx_thread);
    }
    send_cmd(app, "scanap");

    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, draw_cb, app);
    view_port_input_callback_set(app->view_port, input_cb, app->event_queue);

    app->gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    InputEvent ev;
    while(app->running) {
        if(furi_message_queue_get(app->event_queue, &ev, furi_ms_to_ticks(100)) == FuriStatusOk) {
            if(furi_mutex_acquire(app->mutex, furi_ms_to_ticks(100)) == FuriStatusOk) {
                if(ev.type == InputTypeLong && ev.key == InputKeyOk) {
                    if(app->screen == ScreenFinder) {
                        reset_active_peak_locked(app);
                    } else {
                        restart_scan_locked(app);
                    }
                } else if(ev.type == InputTypeShort) {
                    if(app->screen == ScreenMainMenu) {
                        if(ev.key == InputKeyBack) {
                            app->running = false;
                        } else if(ev.key == InputKeyUp) {
                            if(app->main_idx == 0) app->main_idx = MainItemCount - 1;
                            else app->main_idx--;
                        } else if(ev.key == InputKeyDown) {
                            app->main_idx = (MainMenuItem)((app->main_idx + 1) % MainItemCount);
                        } else if(ev.key == InputKeyLeft || ev.key == InputKeyRight) {
                            if(app->main_idx == MainItemScan) {
                                app->scan_cmd_opt = (app->scan_cmd_opt == 0) ? 1 : 0;
                            } else if(app->main_idx == MainItemAlert) {
                                app->vibro_enabled = !app->vibro_enabled;
                            }
                        } else if(ev.key == InputKeyOk) {
                            if(app->main_idx == MainItemScan) {
                                apply_scan_opt_locked(app);
                            } else if(app->main_idx == MainItemListAp) {
                                sort_locked(app);
                                app->list_cursor = 0;
                                app->screen = ScreenApList;
                            } else if(app->main_idx == MainItemSelectAp) {
                                sort_locked(app);
                                app->list_cursor = 0;
                                app->screen = ScreenSelectAp;
                            } else if(app->main_idx == MainItemInfo) {
                                app->info_focus = 0;
                                app->screen = ScreenApInfo;
                            } else if(app->main_idx == MainItemFinder) {
                                app->single_bssid[0] = '\0';
                                app->browse_idx = 0;
                                app->finder_focus = 0;
                                app->screen = ScreenFinder;
                                request_scan_cycle_locked(app);
                            } else if(app->main_idx == MainItemAlert) {
                                app->vibro_enabled = !app->vibro_enabled;
                            } else if(app->main_idx == MainItemReset) {
                                restart_scan_locked(app);
                            }
                        }
                    } else if(app->screen == ScreenApInfo) {
                        if(ev.key == InputKeyBack || ev.key == InputKeyLeft) {
                            app->screen = ScreenMainMenu;
                        } else if(app->selected_count == 2) {
                            if(ev.key == InputKeyUp) app->info_focus = 0;
                            else if(ev.key == InputKeyDown) app->info_focus = 1;
                        }
                    } else if(app->screen == ScreenApList || app->screen == ScreenSelectAp) {
                        size_t total_rows = list_total_rows(app);
                        size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;
                        if(ev.key == InputKeyBack) {
                            app->screen = ScreenMainMenu;
                        } else if(ev.key == InputKeyLeft || ev.key == InputKeyRight) {
                            app->scanning = !app->scanning;
                            app->scan_cmd_opt = app->scanning ? 0 : 1;
                            if(app->scanning) {
                                request_scan_cycle_locked(app);
                            } else {
                                app->pending_scan_after_stop = false;
                                send_cmd(app, "stopscan");
                            }
                        } else if(ev.key == InputKeyUp && app->list_cursor > 0) {
                            app->list_cursor--;
                        } else if(ev.key == InputKeyDown && total_rows > 0 &&
                                  app->list_cursor + 1 < total_rows) {
                            app->list_cursor++;
                        } else if(ev.key == InputKeyOk && total_rows > 0) {
                            if(app->screen == ScreenApList && app->list_cursor == 0) {
                                restart_scan_locked(app);
                            } else {
                                size_t ap_i = (app->screen == ScreenApList) ? (app->list_cursor - 1) :
                                                                            app->list_cursor;
                                if(ap_i < n) {
                                    if(app->screen == ScreenSelectAp) {
                                        toggle_selected_bssid_locked(app, app->aps[ap_i].bssid);
                                    } else {
                                        snprintf(
                                            app->single_bssid,
                                            BSSID_LEN,
                                            "%s",
                                            app->aps[ap_i].bssid);
                                        app->screen = ScreenFinder;
                                        request_scan_cycle_locked(app);
                                    }
                                }
                            }
                        }
                    } else if(app->screen == ScreenFinder) {
                        size_t n = (app->ap_count <= MAX_APS) ? app->ap_count : MAX_APS;
                        if(ev.key == InputKeyBack) {
                            app->single_bssid[0] = '\0';
                            app->screen = ScreenMainMenu;
                        } else if(ev.key == InputKeyLeft || ev.key == InputKeyRight) {
                            app->scanning = !app->scanning;
                            app->scan_cmd_opt = app->scanning ? 0 : 1;
                            if(app->scanning) {
                                request_scan_cycle_locked(app);
                            } else {
                                app->pending_scan_after_stop = false;
                                send_cmd(app, "stopscan");
                            }
                        } else if(!app->single_bssid[0] && app->selected_count == 2) {
                            if(ev.key == InputKeyUp) app->finder_focus = 0;
                            else if(ev.key == InputKeyDown) app->finder_focus = 1;
                        } else if(!app->single_bssid[0] && app->selected_count == 0 && n > 1) {
                            if(ev.key == InputKeyUp) {
                                app->browse_idx = (app->browse_idx == 0) ? (n - 1) :
                                                                          (app->browse_idx - 1);
                            } else if(ev.key == InputKeyDown) {
                                app->browse_idx = (app->browse_idx + 1) % n;
                            }
                        }
                    }
                }
                furi_mutex_release(app->mutex);
            }
        }

        if(app->running && app->mutex &&
           furi_mutex_acquire(app->mutex, furi_ms_to_ticks(20)) == FuriStatusOk) {
            uint32_t now = furi_get_tick();
            if(app->vibro_until_tick > 0 && now < app->vibro_until_tick) {
                furi_hal_vibro_on(true);
            } else {
                app->vibro_until_tick = 0;
                furi_hal_vibro_on(false);
            }

            service_scan_cycle_locked(app, now);

            if(app->screen != ScreenFinder && (now - app->last_sort_tick) >= SORT_INTERVAL_TICKS &&
               app->ap_count > 1) {
                sort_locked(app);
                app->last_sort_tick = now;
            }

            if(app->scanning && app->screen == ScreenFinder && !app->pending_scan_after_stop &&
               (now - app->last_cycle_tick) >= FINDER_REFRESH_TICKS) {
                request_scan_cycle_locked(app);
            }

            furi_mutex_release(app->mutex);
        }

        if(app->running && app->view_port) {
            view_port_update(app->view_port);
        }
    }

    furi_hal_vibro_on(false);
    app->running = false;
    if(app->serial) {
        furi_hal_serial_tx(app->serial, (const uint8_t*)"stopscan\r\n", 10);
        furi_hal_serial_async_rx_stop(app->serial);
    }

    if(app->rx_thread) {
        furi_thread_join(app->rx_thread);
        furi_thread_free(app->rx_thread);
        app->rx_thread = NULL;
    }

    if(app->serial) {
        furi_hal_serial_deinit(app->serial);
        furi_hal_serial_control_release(app->serial);
        app->serial = NULL;
    }

    if(app->gui && app->view_port) {
        view_port_enabled_set(app->view_port, false);
        gui_remove_view_port(app->gui, app->view_port);
        view_port_free(app->view_port);
        app->view_port = NULL;
        furi_record_close(RECORD_GUI);
        app->gui = NULL;
    }

    if(app->event_queue) {
        furi_message_queue_free(app->event_queue);
        app->event_queue = NULL;
    }
    if(app->rx_stream) {
        furi_stream_buffer_free(app->rx_stream);
        app->rx_stream = NULL;
    }
    if(app->mutex) {
        furi_mutex_free(app->mutex);
        app->mutex = NULL;
    }

    free(app);
    return 0;
}