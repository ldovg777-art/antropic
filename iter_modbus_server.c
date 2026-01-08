/*
 * iter_modbus_server.c
 * Версия v17: Объединённый релиз pH-метрии.
 * - Метод Ratio v36 (регистры 450-461, результаты 4100-4111)
 * - RTU настройки через Modbus (регистры 500-509)
 * - Немедленное переподключение RTU при изменении настроек
 * - Legacy Mirroring для SCADA (0x4000+)
 * - Проверка целостности по количеству параметров (MIN=30)
 * - Регистры статуса итерации 5000-5017 (пишет воркер)
 */

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <modbus/modbus.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>

#define PARAMS_FILE "/home/root/iter_params.txt"
#define SAVE_DELAY_SEC 3
#define MIN_PARSED_PARAMS 30

#define MODBUS_TCP_PORT 1502
#define MAX_CLIENTS 10
#define RTU_PORT        "/dev/ttyAP0"
#define RTU_BAUD        9600
#define RTU_PARITY      'N'
#define RTU_DATA_BIT    8
#define RTU_STOP_BIT    1
#define SLAVE_ID        1

#define MAX_PHASES 5
#define CHANNELS 8

/* AO Source codes */
#define AO_SRC_OFF   0
#define AO_SRC_PH    1
#define AO_SRC_C     2
#define AO_SRC_R1    3
#define AO_SRC_R2    4
#define AO_SRC_PH_R  5   /* pH метод Ratio */
#define AO_SRC_C_R   6   /* C% метод Ratio */
#define AO_SRC_C_ACID 7  /* C_acid метод Ratio */
#define AO_SRC_R     8   /* R отношение токов */
#define AO_SRC_MAX   8

/* Адресация INT области */
#define INT_HEADER_REGS 6
#define INT_PHASE_REGS_PER_PHASE 12
#define INT_HOLDING_REG_COUNT (INT_HEADER_REGS + MAX_PHASES * INT_PHASE_REGS_PER_PHASE)

/* Адресация FLOAT области */
#define FLOAT_HEADER_REGS 6
#define FLOAT_PHASE_REGS_PER_PHASE 12
#define FLOAT_BASE INT_HOLDING_REG_COUNT
#define FLOAT_HOLDING_REG_COUNT (FLOAT_HEADER_REGS + MAX_PHASES * FLOAT_PHASE_REGS_PER_PHASE)

/* Команды управления */
#define CONTROL_REG_ADDR (FLOAT_BASE + FLOAT_HOLDING_REG_COUNT)
#define CONTROL_REG_COUNT 2

/* Блоки настроек */
#define CALC_SETTINGS_START 200   
#define CALC_SETTINGS_END   999   

#define CHEM_SETTINGS_START 400   
#define CHEM_SETTINGS_COUNT 50    

/* Параметры метода Ratio v36 */
#define RATIO_SETTINGS_START 450
#define RATIO_SETTINGS_COUNT 12   /* 6 параметров × 2 регистра */

/* RTU Settings Registers (FLOAT32) */
#define RTU_SETTINGS_START  500
#define RTU_SETTINGS_COUNT  10    /* 5 параметров × 2 регистра */

/* Результаты */
#define RESULTS_START       1000  
#define RESULTS_COUNT       (CHANNELS * 2 + 8 + 2)

#define PHASE_RESULTS_START 3000  
#define PHASE_RESULTS_COUNT (MAX_PHASES * CHANNELS * 2)

#define CHEM_RESULTS_START  4000  
#define CHEM_RESULTS_COUNT  20    

/* Результаты метода Ratio */
#define RATIO_RESULTS_START 4100
#define RATIO_RESULTS_COUNT 12    /* R, pH_raw, pH, C, C_acid, C_alkali */

/* Регистры статуса итерации (пишет воркер) */
#define ITER_STATUS_BASE    5000
#define ITER_STATUS_COUNT   18    /* 9 параметров × 2 регистра */

#define TOTAL_REGS          20000

#define CMD_START 0x0001
#define CMD_STOP 0x0002
#define CMD_RESTART 0x0004

/* Допустимые значения baud rate */
static const int VALID_BAUDS[] = {9600, 19200, 38400, 57600, 115200};
#define VALID_BAUDS_COUNT 5

typedef struct {
    int start_mV; int end_mV; int step_mV; int period_ms; int settle_ms; int pause_ms;
} IterPhase;

typedef struct {
    IterPhase phases[MAX_PHASES];
    int num_phases;
    long repeats;
    float ch_k[CHANNELS];
    float ch_b[CHANNELS];
    float calc_k_sum;
    float calc_b_sum;
    float calc_alpha_c;
    float calc_deadband_acid;
    float calc_deadband_alkali;
    float calc_ph_neutral;
    float calc_k_acid;
    float calc_b_acid;
    float calc_k_alkali;
    float calc_b_alkali;
    float tok1_k;
    float tok2_k;
    float calc_alpha_redox1;
    float calc_alpha_redox2;
    float ao1_source;
    float ao1_min;
    float ao1_max;
    float ao2_source;
    float ao2_min;
    float ao2_max;
    float ao3_source;
    float ao3_min;
    float ao3_max;
    /* Параметры метода Ratio v36 */
    float ratio_k_acid;
    float ratio_b_acid;
    float ratio_k_alkali;
    float ratio_b_alkali;
    float ratio_alpha_ph;
    float ratio_log_delta;
    /* Modbus RTU Settings */
    char rtu_port[64];
    int rtu_baud;
    char rtu_parity;
    int rtu_data_bit;
    int rtu_stop_bit;
    int rtu_slave_id;
} IterParams;

/* Глобальные переменные */
static volatile sig_atomic_t g_stop = 0;
static volatile sig_atomic_t g_rtu_reconnect_pending = 0;
static IterParams *g_params_ptr = NULL;

static void handle_sigint(int sig) { 
    (void)sig; 
    g_stop = 1; 
}

static int install_signal_handlers(void) {
    struct sigaction sa; 
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_sigint; 
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL); 
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN); 
    return 0;
}

static void strtrim(char *s) {
    if (!s) return;
    char *p = s; 
    while (*p && isspace((unsigned char)*p)) p++;
    if (p != s) memmove(s, p, strlen(p) + 1);
    size_t len = strlen(s); 
    while (len > 0 && isspace((unsigned char)s[len - 1])) s[--len] = '\0';
}

static void init_iter_params(IterParams *p) {
    if (!p) return;
    memset(p, 0, sizeof(IterParams));
    
    p->num_phases = 1; 
    p->repeats = 1;
    for (int i = 0; i < MAX_PHASES; ++i) {
        p->phases[i].start_mV = -5000; 
        p->phases[i].end_mV = 5000;
        p->phases[i].step_mV = 100; 
        p->phases[i].period_ms = 100;
        p->phases[i].settle_ms = 50; 
        p->phases[i].pause_ms = 0;
    }
    for (int i = 0; i < CHANNELS; i++) { 
        p->ch_k[i] = 1.0f; 
        p->ch_b[i] = 0.0f; 
    }
    
    p->calc_k_sum = 1.0f; 
    p->calc_b_sum = 0.0f;
    p->calc_alpha_c = 0.5f;
    p->calc_deadband_acid = 0.1f; 
    p->calc_deadband_alkali = 0.1f;
    p->calc_ph_neutral = 7.0f;
    p->calc_k_acid = 1.0f; 
    p->calc_b_acid = 0.0f;
    p->calc_k_alkali = 1.0f; 
    p->calc_b_alkali = 0.0f;
    p->calc_alpha_redox1 = 0.5f;
    p->calc_alpha_redox2 = 0.5f;
    p->tok1_k = 1.0f;
    p->tok2_k = 1.0f;
    
    p->ao1_source = 0.0f; 
    p->ao1_min = 0.0f; 
    p->ao1_max = 14.0f;
    p->ao2_source = 0.0f; 
    p->ao2_min = 0.0f; 
    p->ao2_max = 1000.0f;
    p->ao3_source = 0.0f; 
    p->ao3_min = -500.0f; 
    p->ao3_max = 500.0f;
    
    /* Параметры Ratio v36 */
    p->ratio_k_acid = 1.0f;
    p->ratio_b_acid = 7.0f;
    p->ratio_k_alkali = 1.0f;
    p->ratio_b_alkali = 7.0f;
    p->ratio_alpha_ph = 0.8f;
    p->ratio_log_delta = 0.05f;
    
    /* RTU defaults */
    strncpy(p->rtu_port, RTU_PORT, sizeof(p->rtu_port) - 1);
    p->rtu_port[sizeof(p->rtu_port) - 1] = '\0';
    p->rtu_baud = RTU_BAUD;
    p->rtu_parity = RTU_PARITY;
    p->rtu_data_bit = RTU_DATA_BIT;
    p->rtu_stop_bit = RTU_STOP_BIT;
    p->rtu_slave_id = SLAVE_ID;
}

static void update_phase_count(IterParams *p, int idx) {
    if (!p) return;
    if (idx + 1 > p->num_phases) p->num_phases = idx + 1;
    if (p->num_phases > MAX_PHASES) p->num_phases = MAX_PHASES;
}

static int parse_phase_key(const char *key, int *phase_idx, const char **suffix) {
    if (!key || !phase_idx || !suffix) {
        if (phase_idx) *phase_idx = 0;
        if (suffix) *suffix = key ? key : "";
        return 0;
    }
    
    const char *p = NULL;
    if (strncmp(key, "step", 4) == 0) p = key + 4; 
    else if (strncmp(key, "phase", 5) == 0) p = key + 5;
    
    if (p && isdigit((unsigned char)*p)) {
        char *endptr = NULL; 
        long idx = strtol(p, &endptr, 10);
        if (idx >= 1 && idx <= MAX_PHASES && endptr && *endptr == '_') { 
            *phase_idx = (int)idx - 1; 
            *suffix = endptr + 1; 
            return 1; 
        }
    }
    *phase_idx = 0; 
    *suffix = key; 
    return 0;
}

static int parse_int(const char *s, int *out) {
    if (!s || !out) return -1;
    char *endptr = NULL;
    long v = strtol(s, &endptr, 10);
    if (endptr == s) return -1;
    *out = (int)v;
    return 0;
}

static void validate_ao_source(float *source) {
    if (!source) return;
    int src = (int)(*source + 0.5f);
    if (src < AO_SRC_OFF || src > AO_SRC_MAX) {
        *source = (float)AO_SRC_OFF;
    }
}

/* Валидация baud rate */
static bool is_valid_baud(int baud) {
    for (int i = 0; i < VALID_BAUDS_COUNT; i++) {
        if (VALID_BAUDS[i] == baud) return true;
    }
    return false;
}

/* Конверсия parity: float -> char (0=N, 1=E, 2=O) */
static char parity_from_float(float val) {
    int p = (int)(val + 0.5f);
    if (p == 1) return 'E';
    if (p == 2) return 'O';
    return 'N';
}

/* Конверсия parity: char -> float */
static float parity_to_float(char p) {
    if (p == 'E') return 1.0f;
    if (p == 'O') return 2.0f;
    return 0.0f;
}

/* Парсит файл и возвращает количество распознанных параметров */
static int parse_params_file(FILE *fp, IterParams *p) {
    if (!fp || !p) return 0;
    
    int parsed = 0;
    char line[256];
    
    while (fgets(line, sizeof(line), fp)) {
        if (strlen(line) == sizeof(line) - 1 && line[sizeof(line) - 2] != '\n') { 
            int c; 
            while ((c = fgetc(fp)) != EOF && c != '\n'); 
            continue; 
        }
        strtrim(line); 
        if (line[0] == '\0' || line[0] == '#') continue;
        
        char *eq = strchr(line, '='); 
        if (!eq) continue; 
        *eq = '\0';
        
        char *key = line; 
        char *val = eq + 1; 
        strtrim(key); 
        strtrim(val);
        
        /* calc_ параметры */
        if (strncmp(key, "calc_", 5) == 0) {
            if (strcmp(key, "calc_k_sum") == 0) p->calc_k_sum = strtof(val, NULL);
            else if (strcmp(key, "calc_b_sum") == 0) p->calc_b_sum = strtof(val, NULL);
            else if (strcmp(key, "calc_filter_size") == 0 || strcmp(key, "calc_alpha_c") == 0) 
                p->calc_alpha_c = strtof(val, NULL);
            else if (strcmp(key, "calc_deadband_acid") == 0) p->calc_deadband_acid = strtof(val, NULL);
            else if (strcmp(key, "calc_deadband_alkali") == 0) p->calc_deadband_alkali = strtof(val, NULL);
            else if (strcmp(key, "calc_ph_neutral") == 0) p->calc_ph_neutral = strtof(val, NULL);
            else if (strcmp(key, "calc_k_acid") == 0) p->calc_k_acid = strtof(val, NULL);
            else if (strcmp(key, "calc_b_acid") == 0) p->calc_b_acid = strtof(val, NULL);
            else if (strcmp(key, "calc_k_alkali") == 0) p->calc_k_alkali = strtof(val, NULL);
            else if (strcmp(key, "calc_b_alkali") == 0) p->calc_b_alkali = strtof(val, NULL);
            else if (strcmp(key, "calc_filter_redox1") == 0 || strcmp(key, "calc_alpha_redox1") == 0) 
                p->calc_alpha_redox1 = strtof(val, NULL);
            else if (strcmp(key, "calc_filter_redox2") == 0 || strcmp(key, "calc_alpha_redox2") == 0) 
                p->calc_alpha_redox2 = strtof(val, NULL);
            parsed++; 
            continue;
        }
        
        /* Параметры метода Ratio v36 */
        if (strncmp(key, "ratio_", 6) == 0) {
            if (strcmp(key, "ratio_k_acid") == 0) p->ratio_k_acid = strtof(val, NULL);
            else if (strcmp(key, "ratio_b_acid") == 0) p->ratio_b_acid = strtof(val, NULL);
            else if (strcmp(key, "ratio_k_alkali") == 0) p->ratio_k_alkali = strtof(val, NULL);
            else if (strcmp(key, "ratio_b_alkali") == 0) p->ratio_b_alkali = strtof(val, NULL);
            else if (strcmp(key, "ratio_alpha_ph") == 0) p->ratio_alpha_ph = strtof(val, NULL);
            else if (strcmp(key, "ratio_log_delta") == 0) p->ratio_log_delta = strtof(val, NULL);
            parsed++;
            continue;
        }
        
        if (strcmp(key, "tok1_k") == 0) { p->tok1_k = strtof(val, NULL); parsed++; continue; }
        if (strcmp(key, "tok2_k") == 0) { p->tok2_k = strtof(val, NULL); parsed++; continue; }
        
        /* Analog Outputs (ao1_*, ao2_*, ao3_*) */
        if (strncmp(key, "ao", 2) == 0 && isdigit(key[2])) {
            int ao_idx = key[2] - '1';
            if (ao_idx == 0) {
                if (strcmp(key + 3, "_source") == 0) { p->ao1_source = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_min") == 0) { p->ao1_min = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_max") == 0) { p->ao1_max = strtof(val, NULL); parsed++; continue; }
            } else if (ao_idx == 1) {
                if (strcmp(key + 3, "_source") == 0) { p->ao2_source = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_min") == 0) { p->ao2_min = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_max") == 0) { p->ao2_max = strtof(val, NULL); parsed++; continue; }
            } else if (ao_idx == 2) {
                if (strcmp(key + 3, "_source") == 0) { p->ao3_source = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_min") == 0) { p->ao3_min = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_max") == 0) { p->ao3_max = strtof(val, NULL); parsed++; continue; }
            }
        }
        
        /* Channel scaling */
        if (strncmp(key, "ch", 2) == 0 && isdigit(key[2])) {
            int ch = key[2] - '1';
            if (ch >= 0 && ch < CHANNELS) {
                if (strcmp(key + 3, "_k") == 0) { p->ch_k[ch] = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_b") == 0) { p->ch_b[ch] = strtof(val, NULL); parsed++; continue; }
            }
        }
        
        /* Modbus RTU Settings */
        if (strcmp(key, "rtu_port") == 0) {
            strncpy(p->rtu_port, val, sizeof(p->rtu_port) - 1);
            p->rtu_port[sizeof(p->rtu_port) - 1] = '\0';
            parsed++; 
            continue;
        }
        if (strcmp(key, "rtu_baud") == 0) { 
            int baud = atoi(val);
            if (baud > 0) p->rtu_baud = baud;
            parsed++; 
            continue;
        }
        if (strcmp(key, "rtu_parity") == 0) {
            if (val[0] == 'N' || val[0] == 'E' || val[0] == 'O') p->rtu_parity = val[0];
            parsed++; 
            continue;
        }
        if (strcmp(key, "rtu_data_bit") == 0) {
            int db = atoi(val);
            if (db >= 5 && db <= 8) p->rtu_data_bit = db;
            parsed++; 
            continue;
        }
        if (strcmp(key, "rtu_stop_bit") == 0) {
            int sb = atoi(val);
            if (sb == 1 || sb == 2) p->rtu_stop_bit = sb;
            parsed++; 
            continue;
        }
        if (strcmp(key, "rtu_slave_id") == 0) {
            int id = atoi(val);
            if (id >= 1 && id <= 247) p->rtu_slave_id = id;
            parsed++; 
            continue;
        }
        
        /* Phase параметры */
        int phase_idx = 0; 
        const char *suffix = NULL;
        parse_phase_key(key, &phase_idx, &suffix); 
        int v = 0;
        
        if (strcmp(suffix, "start_mV") == 0 && parse_int(val, &v) == 0) { 
            p->phases[phase_idx].start_mV = v; 
            update_phase_count(p, phase_idx); 
            parsed++; 
        }
        else if (strcmp(suffix, "end_mV") == 0 && parse_int(val, &v) == 0) { 
            p->phases[phase_idx].end_mV = v; 
            update_phase_count(p, phase_idx); 
            parsed++; 
        }
        else if (strcmp(suffix, "step_mV") == 0 && parse_int(val, &v) == 0) { 
            p->phases[phase_idx].step_mV = v; 
            update_phase_count(p, phase_idx); 
            parsed++; 
        }
        else if (strcmp(suffix, "period_ms") == 0 && parse_int(val, &v) == 0) { 
            p->phases[phase_idx].period_ms = v; 
            update_phase_count(p, phase_idx); 
            parsed++; 
        }
        else if (strcmp(suffix, "settle_ms") == 0 && parse_int(val, &v) == 0) { 
            p->phases[phase_idx].settle_ms = v; 
            update_phase_count(p, phase_idx); 
            parsed++; 
        }
        else if (strcmp(suffix, "pause_ms") == 0 && parse_int(val, &v) == 0) { 
            p->phases[phase_idx].pause_ms = v; 
            update_phase_count(p, phase_idx); 
            parsed++; 
        }
        else if (strcmp(key, "repeats") == 0) { 
            long rep = strtol(val, NULL, 10); 
            p->repeats = (rep == 0 || rep == -1) ? rep : (rep < 0 ? 1 : rep); 
            parsed++; 
        }
        else if (strcmp(key, "phases") == 0) { 
            int np = 0; 
            if (parse_int(val, &np) == 0 && np >= 1 && np <= MAX_PHASES) 
                p->num_phases = np; 
            parsed++; 
        }
    }
    
    return parsed;
}

static int load_iter_params(const char *path, IterParams *p, int *parsed_values) {
    if (!path || !p) return -1;
    
    char bak_path[512];
    snprintf(bak_path, sizeof(bak_path), "%s.bak", path);
    
    init_iter_params(p);
    
    /* Пробуем основной файл */
    FILE *fp = fopen(path, "r");
    if (fp) {
        int parsed = parse_params_file(fp, p);
        fclose(fp);
        
        if (parsed >= MIN_PARSED_PARAMS) {
            printf("Loaded %d params from %s\n", parsed, path);
            if (parsed_values) *parsed_values = parsed;
            validate_ao_source(&p->ao1_source);
            validate_ao_source(&p->ao2_source);
            validate_ao_source(&p->ao3_source);
            return 0;
        }
        
        fprintf(stderr, "WARNING: Only %d params in %s (min %d). Trying backup...\n", 
                parsed, path, MIN_PARSED_PARAMS);
        init_iter_params(p);
    } else {
        fprintf(stderr, "WARNING: Cannot open %s. Trying backup...\n", path);
    }
    
    /* Пробуем backup */
    fp = fopen(bak_path, "r");
    if (fp) {
        int parsed = parse_params_file(fp, p);
        fclose(fp);
        
        if (parsed >= MIN_PARSED_PARAMS) {
            printf("Loaded %d params from backup %s\n", parsed, bak_path);
            if (parsed_values) *parsed_values = parsed;
            validate_ao_source(&p->ao1_source);
            validate_ao_source(&p->ao2_source);
            validate_ao_source(&p->ao3_source);
            return 0;
        }
        
        fprintf(stderr, "WARNING: Only %d params in backup (min %d). Using defaults.\n", 
                parsed, MIN_PARSED_PARAMS);
    } else {
        fprintf(stderr, "WARNING: Cannot open backup %s. Using defaults.\n", bak_path);
    }
    
    /* Используем defaults */
    init_iter_params(p);
    if (parsed_values) *parsed_values = 0;
    fprintf(stderr, "ERROR: No valid config found. Using defaults.\n");
    return -1;
}

static int save_iter_params(const char *path, const IterParams *p) {
    if (!path || !p) return -1;
    
    char bak_path[512];
    snprintf(bak_path, sizeof(bak_path), "%s.bak", path);
    
    /* Создаём backup от текущего файла */
    FILE *src = fopen(path, "r");
    if (src) {
        FILE *dst = fopen(bak_path, "w");
        if (dst) {
            char buf[1024];
            size_t n;
            while ((n = fread(buf, 1, sizeof(buf), src)) > 0) {
                fwrite(buf, 1, n, dst);
            }
            fclose(dst);
            printf("Backup created: %s\n", bak_path);
        }
        fclose(src);
    }
    
    char tmp_path[512];
    snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", path);
    
    FILE *fp = fopen(tmp_path, "w"); 
    if (!fp) return -1;
    
    fprintf(fp, "# Iteration Params (Server v17)\n");
    fprintf(fp, "repeats=%ld\n", p->repeats);
    fprintf(fp, "phases=%d\n\n", p->num_phases);
    
    for (int i = 0; i < p->num_phases; ++i) {
        if (i == 0) {
            fprintf(fp, "# Phase 1\n");
            fprintf(fp, "start_mV=%d\n", p->phases[i].start_mV);
            fprintf(fp, "end_mV=%d\n", p->phases[i].end_mV);
            fprintf(fp, "step_mV=%d\n", p->phases[i].step_mV);
            fprintf(fp, "period_ms=%d\n", p->phases[i].period_ms);
            fprintf(fp, "settle_ms=%d\n", p->phases[i].settle_ms);
            fprintf(fp, "pause_ms=%d\n\n", p->phases[i].pause_ms);
        } else {
            fprintf(fp, "# Phase %d\n", i + 1);
            fprintf(fp, "step%d_start_mV=%d\n", i + 1, p->phases[i].start_mV);
            fprintf(fp, "step%d_end_mV=%d\n", i + 1, p->phases[i].end_mV);
            fprintf(fp, "step%d_step_mV=%d\n", i + 1, p->phases[i].step_mV);
            fprintf(fp, "step%d_period_ms=%d\n", i + 1, p->phases[i].period_ms);
            fprintf(fp, "step%d_settle_ms=%d\n", i + 1, p->phases[i].settle_ms);
            fprintf(fp, "step%d_pause_ms=%d\n\n", i + 1, p->phases[i].pause_ms);
        }
    }
    
    fprintf(fp, "# Channel Scaling (200+)\n");
    for (int i = 0; i < CHANNELS; i++) { 
        fprintf(fp, "ch%d_k=%.4f\n", i + 1, p->ch_k[i]);
        fprintf(fp, "ch%d_b=%.4f\n", i + 1, p->ch_b[i]); 
    }
    
    fprintf(fp, "\n# Chemistry Params (400+)\n");
    fprintf(fp, "calc_k_sum=%.4f\n", p->calc_k_sum);
    fprintf(fp, "calc_b_sum=%.4f\n", p->calc_b_sum);
    fprintf(fp, "calc_alpha_c=%.4f\n", p->calc_alpha_c);
    fprintf(fp, "calc_deadband_acid=%.4f\n", p->calc_deadband_acid);
    fprintf(fp, "calc_deadband_alkali=%.4f\n", p->calc_deadband_alkali);
    fprintf(fp, "calc_ph_neutral=%.4f\n", p->calc_ph_neutral);
    fprintf(fp, "calc_k_acid=%.4f\n", p->calc_k_acid);
    fprintf(fp, "calc_b_acid=%.4f\n", p->calc_b_acid);
    fprintf(fp, "calc_k_alkali=%.4f\n", p->calc_k_alkali);
    fprintf(fp, "calc_b_alkali=%.4f\n", p->calc_b_alkali);
    fprintf(fp, "calc_alpha_redox1=%.4f\n", p->calc_alpha_redox1);
    fprintf(fp, "calc_alpha_redox2=%.4f\n", p->calc_alpha_redox2);
    fprintf(fp, "tok1_k=%.4f\n", p->tok1_k);
    fprintf(fp, "tok2_k=%.4f\n", p->tok2_k);
    
    fprintf(fp, "\n# Analog Outputs 4-20 mA (AO1-AO3)\n");
    fprintf(fp, "# source: 0=OFF, 1=pH, 2=C, 3=R1, 4=R2, 5=pH_R, 6=C_R, 7=C_acid, 8=R\n");
    fprintf(fp, "ao1_source=%.0f\n", p->ao1_source);
    fprintf(fp, "ao1_min=%.4f\n", p->ao1_min);
    fprintf(fp, "ao1_max=%.4f\n", p->ao1_max);
    fprintf(fp, "ao2_source=%.0f\n", p->ao2_source);
    fprintf(fp, "ao2_min=%.4f\n", p->ao2_min);
    fprintf(fp, "ao2_max=%.4f\n", p->ao2_max);
    fprintf(fp, "ao3_source=%.0f\n", p->ao3_source);
    fprintf(fp, "ao3_min=%.4f\n", p->ao3_min);
    fprintf(fp, "ao3_max=%.4f\n", p->ao3_max);
    
    fprintf(fp, "\n# Ratio Method v36 Params (450+)\n");
    fprintf(fp, "ratio_k_acid=%.4f\n", p->ratio_k_acid);
    fprintf(fp, "ratio_b_acid=%.4f\n", p->ratio_b_acid);
    fprintf(fp, "ratio_k_alkali=%.4f\n", p->ratio_k_alkali);
    fprintf(fp, "ratio_b_alkali=%.4f\n", p->ratio_b_alkali);
    fprintf(fp, "ratio_alpha_ph=%.4f\n", p->ratio_alpha_ph);
    fprintf(fp, "ratio_log_delta=%.4f\n", p->ratio_log_delta);
    
    fprintf(fp, "\n# Modbus RTU Settings (500+)\n");
    fprintf(fp, "rtu_port=%s\n", p->rtu_port);
    fprintf(fp, "rtu_baud=%d\n", p->rtu_baud);
    fprintf(fp, "rtu_parity=%c\n", p->rtu_parity);
    fprintf(fp, "rtu_data_bit=%d\n", p->rtu_data_bit);
    fprintf(fp, "rtu_stop_bit=%d\n", p->rtu_stop_bit);
    fprintf(fp, "rtu_slave_id=%d\n", p->rtu_slave_id);
    
    fclose(fp);
    
    /* Атомарная замена */
    if (rename(tmp_path, path) != 0) {
        remove(tmp_path);
        return -1;
    }
    
    printf("Saved params to %s\n", path);
    return 0;
}

/* Утилиты преобразования */
static void int32_to_regs(int32_t v, uint16_t *regs) { 
    uint32_t u = (uint32_t)v; 
    regs[0] = (uint16_t)((u >> 16) & 0xFFFFu); 
    regs[1] = (uint16_t)(u & 0xFFFFu); 
}

static int32_t regs_to_int32(const uint16_t *regs) { 
    return (int32_t)(((uint32_t)regs[0] << 16) | (uint32_t)regs[1]); 
}

static void float_to_regs(float v, uint16_t *regs) { 
    union { float f; uint32_t u; } conv; 
    conv.f = v; 
    regs[0] = (uint16_t)((conv.u >> 16) & 0xFFFFu); 
    regs[1] = (uint16_t)(conv.u & 0xFFFFu); 
}

static float regs_to_float(const uint16_t *regs) { 
    union { float f; uint32_t u; } conv; 
    conv.u = ((uint32_t)regs[0] << 16) | (uint32_t)regs[1]; 
    return conv.f; 
}

static float control_bits_to_float(uint16_t control_bits) { 
    if (control_bits & CMD_RESTART) return 3.0f; 
    if (control_bits & CMD_STOP) return 2.0f; 
    if (control_bits & CMD_START) return 1.0f; 
    return 0.0f; 
}

/* Legacy Mirroring (Internal -> SCADA) */
static void sync_legacy_registers(uint16_t *regs) {
    if (!regs) return;
    
    /* Настройки */
    memcpy(&regs[0x4045], &regs[402], 2 * sizeof(uint16_t));  /* calc_b_sum */
    memcpy(&regs[0x4049], &regs[220], 2 * sizeof(uint16_t));  /* ch3_b */
    memcpy(&regs[0x4043], &regs[400], 2 * sizeof(uint16_t));  /* calc_k_sum */
    memcpy(&regs[0x4047], &regs[204], 2 * sizeof(uint16_t));  /* ch3_k */
    memcpy(&regs[0x4037], &regs[404], 2 * sizeof(uint16_t));  /* calc_alpha_c */
    memcpy(&regs[0x4039], &regs[420], 2 * sizeof(uint16_t));  /* calc_alpha_redox1 */
    memcpy(&regs[0x402D], &regs[408], 2 * sizeof(uint16_t));  /* deadband_alkali */
    memcpy(&regs[0x4025], &regs[406], 2 * sizeof(uint16_t));  /* deadband_acid */
    memcpy(&regs[0x4035], &regs[418], 2 * sizeof(uint16_t));  /* b_alkali */
    memcpy(&regs[0x403D], &regs[414], 2 * sizeof(uint16_t));  /* b_acid */
    memcpy(&regs[0x404B], &regs[410], 2 * sizeof(uint16_t));  /* ph_neutral */

    /* Результаты (обновляются воркером) */
    memcpy(&regs[0x404F], &regs[4006], 2 * sizeof(uint16_t)); /* C_alkali */
    memcpy(&regs[0x4051], &regs[4004], 2 * sizeof(uint16_t)); /* C_acid */
    memcpy(&regs[0x4031], &regs[4012], 2 * sizeof(uint16_t)); /* Redox1_avg */
    memcpy(&regs[0x404D], &regs[4008], 2 * sizeof(uint16_t)); /* pH */
    
    /* Снимки фаз */
    memcpy(&regs[0x401B], &regs[3002], 2 * sizeof(uint16_t)); /* Ph1_Ch2 */
    memcpy(&regs[0x401D], &regs[3018], 2 * sizeof(uint16_t)); /* Ph2_Ch2 */
    
    /* Текущие значения */
    memcpy(&regs[0x4013], &regs[1000], 2 * sizeof(uint16_t)); /* Calc_Ch1 */
}

static void params_to_registers(const IterParams *p, uint16_t *regs, int reg_count) {
    if (!p || !regs || reg_count < TOTAL_REGS) return;
    
    /* Backup runtime-регистров */
    uint16_t ctrl_backup[CONTROL_REG_COUNT]; 
    memcpy(ctrl_backup, &regs[CONTROL_REG_ADDR], sizeof(ctrl_backup));
    
    uint16_t results_backup[RESULTS_COUNT]; 
    memcpy(results_backup, &regs[RESULTS_START], sizeof(results_backup));
    
    uint16_t phase_results_backup[PHASE_RESULTS_COUNT]; 
    memcpy(phase_results_backup, &regs[PHASE_RESULTS_START], sizeof(phase_results_backup));
    
    uint16_t chem_results_backup[CHEM_RESULTS_COUNT]; 
    memcpy(chem_results_backup, &regs[CHEM_RESULTS_START], sizeof(chem_results_backup));

    uint16_t ratio_results_backup[RATIO_RESULTS_COUNT]; 
    memcpy(ratio_results_backup, &regs[RATIO_RESULTS_START], sizeof(ratio_results_backup));

    uint16_t iter_status_backup[ITER_STATUS_COUNT];
    memcpy(iter_status_backup, &regs[ITER_STATUS_BASE], sizeof(iter_status_backup));

    memset(regs, 0, sizeof(uint16_t) * reg_count);

    /* INT область */
    int32_to_regs(1, &regs[0]); 
    int32_to_regs((int32_t)p->repeats, &regs[2]); 
    int32_to_regs((int32_t)p->num_phases, &regs[4]);
    
    for (int i = 0; i < MAX_PHASES; ++i) {
        int base = INT_HEADER_REGS + i * INT_PHASE_REGS_PER_PHASE;
        int32_to_regs((int32_t)p->phases[i].start_mV, &regs[base + 0]); 
        int32_to_regs((int32_t)p->phases[i].end_mV, &regs[base + 2]);
        int32_to_regs((int32_t)p->phases[i].step_mV, &regs[base + 4]); 
        int32_to_regs((int32_t)p->phases[i].period_ms, &regs[base + 6]);
        int32_to_regs((int32_t)p->phases[i].settle_ms, &regs[base + 8]); 
        int32_to_regs((int32_t)p->phases[i].pause_ms, &regs[base + 10]);
    }
    
    /* FLOAT область */
    int float_base = FLOAT_BASE;
    float_to_regs(1.0f, &regs[float_base + 0]); 
    float_to_regs((float)p->repeats, &regs[float_base + 2]); 
    float_to_regs((float)p->num_phases, &regs[float_base + 4]);
    
    for (int i = 0; i < MAX_PHASES; ++i) {
        int base = float_base + FLOAT_HEADER_REGS + i * FLOAT_PHASE_REGS_PER_PHASE;
        float_to_regs((float)p->phases[i].start_mV, &regs[base + 0]); 
        float_to_regs((float)p->phases[i].end_mV, &regs[base + 2]);
        float_to_regs((float)p->phases[i].step_mV, &regs[base + 4]); 
        float_to_regs((float)p->phases[i].period_ms, &regs[base + 6]);
        float_to_regs((float)p->phases[i].settle_ms, &regs[base + 8]); 
        float_to_regs((float)p->phases[i].pause_ms, &regs[base + 10]);
    }
    
    /* 200+: K, B каналов */
    for (int i = 0; i < CHANNELS; i++) {
        float_to_regs(p->ch_k[i], &regs[CALC_SETTINGS_START + i * 2]);
        float_to_regs(p->ch_b[i], &regs[CALC_SETTINGS_START + 16 + i * 2]);
    }
    
    /* 400+: Chemistry */
    float_to_regs(p->calc_k_sum, &regs[CHEM_SETTINGS_START + 0]);
    float_to_regs(p->calc_b_sum, &regs[CHEM_SETTINGS_START + 2]);
    float_to_regs(p->calc_alpha_c, &regs[CHEM_SETTINGS_START + 4]);
    float_to_regs(p->calc_deadband_acid, &regs[CHEM_SETTINGS_START + 6]);
    float_to_regs(p->calc_deadband_alkali, &regs[CHEM_SETTINGS_START + 8]);
    float_to_regs(p->calc_ph_neutral, &regs[CHEM_SETTINGS_START + 10]);
    float_to_regs(p->calc_k_acid, &regs[CHEM_SETTINGS_START + 12]);
    float_to_regs(p->calc_b_acid, &regs[CHEM_SETTINGS_START + 14]);
    float_to_regs(p->calc_k_alkali, &regs[CHEM_SETTINGS_START + 16]);
    float_to_regs(p->calc_b_alkali, &regs[CHEM_SETTINGS_START + 18]);
    float_to_regs(p->calc_alpha_redox1, &regs[CHEM_SETTINGS_START + 20]); 
    float_to_regs(p->calc_alpha_redox2, &regs[CHEM_SETTINGS_START + 22]);
    float_to_regs(p->tok1_k, &regs[CHEM_SETTINGS_START + 24]);
    float_to_regs(p->tok2_k, &regs[CHEM_SETTINGS_START + 26]);
    
    /* Analog Outputs (430-447) */
    float_to_regs(p->ao1_source, &regs[CHEM_SETTINGS_START + 30]);
    float_to_regs(p->ao1_min, &regs[CHEM_SETTINGS_START + 32]);
    float_to_regs(p->ao1_max, &regs[CHEM_SETTINGS_START + 34]);
    float_to_regs(p->ao2_source, &regs[CHEM_SETTINGS_START + 36]);
    float_to_regs(p->ao2_min, &regs[CHEM_SETTINGS_START + 38]);
    float_to_regs(p->ao2_max, &regs[CHEM_SETTINGS_START + 40]);
    float_to_regs(p->ao3_source, &regs[CHEM_SETTINGS_START + 42]);
    float_to_regs(p->ao3_min, &regs[CHEM_SETTINGS_START + 44]);
    float_to_regs(p->ao3_max, &regs[CHEM_SETTINGS_START + 46]);

    /* 450+: Ratio v36 Settings */
    float_to_regs(p->ratio_k_acid, &regs[RATIO_SETTINGS_START + 0]);
    float_to_regs(p->ratio_b_acid, &regs[RATIO_SETTINGS_START + 2]);
    float_to_regs(p->ratio_k_alkali, &regs[RATIO_SETTINGS_START + 4]);
    float_to_regs(p->ratio_b_alkali, &regs[RATIO_SETTINGS_START + 6]);
    float_to_regs(p->ratio_alpha_ph, &regs[RATIO_SETTINGS_START + 8]);
    float_to_regs(p->ratio_log_delta, &regs[RATIO_SETTINGS_START + 10]);

    /* 500+: RTU Settings */
    float_to_regs((float)p->rtu_slave_id, &regs[RTU_SETTINGS_START + 0]);
    float_to_regs((float)p->rtu_baud, &regs[RTU_SETTINGS_START + 2]);
    float_to_regs(parity_to_float(p->rtu_parity), &regs[RTU_SETTINGS_START + 4]);
    float_to_regs((float)p->rtu_data_bit, &regs[RTU_SETTINGS_START + 6]);
    float_to_regs((float)p->rtu_stop_bit, &regs[RTU_SETTINGS_START + 8]);

    /* Восстанавливаем runtime-регистры */
    memcpy(&regs[CONTROL_REG_ADDR], ctrl_backup, sizeof(ctrl_backup));
    memcpy(&regs[RESULTS_START], results_backup, sizeof(results_backup));
    memcpy(&regs[PHASE_RESULTS_START], phase_results_backup, sizeof(phase_results_backup));
    memcpy(&regs[CHEM_RESULTS_START], chem_results_backup, sizeof(chem_results_backup));
    memcpy(&regs[RATIO_RESULTS_START], ratio_results_backup, sizeof(ratio_results_backup));
    memcpy(&regs[ITER_STATUS_BASE], iter_status_backup, sizeof(iter_status_backup));

    /* Legacy Mirroring */
    sync_legacy_registers(regs);
}

static int read_file_mtime(const char *path, time_t *out) { 
    if (!path || !out) return -1;
    struct stat st; 
    if (stat(path, &st) == -1) return -1; 
    *out = st.st_mtime; 
    return 0; 
}

static void registers_to_params(const uint16_t *regs, IterParams *p, bool use_float) {
    if (!regs || !p) return;
    
    if (use_float) {
        p->repeats = (long)regs_to_float(&regs[FLOAT_BASE + 2]); 
        if (p->repeats < 0 && p->repeats != -1) p->repeats = 1;
        
        p->num_phases = (int)regs_to_float(&regs[FLOAT_BASE + 4]); 
        if (p->num_phases < 1) p->num_phases = 1; 
        if (p->num_phases > MAX_PHASES) p->num_phases = MAX_PHASES;

        for (int i = 0; i < MAX_PHASES; ++i) {
            int base = FLOAT_BASE + FLOAT_HEADER_REGS + i * FLOAT_PHASE_REGS_PER_PHASE;
            p->phases[i].start_mV = (int)regs_to_float(&regs[base + 0]); 
            p->phases[i].end_mV = (int)regs_to_float(&regs[base + 2]);
            p->phases[i].step_mV = (int)regs_to_float(&regs[base + 4]); 
            p->phases[i].period_ms = (int)regs_to_float(&regs[base + 6]);
            p->phases[i].settle_ms = (int)regs_to_float(&regs[base + 8]); 
            p->phases[i].pause_ms = (int)regs_to_float(&regs[base + 10]);
        }
    } else {
        p->repeats = (long)regs_to_int32(&regs[2]); 
        if (p->repeats < 0 && p->repeats != -1) p->repeats = 1;
        
        p->num_phases = (int)regs_to_int32(&regs[4]); 
        if (p->num_phases < 1) p->num_phases = 1; 
        if (p->num_phases > MAX_PHASES) p->num_phases = MAX_PHASES;

        for (int i = 0; i < MAX_PHASES; ++i) {
            int base = INT_HEADER_REGS + i * INT_PHASE_REGS_PER_PHASE;
            p->phases[i].start_mV = (int)regs_to_int32(&regs[base + 0]); 
            p->phases[i].end_mV = (int)regs_to_int32(&regs[base + 2]);
            p->phases[i].step_mV = (int)regs_to_int32(&regs[base + 4]); 
            p->phases[i].period_ms = (int)regs_to_int32(&regs[base + 6]);
            p->phases[i].settle_ms = (int)regs_to_int32(&regs[base + 8]); 
            p->phases[i].pause_ms = (int)regs_to_int32(&regs[base + 10]);
        }
    }

    /* 200+: K, B каналов */
    for (int i = 0; i < CHANNELS; i++) {
        p->ch_k[i] = regs_to_float(&regs[CALC_SETTINGS_START + i * 2]);
        p->ch_b[i] = regs_to_float(&regs[CALC_SETTINGS_START + 16 + i * 2]);
    }
    
    /* 400+: Chemistry */
    p->calc_k_sum = regs_to_float(&regs[CHEM_SETTINGS_START + 0]);
    p->calc_b_sum = regs_to_float(&regs[CHEM_SETTINGS_START + 2]);
    p->calc_alpha_c = regs_to_float(&regs[CHEM_SETTINGS_START + 4]);
    p->calc_deadband_acid = regs_to_float(&regs[CHEM_SETTINGS_START + 6]);
    p->calc_deadband_alkali = regs_to_float(&regs[CHEM_SETTINGS_START + 8]);
    p->calc_ph_neutral = regs_to_float(&regs[CHEM_SETTINGS_START + 10]);
    p->calc_k_acid = regs_to_float(&regs[CHEM_SETTINGS_START + 12]);
    p->calc_b_acid = regs_to_float(&regs[CHEM_SETTINGS_START + 14]);
    p->calc_k_alkali = regs_to_float(&regs[CHEM_SETTINGS_START + 16]);
    p->calc_b_alkali = regs_to_float(&regs[CHEM_SETTINGS_START + 18]);
    p->calc_alpha_redox1 = regs_to_float(&regs[CHEM_SETTINGS_START + 20]);
    p->calc_alpha_redox2 = regs_to_float(&regs[CHEM_SETTINGS_START + 22]);
    p->tok1_k = regs_to_float(&regs[CHEM_SETTINGS_START + 24]);
    p->tok2_k = regs_to_float(&regs[CHEM_SETTINGS_START + 26]);
    
    /* Analog Outputs */
    p->ao1_source = regs_to_float(&regs[CHEM_SETTINGS_START + 30]);
    p->ao1_min = regs_to_float(&regs[CHEM_SETTINGS_START + 32]);
    p->ao1_max = regs_to_float(&regs[CHEM_SETTINGS_START + 34]);
    p->ao2_source = regs_to_float(&regs[CHEM_SETTINGS_START + 36]);
    p->ao2_min = regs_to_float(&regs[CHEM_SETTINGS_START + 38]);
    p->ao2_max = regs_to_float(&regs[CHEM_SETTINGS_START + 40]);
    p->ao3_source = regs_to_float(&regs[CHEM_SETTINGS_START + 42]);
    p->ao3_min = regs_to_float(&regs[CHEM_SETTINGS_START + 44]);
    p->ao3_max = regs_to_float(&regs[CHEM_SETTINGS_START + 46]);
    
    /* Валидация AO */
    validate_ao_source(&p->ao1_source);
    validate_ao_source(&p->ao2_source);
    validate_ao_source(&p->ao3_source);

    /* 450+: Ratio v36 Settings */
    p->ratio_k_acid = regs_to_float(&regs[RATIO_SETTINGS_START + 0]);
    p->ratio_b_acid = regs_to_float(&regs[RATIO_SETTINGS_START + 2]);
    p->ratio_k_alkali = regs_to_float(&regs[RATIO_SETTINGS_START + 4]);
    p->ratio_b_alkali = regs_to_float(&regs[RATIO_SETTINGS_START + 6]);
    p->ratio_alpha_ph = regs_to_float(&regs[RATIO_SETTINGS_START + 8]);
    p->ratio_log_delta = regs_to_float(&regs[RATIO_SETTINGS_START + 10]);
}

static bool write_hits_block(int start, int count, int b_start, int b_size) { 
    return (start + count - 1 >= b_start && start <= b_start + b_size - 1); 
}

/* Обработка записи в RTU регистры */
static bool process_rtu_settings_write(int start_reg, int reg_count, 
                                        const uint16_t *regs, IterParams *p) {
    if (!regs || !p) return false;
    
    bool changed = false;
    
    /* 500-501: rtu_slave_id */
    if (write_hits_block(start_reg, reg_count, RTU_SETTINGS_START, 2)) {
        int new_id = (int)(regs_to_float(&regs[RTU_SETTINGS_START]) + 0.5f);
        if (new_id >= 1 && new_id <= 247 && new_id != p->rtu_slave_id) {
            printf("RTU slave_id: %d -> %d\n", p->rtu_slave_id, new_id);
            p->rtu_slave_id = new_id;
            changed = true;
        }
    }
    
    /* 502-503: rtu_baud */
    if (write_hits_block(start_reg, reg_count, RTU_SETTINGS_START + 2, 2)) {
        int new_baud = (int)(regs_to_float(&regs[RTU_SETTINGS_START + 2]) + 0.5f);
        if (is_valid_baud(new_baud) && new_baud != p->rtu_baud) {
            printf("RTU baud: %d -> %d\n", p->rtu_baud, new_baud);
            p->rtu_baud = new_baud;
            changed = true;
        }
    }
    
    /* 504-505: rtu_parity (0=N, 1=E, 2=O) */
    if (write_hits_block(start_reg, reg_count, RTU_SETTINGS_START + 4, 2)) {
        char new_parity = parity_from_float(regs_to_float(&regs[RTU_SETTINGS_START + 4]));
        if (new_parity != p->rtu_parity) {
            printf("RTU parity: %c -> %c\n", p->rtu_parity, new_parity);
            p->rtu_parity = new_parity;
            changed = true;
        }
    }
    
    /* 506-507: rtu_data_bit */
    if (write_hits_block(start_reg, reg_count, RTU_SETTINGS_START + 6, 2)) {
        int new_db = (int)(regs_to_float(&regs[RTU_SETTINGS_START + 6]) + 0.5f);
        if ((new_db == 7 || new_db == 8) && new_db != p->rtu_data_bit) {
            printf("RTU data_bit: %d -> %d\n", p->rtu_data_bit, new_db);
            p->rtu_data_bit = new_db;
            changed = true;
        }
    }
    
    /* 508-509: rtu_stop_bit */
    if (write_hits_block(start_reg, reg_count, RTU_SETTINGS_START + 8, 2)) {
        int new_sb = (int)(regs_to_float(&regs[RTU_SETTINGS_START + 8]) + 0.5f);
        if ((new_sb == 1 || new_sb == 2) && new_sb != p->rtu_stop_bit) {
            printf("RTU stop_bit: %d -> %d\n", p->rtu_stop_bit, new_sb);
            p->rtu_stop_bit = new_sb;
            changed = true;
        }
    }
    
    return changed;
}

static bool process_modbus_write(int start_reg, int reg_count, modbus_mapping_t *mapping, IterParams *current_params) {
    if (!mapping || !current_params) return false;
    
    /* Определяем затронутые области */
    bool hit_rtu = write_hits_block(start_reg, reg_count, RTU_SETTINGS_START, RTU_SETTINGS_COUNT);
    bool hit_ratio = write_hits_block(start_reg, reg_count, RATIO_SETTINGS_START, RATIO_SETTINGS_COUNT);
    bool hit_iter_int = write_hits_block(start_reg, reg_count, 0, FLOAT_BASE) && !hit_rtu && !hit_ratio;
    bool hit_iter_float = write_hits_block(start_reg, reg_count, FLOAT_BASE, FLOAT_HOLDING_REG_COUNT) && !hit_rtu && !hit_ratio;
    bool hit_calc = write_hits_block(start_reg, reg_count, CALC_SETTINGS_START, RATIO_SETTINGS_START - CALC_SETTINGS_START) && !hit_rtu && !hit_ratio;
    bool hit_ctrl = write_hits_block(start_reg, reg_count, CONTROL_REG_ADDR, CONTROL_REG_COUNT);
    bool hit_legacy = write_hits_block(start_reg, reg_count, 0x4000, 1000);
    
    bool settings_changed = false;

    /* 1. Команды управления */
    if (hit_ctrl) {
        uint16_t *c_regs = &mapping->tab_registers[CONTROL_REG_ADDR];
        float cmd = regs_to_float(c_regs);
        uint16_t bits = 0;
        
        if (fabsf(cmd - 1.0f) < 0.001f) bits = CMD_START; 
        else if (fabsf(cmd - 2.0f) < 0.001f) bits = CMD_STOP; 
        else if (fabsf(cmd - 3.0f) < 0.001f) bits = CMD_RESTART;
        
        if (bits == 0 && c_regs[0] != 0) bits = c_regs[0];
        
        if (bits != 0) {
            mapping->tab_registers[CONTROL_REG_ADDR] = bits; 
            mapping->tab_registers[CONTROL_REG_ADDR + 1] = 0;
            float_to_regs(control_bits_to_float(bits), &mapping->tab_registers[CONTROL_REG_ADDR]);
            printf("Command received: 0x%04X\n", bits);
        } else { 
            mapping->tab_registers[CONTROL_REG_ADDR] = 0; 
            mapping->tab_registers[CONTROL_REG_ADDR + 1] = 0; 
        }
    }

    /* 2. Настройки итерации/химии/AO (INT/FLOAT области, 200+, 400+) */
    if (hit_iter_int || hit_iter_float || hit_calc) {
        bool use_float = hit_iter_float;
        registers_to_params(mapping->tab_registers, current_params, use_float);
        params_to_registers(current_params, mapping->tab_registers, mapping->nb_registers);
        settings_changed = true; 
        printf("Settings changed (Reg start: %d, Source: %s). Write pending...\n", 
               start_reg, use_float ? "FLOAT" : "INT");
    }

    /* 3. Настройки Ratio v36 */
    if (hit_ratio) {
        current_params->ratio_k_acid = regs_to_float(&mapping->tab_registers[RATIO_SETTINGS_START + 0]);
        current_params->ratio_b_acid = regs_to_float(&mapping->tab_registers[RATIO_SETTINGS_START + 2]);
        current_params->ratio_k_alkali = regs_to_float(&mapping->tab_registers[RATIO_SETTINGS_START + 4]);
        current_params->ratio_b_alkali = regs_to_float(&mapping->tab_registers[RATIO_SETTINGS_START + 6]);
        current_params->ratio_alpha_ph = regs_to_float(&mapping->tab_registers[RATIO_SETTINGS_START + 8]);
        current_params->ratio_log_delta = regs_to_float(&mapping->tab_registers[RATIO_SETTINGS_START + 10]);
        params_to_registers(current_params, mapping->tab_registers, mapping->nb_registers);
        settings_changed = true;
        printf("Ratio settings changed (Reg start: %d). Write pending...\n", start_reg);
    }

    /* 4. Настройки RTU (500-509) */
    if (hit_rtu) {
        if (process_rtu_settings_write(start_reg, reg_count, mapping->tab_registers, current_params)) {
            params_to_registers(current_params, mapping->tab_registers, mapping->nb_registers);
            settings_changed = true;
            g_rtu_reconnect_pending = 1;
            printf("RTU settings changed. Reconnect pending...\n");
        }
    }

    /* 5. Legacy -> Internal */
    if (hit_legacy) {
        if (write_hits_block(start_reg, reg_count, 0x4045, 2)) {
            current_params->calc_b_sum = regs_to_float(&mapping->tab_registers[0x4045]);
        }
        if (write_hits_block(start_reg, reg_count, 0x4049, 2)) {
            current_params->ch_b[2] = regs_to_float(&mapping->tab_registers[0x4049]);
        }
        if (write_hits_block(start_reg, reg_count, 0x4043, 2)) {
            current_params->calc_k_sum = regs_to_float(&mapping->tab_registers[0x4043]);
        }
        if (write_hits_block(start_reg, reg_count, 0x4047, 2)) {
            current_params->ch_k[2] = regs_to_float(&mapping->tab_registers[0x4047]);
        }
        if (write_hits_block(start_reg, reg_count, 0x4037, 2)) {
            current_params->calc_alpha_c = regs_to_float(&mapping->tab_registers[0x4037]);
        }
        if (write_hits_block(start_reg, reg_count, 0x4039, 2)) {
            current_params->calc_alpha_redox1 = regs_to_float(&mapping->tab_registers[0x4039]);
        }
        if (write_hits_block(start_reg, reg_count, 0x402D, 2)) {
            current_params->calc_deadband_alkali = regs_to_float(&mapping->tab_registers[0x402D]);
        }
        if (write_hits_block(start_reg, reg_count, 0x4025, 2)) {
            current_params->calc_deadband_acid = regs_to_float(&mapping->tab_registers[0x4025]);
        }
        if (write_hits_block(start_reg, reg_count, 0x4035, 2)) {
            current_params->calc_b_alkali = regs_to_float(&mapping->tab_registers[0x4035]);
        }
        if (write_hits_block(start_reg, reg_count, 0x403D, 2)) {
            current_params->calc_b_acid = regs_to_float(&mapping->tab_registers[0x403D]);
        }
        if (write_hits_block(start_reg, reg_count, 0x404B, 2)) {
            current_params->calc_ph_neutral = regs_to_float(&mapping->tab_registers[0x404B]);
        }

        params_to_registers(current_params, mapping->tab_registers, mapping->nb_registers);
        settings_changed = true;
        printf("Legacy settings changed (Reg start: 0x%X). Write pending...\n", start_reg);
    }

    return settings_changed;
}

int main(void) {
    if (install_signal_handlers() == -1) return 1;
    
    IterParams params; 
    time_t params_mtime = 0;
    bool dirty = false;
    time_t last_change_time = 0;
    
    g_params_ptr = &params;

    load_iter_params(PARAMS_FILE, &params, NULL); 
    read_file_mtime(PARAMS_FILE, &params_mtime);

    modbus_t *ctx_tcp = modbus_new_tcp("0.0.0.0", MODBUS_TCP_PORT);
    modbus_t *ctx_rtu = NULL; 

    modbus_mapping_t *mapping = modbus_mapping_new(0, 0, TOTAL_REGS, 0);
    if (!mapping) {
        if (ctx_tcp) modbus_free(ctx_tcp);
        return 1;
    }
    
    params_to_registers(&params, mapping->tab_registers, mapping->nb_registers);

    int server_socket = modbus_tcp_listen(ctx_tcp, MAX_CLIENTS);
    if (server_socket < 0) {
        modbus_mapping_free(mapping);
        modbus_free(ctx_tcp);
        return 1;
    }
    
    int flags = fcntl(server_socket, F_GETFL, 0); 
    if (flags >= 0) fcntl(server_socket, F_SETFL, flags | O_NONBLOCK);

    int client_sockets[MAX_CLIENTS] = {0};
    printf("Server v17 (Ratio v36 + RTU Registers). TCP: %d, Min params: %d\n", MODBUS_TCP_PORT, MIN_PARSED_PARAMS);

    fd_set readfds; 
    uint8_t query[MODBUS_TCP_MAX_ADU_LENGTH];
    
    while (!g_stop) {
        /* Отложенное сохранение */
        if (dirty) {
            time_t now = time(NULL);
            if (difftime(now, last_change_time) >= SAVE_DELAY_SEC) {
                printf("Saving dirty params to disk...\n");
                if (save_iter_params(PARAMS_FILE, &params) == 0) {
                    read_file_mtime(PARAMS_FILE, &params_mtime);
                    dirty = false;
                } else {
                    fprintf(stderr, "Error saving params!\n");
                    last_change_time = now;
                }
            }
        }

        /* Legacy Mirroring */
        sync_legacy_registers(mapping->tab_registers);

        /* RTU переподключение при изменении настроек */
        if (g_rtu_reconnect_pending && ctx_rtu) {
            printf("Reconnecting RTU with new settings...\n");
            modbus_close(ctx_rtu);
            modbus_free(ctx_rtu);
            ctx_rtu = NULL;
            g_rtu_reconnect_pending = 0;
        }

        /* RTU инициализация */
        if (ctx_rtu == NULL) {
            ctx_rtu = modbus_new_rtu(params.rtu_port, params.rtu_baud, 
                                     params.rtu_parity, params.rtu_data_bit, params.rtu_stop_bit);
            if (ctx_rtu) {
                modbus_set_slave(ctx_rtu, params.rtu_slave_id);
                if (modbus_connect(ctx_rtu) == -1) {
                    fprintf(stderr, "RTU Open Failed (Port: %s). Retrying...\n", params.rtu_port);
                    modbus_free(ctx_rtu); 
                    ctx_rtu = NULL; 
                    sleep(1);
                } else {
                    printf("RTU Port Opened: %s (Baud: %d, Parity: %c, Data: %d, Stop: %d, Slave: %d)\n", 
                           params.rtu_port, params.rtu_baud, params.rtu_parity,
                           params.rtu_data_bit, params.rtu_stop_bit, params.rtu_slave_id);
                }
            }
        }

        /* Проверка внешних изменений файла */
        time_t current_mtime = 0;
        if (read_file_mtime(PARAMS_FILE, &current_mtime) == 0) {
            if (current_mtime != params_mtime) {
                printf("File mtime changed: %ld -> %ld\n", (long)params_mtime, (long)current_mtime);
                
                sleep(1);  /* Задержка чтобы FTP успел дозаписать */
                
                int parsed = 0; 
                IterParams new_params;
                int success = 0;
                
                for (int retry = 0; retry < 3 && !success; retry++) {
                    init_iter_params(&new_params);
                    if (load_iter_params(PARAMS_FILE, &new_params, &parsed) == 0) {
                        /* Проверяем изменились ли RTU настройки */
                        bool rtu_changed = (new_params.rtu_baud != params.rtu_baud ||
                                           new_params.rtu_parity != params.rtu_parity ||
                                           new_params.rtu_data_bit != params.rtu_data_bit ||
                                           new_params.rtu_stop_bit != params.rtu_stop_bit ||
                                           new_params.rtu_slave_id != params.rtu_slave_id);
                        
                        params = new_params; 
                        params_mtime = current_mtime;
                        params_to_registers(&params, mapping->tab_registers, mapping->nb_registers);
                        printf("Params reloaded from file (%d params).\n", parsed);
                        dirty = false;
                        success = 1;
                        
                        if (rtu_changed) {
                            g_rtu_reconnect_pending = 1;
                            printf("RTU settings changed in file. Reconnect pending...\n");
                        }
                    } else {
                        printf("Retry %d: file not ready, waiting...\n", retry + 1);
                        sleep(1);
                    }
                }
                if (!success) {
                    printf("Failed to reload params after 3 retries.\n");
                    params_mtime = current_mtime;
                }
            }
        }

        /* Select setup */
        FD_ZERO(&readfds); 
        FD_SET(server_socket, &readfds); 
        int max_sd = server_socket;
        
        int rtu_fd = (ctx_rtu) ? modbus_get_socket(ctx_rtu) : -1;
        if (rtu_fd > 0) { 
            FD_SET(rtu_fd, &readfds); 
            if (rtu_fd > max_sd) max_sd = rtu_fd; 
        }
        
        for (int i = 0; i < MAX_CLIENTS; i++) { 
            if (client_sockets[i] > 0) { 
                FD_SET(client_sockets[i], &readfds); 
                if (client_sockets[i] > max_sd) max_sd = client_sockets[i]; 
            } 
        }

        struct timeval tv; 
        tv.tv_sec = 0; 
        tv.tv_usec = 100000;
        int activity = select(max_sd + 1, &readfds, NULL, NULL, &tv);

        if ((activity < 0) && (errno != EINTR)) {
            continue;
        }

        /* Обработка RTU */
        if (rtu_fd > 0 && FD_ISSET(rtu_fd, &readfds)) {
            int rc = modbus_receive(ctx_rtu, query);
            if (rc > 0) {
                modbus_reply(ctx_rtu, query, rc, mapping);
                int func = query[1];
                if (func == MODBUS_FC_WRITE_SINGLE_REGISTER || 
                    func == MODBUS_FC_WRITE_MULTIPLE_REGISTERS) {
                    int start_reg = (query[2] << 8) | query[3];
                    int reg_count = (func == MODBUS_FC_WRITE_MULTIPLE_REGISTERS) ? 
                                   ((query[4] << 8) | query[5]) : 1;
                    if (process_modbus_write(start_reg, reg_count, mapping, &params)) {
                        dirty = true;
                        last_change_time = time(NULL);
                    }
                }
            } else if (rc == -1) {
                if (errno != EAGAIN && errno != EWOULDBLOCK) {
                    fprintf(stderr, "RTU Error. Resetting...\n");
                    modbus_close(ctx_rtu); 
                    modbus_free(ctx_rtu); 
                    ctx_rtu = NULL;
                }
            }
        }

        /* Новые TCP соединения */
        if (FD_ISSET(server_socket, &readfds)) {
            int new_socket = accept(server_socket, NULL, NULL);
            if (new_socket >= 0) {
                int saved = 0;
                for (int i = 0; i < MAX_CLIENTS; i++) {
                    if (client_sockets[i] == 0) {
                        client_sockets[i] = new_socket;
                        saved = 1;
                        break;
                    }
                }
                if (!saved) {
                    fprintf(stderr, "Max clients (%d) reached, rejecting connection\n", MAX_CLIENTS);
                    close(new_socket);
                }
            }
        }
        
        /* TCP клиенты */
        for (int i = 0; i < MAX_CLIENTS; i++) {
            int sd = client_sockets[i];
            if (sd > 0 && FD_ISSET(sd, &readfds)) {
                modbus_set_socket(ctx_tcp, sd);
                int rc = modbus_receive(ctx_tcp, query);
                if (rc > 0) {
                    modbus_reply(ctx_tcp, query, rc, mapping);
                    int func = query[7];
                    if (func == MODBUS_FC_WRITE_SINGLE_REGISTER || 
                        func == MODBUS_FC_WRITE_MULTIPLE_REGISTERS) {
                        int start_reg = ((int)query[8] << 8) | (int)query[9];
                        int reg_count = (func == MODBUS_FC_WRITE_MULTIPLE_REGISTERS) ? 
                                       (((int)query[10] << 8) | (int)query[11]) : 1;
                        if (process_modbus_write(start_reg, reg_count, mapping, &params)) {
                            dirty = true;
                            last_change_time = time(NULL);
                        }
                    }
                } else if (rc == -1 && errno != EAGAIN) { 
                    close(sd); 
                    client_sockets[i] = 0; 
                } else if (rc == 0) { 
                    close(sd); 
                    client_sockets[i] = 0; 
                }
            }
        }
    }

    /* Сохранение при выходе */
    if (dirty) {
        printf("Exiting... Saving pending changes.\n");
        if (save_iter_params(PARAMS_FILE, &params) == 0) {
            printf("Final save successful.\n");
        } else {
            fprintf(stderr, "Warning: Failed to save params on exit!\n");
        }
    }

    /* Cleanup */
    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (client_sockets[i] > 0) {
            close(client_sockets[i]);
        }
    }
    
    close(server_socket); 
    modbus_mapping_free(mapping); 
    modbus_free(ctx_tcp); 
    
    if (ctx_rtu) { 
        modbus_close(ctx_rtu); 
        modbus_free(ctx_rtu); 
    }
    
    return 0;
}
