/*
 * adam6224_iter_step.c
 * Версия v36: Новый метод Ratio — взвешенные логарифмы токов.
 * - NEW: pH = k_cat×log(Icat) + k_an×log(Ian) + b_const (одна формула)
 * - NEW: Обратный расчёт C из pH (используя calc_k/b_acid/alkali)
 * - DEL: Старые 13 параметров ratio_* заменены на 5 новых
 * 
 * Версия v35: Улучшения надёжности для длительной работы.
 * - FIX: Убран fflush из цикла шагов (защита SD-карты от износа)
 * - FIX: Запись end_mV в CSV при снапшоте (было 0)
 * - FIX: Сброс t_set в начале каждого цикла (корректный первый шаг)
 * - NEW: TCP SO_KEEPALIVE для Modbus соединений
 * - NEW: isfinite() проверки перед записью в Modbus
 * - NEW: Проверка размера логов при старте (ротация > 10 МБ)
 * 
 * Версия v33.2: Снапшот в СЕРЕДИНЕ паузы (Вариант A).
 * - FIX: half_pause → СНАПШОТ → remaining_pause
 * - Оптимально для электрохимии: раствор стабилизировался
 * 
 * Версия v33.1: Исправлена формула времени фазы и логика паузы.
 * - FIX: Формула ((steps-1) * period_ms) + pause_ms (первый шаг сразу).
 * 
 * Версия v33: Параметры итерации в регистрах 5000+.
 * - NEW: cycle_time_ms, phase_time_ms[5], cycle_count, time_remaining_ms, current_phase.
 * 
 * Версия v32: Проверка целостности по количеству параметров.
 * - Убран CRC32 (упрощение, совместимость с FTP).
 * - Проверка parsed >= 30 параметров при загрузке.
 * 
 * Версия v30: Исправления критических багов.
 * - FIX: Утечка файловых дескрипторов при ошибках.
 * - FIX: Корректная обработка случая start_mV == end_mV.
 * 
 * Версия v29: Heartbeat механизм + таймаут reconnect + статус связи в Modbus.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <errno.h>
#include <signal.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <string.h>
#include <ctype.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <modbus/modbus.h>

#include "adamapi.h"

/* v35: Константы для защиты SD-карты */
#define MAX_LOG_SIZE_BYTES  (10 * 1024 * 1024)  /* 10 МБ макс. размер лога */
#define MIN_FREE_SPACE_MB   50                   /* Минимум 50 МБ свободного места */

#define ITER_PARAMS_FILE   "/home/root/iter_params.txt"
#define FILE_CURRENT       "/home/root/iter_current.csv"
#define FILE_PREVIOUS      "/home/root/iter_prev_full.csv"
#define LOG_CURRENT        "/home/root/worker_out_current.log"
#define LOG_PREVIOUS       "/home/root/worker_out_prev.log"

/* v35: Суточный лог результатов */
#define RESULTS_LOG_CURRENT   "/home/root/results_current.csv"
#define RESULTS_LOG_PREVIOUS  "/home/root/results_previous.csv"
#define RESULTS_LOG_MAX_SIZE  (50 * 1024 * 1024)  /* 50 МБ макс */

#define ADAM6224_IP      "192.168.2.2"
#define ADAM6224_PORT    502
#define ADAM6224_SLAVE   1

#define MODBUS_CTRL_IP   "127.0.0.1"
#define MODBUS_CTRL_PORT 1502
#define MODBUS_CTRL_SLAVE 1

#define CONTROL_REG_ADDR 132
#define CONTROL_REG_COUNT 2
#define RESULTS_ADDR     1000 
#define PHASE_RESULTS_BASE 3000
#define CHEM_RESULTS_ADDR 4000

/* v35: Регистры результатов метода Ratio */
#define RATIO_RESULTS_ADDR 4100

/* v33: Регистры параметров итерации */
#define ITER_STATUS_BASE    5000
#define ITER_CYCLE_TIME     5000  /* Расчётное время цикла (мс) */
#define ITER_PHASE1_TIME    5002  /* Расчётное время фазы 1 */
#define ITER_PHASE2_TIME    5004  /* Расчётное время фазы 2 */
#define ITER_PHASE3_TIME    5006  /* Расчётное время фазы 3 */
#define ITER_PHASE4_TIME    5008  /* Расчётное время фазы 4 */
#define ITER_PHASE5_TIME    5010  /* Расчётное время фазы 5 */
#define ITER_CYCLE_COUNT    5012  /* Количество циклов от старта */
#define ITER_TIME_REMAINING 5014  /* Время до конца цикла (мс) */
#define ITER_CURRENT_PHASE  5016  /* Номер текущей фазы (1-5, 0=stop) */
#define ITER_STATUS_COUNT   18    /* 9 параметров × 2 регистра */

#define CMD_START   0x0001
#define CMD_STOP    0x0002
#define CMD_RESTART 0x0004

#define AO0_REG_ADDR     0
#define AO_MIN_V   (-5.0)
#define AO_MAX_V   ( 5.0)

/* ADAM-6224 AO Type Configuration Registers */
#define AO_TYPE_REG_BASE 200  /* Регистры 40201-40204 (0-based: 200-203) */
#define AO_TYPE_PM5V     4    /* ±5V */
#define AO_TYPE_4_20MA   1    /* 4-20 mA */

/* AO Source codes */
#define AO_SRC_OFF   0
#define AO_SRC_PH    1
#define AO_SRC_C     2
#define AO_SRC_R1    3
#define AO_SRC_R2    4
#define AO_SRC_MAX   8  /* v36: Максимальное допустимое значение source (добавлен 8=R) */

/* v29: Heartbeat и reconnect параметры */
#define HEARTBEAT_FILE "/tmp/adam_step.heartbeat"
#define HEARTBEAT_INTERVAL 10   /* секунд между записями heartbeat */
#define RECONNECT_MAX_ATTEMPTS 30  /* макс попыток переподключения к ADAM-6224 */
#define RECONNECT_DELAY_SEC 1   /* v30: задержка между попытками */

/* v29: Регистр статуса связи */
#define STATUS_REG_ADDR 1024
#define STATUS_OK        0.0f
#define STATUS_ADAM6224  1.0f  /* ADAM-6224 недоступен */
#define STATUS_SERVER    2.0f  /* Локальный сервер недоступен */
#define STATUS_AI_ERROR  3.0f  /* Ошибка чтения AI */

#define MAX_PHASES 5
#define MIN_PARSED_PARAMS 30  /* Минимум параметров для валидного файла */
#define CHANNELS 8

typedef struct {
    int start_mV; int end_mV; int step_mV; int period_ms; int settle_ms; int pause_ms;
} IterPhase;

/* Конфигурация аналогового выхода 4-20 mA - все FLOAT */
typedef struct {
    float source;    /* 0=OFF, 1=pH, 2=C, 3=R1, 4=R2 */
    float min_val;   /* Значение при 4 mA */
    float max_val;   /* Значение при 20 mA */
} AOConfig;

typedef struct {
    IterPhase phases[MAX_PHASES];
    int num_phases;
    long repeats;
    float ch_k[CHANNELS];
    float ch_b[CHANNELS];
    float calc_k_sum;
    float calc_b_sum;
    float calc_alpha_c;      /* EMA Alpha для Концентрации */
    float calc_deadband_acid;
    float calc_deadband_alkali;
    float calc_ph_neutral;
    float calc_k_acid;
    float calc_b_acid;
    float calc_k_alkali;
    float calc_b_alkali;
    float calc_alpha_redox1; /* EMA Alpha для Redox 1 */
    float calc_alpha_redox2; /* EMA Alpha для Redox 2 */
    /* Modbus TCP Settings (ADAM-6224) */
    char rs485_ip[64];
    int rs485_port;
    int rs485_slave;
    float tok1_k;            /* Коэф. тока фазы 1 */
    float tok2_k;            /* Коэф. тока фазы 2 */
    /* Analog Outputs 4-20 mA (AO1-AO3) */
    AOConfig ao[3];          /* ao[0]=AO1, ao[1]=AO2, ao[2]=AO3 */
    /* v36: Параметры метода Ratio (раздельные формулы) */
    float ratio_k_acid;      /* Наклон для кислоты */
    float ratio_b_acid;      /* Смещение для кислоты */
    float ratio_k_alkali;    /* Наклон для аммиака */
    float ratio_b_alkali;    /* Смещение для аммиака */
    float ratio_alpha_ph;    /* EMA фильтр pH */
    float ratio_log_delta;   /* Полуширина мёртвой зоны по log(R) */
} IterParams;

/* --- EMA STATE --- */
static int ema_initialized = 0;
static float ema_prev_c = 0.0f;
static float ema_prev_redox1 = 0.0f;
static float ema_prev_redox2 = 0.0f;

/* Snapshots */
static float current_cycle_snapshots[MAX_PHASES][CHANNELS];

/* v29: Heartbeat и статус связи */
static time_t g_last_heartbeat = 0;
static float g_connection_status = STATUS_OK;

/* v30: Глобальные ресурсы для cleanup */
static volatile sig_atomic_t g_stop = 0;
static FILE *g_csv_file = NULL;
static FILE *g_log_file = NULL;
static modbus_t *g_ctx_adam = NULL;
static modbus_t *g_ctx_ctrl = NULL;
static int g_fd_io = -1;

/* v33: Параметры итерации */
static uint32_t g_cycle_count = 0;        /* Счётчик циклов от старта программы */
static float g_phase_times[MAX_PHASES];   /* Расчётное время каждой фазы (мс) */
static float g_cycle_time = 0.0f;         /* Расчётное время полного цикла (мс) */

/* Utils */
static uint16_t voltage_to_code(double v) {
    const double v_min = AO_MIN_V; const double v_max = AO_MAX_V;
    const int code_min = 0; const int code_max = 4095;
    if (v < v_min) { v = v_min; }
    if (v > v_max) { v = v_max; }
    double k = (v - v_min) / (v_max - v_min);
    return (uint16_t)(k * (code_max - code_min) + 0.5);
}

static double code_to_voltage(uint16_t code) {
    const double v_min = AO_MIN_V; const double v_max = AO_MAX_V;
    const int code_min = 0; const int code_max = 4095;
    if (code > code_max) code = code_max;
    double k = ((double)code - code_min) / (double)(code_max - code_min);
    return v_min + k * (v_max - v_min);
}

static double timespec_to_ms(const struct timespec *ts) { 
    return (double)ts->tv_sec * 1000.0 + (double)ts->tv_nsec / 1.0e6; 
}

static void strtrim(char *s) {
    if (!s) return;
    char *p = s; 
    while (*p && isspace((unsigned char)*p)) p++;
    if (p != s) memmove(s, p, strlen(p) + 1);
    size_t len = strlen(s); 
    while (len > 0 && isspace((unsigned char)s[len - 1])) s[--len] = '\0';
}


static void timespec_add_ms(struct timespec *ts, int ms) {
    if (ms <= 0) return;
    ts->tv_sec += ms / 1000; 
    ts->tv_nsec += (ms % 1000) * 1000000L;
    while (ts->tv_nsec >= 1000000000L) { 
        ts->tv_nsec -= 1000000000L; 
        ts->tv_sec += 1; 
    }
}

static void wait_with_pause(struct timespec *t_set, int pause_ms) {
    if (pause_ms <= 0) return;
    timespec_add_ms(t_set, pause_ms);
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, t_set, NULL);
}

/* v35: Проверка размера файла */
static long get_file_size(const char *path) {
    struct stat st;
    if (stat(path, &st) == 0) {
        return st.st_size;
    }
    return 0;
}

/* v35: Проверка свободного места на диске (МБ) */
static long get_free_space_mb(const char *path) {
    struct statvfs stat;
    if (statvfs(path, &stat) == 0) {
        return (long)((stat.f_bavail * stat.f_frsize) / (1024 * 1024));
    }
    return -1;
}

/* v35: Ротация логов если превышен размер */
static void rotate_logs_if_needed(void) {
    /* Проверяем CSV */
    if (get_file_size(FILE_PREVIOUS) > MAX_LOG_SIZE_BYTES) {
        printf("[v34] Rotating %s (>10MB)\n", FILE_PREVIOUS);
        remove(FILE_PREVIOUS);
    }
    
    /* Проверяем лог */
    if (get_file_size(LOG_PREVIOUS) > MAX_LOG_SIZE_BYTES) {
        printf("[v34] Rotating %s (>10MB)\n", LOG_PREVIOUS);
        remove(LOG_PREVIOUS);
    }
    
    /* Проверяем свободное место */
    long free_mb = get_free_space_mb("/home/root");
    if (free_mb >= 0 && free_mb < MIN_FREE_SPACE_MB) {
        fprintf(stderr, "[v34] WARNING: Low disk space: %ld MB free!\n", free_mb);
        /* Удаляем старые файлы для освобождения места */
        remove(FILE_PREVIOUS);
        remove(LOG_PREVIOUS);
    }
}

/* v35: Включение TCP KeepAlive для Modbus соединения */
static void enable_tcp_keepalive(modbus_t *ctx) {
    if (!ctx) return;
    
    int socket_fd = modbus_get_socket(ctx);
    if (socket_fd < 0) return;
    
    int optval = 1;
    setsockopt(socket_fd, SOL_SOCKET, SO_KEEPALIVE, &optval, sizeof(optval));
    
    /* Настройка параметров KeepAlive для быстрой реакции */
    int keepidle = 10;   /* Секунд до первого keepalive */
    int keepintvl = 5;   /* Интервал между keepalive */
    int keepcnt = 3;     /* Количество попыток */
    
    setsockopt(socket_fd, IPPROTO_TCP, TCP_KEEPIDLE, &keepidle, sizeof(keepidle));
    setsockopt(socket_fd, IPPROTO_TCP, TCP_KEEPINTVL, &keepintvl, sizeof(keepintvl));
    setsockopt(socket_fd, IPPROTO_TCP, TCP_KEEPCNT, &keepcnt, sizeof(keepcnt));
}

/* v35: Санитизация float значения (защита от NaN/Inf) */
static float sanitize_float(float val, float default_val) {
    if (!isfinite(val)) {
        return default_val;
    }
    return val;
}

/* v30: Cleanup функция для корректного завершения */
static void cleanup_resources(void) {
    if (g_csv_file) { 
        fflush(g_csv_file);
        fclose(g_csv_file); 
        g_csv_file = NULL; 
    }
    if (g_log_file) { 
        fflush(g_log_file);
        fclose(g_log_file); 
        g_log_file = NULL; 
    }
    if (g_ctx_adam) { 
        modbus_close(g_ctx_adam); 
        modbus_free(g_ctx_adam); 
        g_ctx_adam = NULL; 
    }
    if (g_ctx_ctrl) { 
        modbus_close(g_ctx_ctrl); 
        modbus_free(g_ctx_ctrl); 
        g_ctx_ctrl = NULL; 
    }
    if (g_fd_io >= 0) { 
        AdamIO_Close(g_fd_io); 
        g_fd_io = -1; 
    }
}

static void handle_sigint(int sig) { 
    (void)sig; 
    g_stop = 1; 
}

/* Params */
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
    
    /* Modbus TCP defaults (ADAM-6224) */
    strncpy(p->rs485_ip, ADAM6224_IP, sizeof(p->rs485_ip) - 1);
    p->rs485_ip[sizeof(p->rs485_ip) - 1] = '\0';
    p->rs485_port = ADAM6224_PORT;
    p->rs485_slave = ADAM6224_SLAVE;
    
    /* v25: Analog Outputs defaults (OFF) */
    for (int i = 0; i < 3; i++) {
        p->ao[i].source = 0.0f;  /* AO_SRC_OFF */
        p->ao[i].min_val = 0.0f;
        p->ao[i].max_val = 100.0f;
    }
    
    /* v36: Параметры метода Ratio (раздельные формулы) */
    p->ratio_k_acid = 1.0f;
    p->ratio_b_acid = 7.0f;
    p->ratio_k_alkali = 1.0f;
    p->ratio_b_alkali = 7.0f;
    p->ratio_alpha_ph = 0.8f;
    p->ratio_log_delta = 0.05f;
}

static void update_phase_count(IterParams *p, int idx) {
    if (!p) return;
    if (idx + 1 > p->num_phases) p->num_phases = idx + 1;
    if (p->num_phases > MAX_PHASES) p->num_phases = MAX_PHASES;
}

static int parse_phase_key(const char *key, int *phase_idx, const char **suffix) {
    if (!key || !phase_idx || !suffix) return 0;
    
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

/* v27: Валидация и автокоррекция параметров фазы */
static void validate_phase_params(IterPhase *phase, int phase_num) {
    if (!phase) return;
    
    /* 1. Защита от step_mV = 0 */
    if (phase->step_mV == 0) {
        printf("[WARN] Phase %d: step_mV=0 is invalid! Setting to 100.\n", phase_num);
        phase->step_mV = 100;
    }
    
    /* 2. Автокоррекция знака step_mV */
    int range = phase->end_mV - phase->start_mV;
    if (range != 0) {
        int expected_sign = (range > 0) ? 1 : -1;
        int actual_sign = (phase->step_mV > 0) ? 1 : -1;
        
        if (expected_sign != actual_sign) {
            printf("[WARN] Phase %d: step_mV sign mismatch (start=%d, end=%d, step=%d). Auto-correcting to %d.\n",
                   phase_num, phase->start_mV, phase->end_mV, phase->step_mV, -phase->step_mV);
            phase->step_mV = -phase->step_mV;
        }
    }
    
    /* 3. Ограничение диапазона напряжения (±5V = ±5000 mV) */
    if (phase->start_mV < -5000) { 
        phase->start_mV = -5000; 
        printf("[WARN] Phase %d: start_mV clamped to -5000.\n", phase_num); 
    }
    if (phase->start_mV > 5000) { 
        phase->start_mV = 5000; 
        printf("[WARN] Phase %d: start_mV clamped to 5000.\n", phase_num); 
    }
    if (phase->end_mV < -5000) { 
        phase->end_mV = -5000; 
        printf("[WARN] Phase %d: end_mV clamped to -5000.\n", phase_num); 
    }
    if (phase->end_mV > 5000) { 
        phase->end_mV = 5000; 
        printf("[WARN] Phase %d: end_mV clamped to 5000.\n", phase_num); 
    }
    
    /* 4. Защита временных параметров */
    if (phase->settle_ms < 0) { phase->settle_ms = 0; }
    if (phase->pause_ms < 0) { phase->pause_ms = 0; }
    
    /* 5. period_ms должен быть >= settle_ms */
    int min_period = phase->settle_ms + 10;
    if (min_period < 50) min_period = 50;
    
    if (phase->period_ms < min_period) {
        printf("[WARN] Phase %d: period_ms=%d too small (min=%d). Auto-correcting.\n", 
               phase_num, phase->period_ms, min_period);
        phase->period_ms = min_period;
    }
}

/* v30: Валидация AO source */
static void validate_ao_config(AOConfig *ao, int ao_num) {
    if (!ao) return;
    
    int src = (int)(ao->source + 0.5f);
    if (src < AO_SRC_OFF || src > AO_SRC_MAX) {
        printf("[WARN] AO%d: Invalid source=%d. Setting to OFF.\n", ao_num, src);
        ao->source = (float)AO_SRC_OFF;
    }
}

/* v32: Парсит файл и возвращает количество распознанных параметров */
static int parse_params_file(FILE *fp, IterParams *p) {
    if (!fp || !p) return 0;
    
    int parsed = 0;
    char line[256];
    
    while (fgets(line, sizeof(line), fp)) {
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
        
        /* v36: Параметры метода Ratio (раздельные формулы) */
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
            if (ao_idx >= 0 && ao_idx < 3) {
                if (strcmp(key + 3, "_source") == 0) { p->ao[ao_idx].source = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_min") == 0) { p->ao[ao_idx].min_val = strtof(val, NULL); parsed++; continue; }
                if (strcmp(key + 3, "_max") == 0) { p->ao[ao_idx].max_val = strtof(val, NULL); parsed++; continue; }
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
        
        /* Modbus TCP Settings (ADAM-6224) */
        if (strcmp(key, "rs485_ip") == 0) {
            strncpy(p->rs485_ip, val, sizeof(p->rs485_ip) - 1);
            p->rs485_ip[sizeof(p->rs485_ip) - 1] = '\0';
            parsed++;
            continue;
        }
        if (strcmp(key, "rs485_port") == 0) { p->rs485_port = atoi(val); parsed++; continue; }
        if (strcmp(key, "rs485_slave") == 0) { p->rs485_slave = atoi(val); parsed++; continue; }
        
        if (strcmp(key, "repeats") == 0) { 
            long r = strtol(val, NULL, 10); 
            p->repeats = (r == 0 || r == -1) ? r : (r < 0 ? 1 : r); 
            parsed++;
            continue; 
        }
        
        int v = atoi(val); 
        int phase_idx = 0; 
        const char *suffix = key;
        parse_phase_key(key, &phase_idx, &suffix);
        
        if (phase_idx >= MAX_PHASES) phase_idx = MAX_PHASES - 1;
        IterPhase *phase = &p->phases[phase_idx]; 
        update_phase_count(p, phase_idx);
        
        if (strcmp(suffix, "start_mV") == 0) { phase->start_mV = v; parsed++; }
        else if (strcmp(suffix, "end_mV") == 0) { phase->end_mV = v; parsed++; }
        else if (strcmp(suffix, "step_mV") == 0) { phase->step_mV = v; parsed++; }
        else if (strcmp(suffix, "period_ms") == 0) { phase->period_ms = v; parsed++; }
        else if (strcmp(suffix, "settle_ms") == 0) { phase->settle_ms = v; parsed++; }
        else if (strcmp(suffix, "pause_ms") == 0) { phase->pause_ms = v; parsed++; }
        else if (strcmp(key, "phases") == 0) { 
            if (v >= 1 && v <= MAX_PHASES) { p->num_phases = v; parsed++; }
        }
    }
    
    fclose(fp); 
    
    if (p->num_phases < 1) p->num_phases = 1; 
    
    /* Валидация параметров фаз */
    for (int i = 0; i < p->num_phases; i++) {
        validate_phase_params(&p->phases[i], i + 1);
    }
    
    /* v30: Валидация AO конфигурации */
    for (int i = 0; i < 3; i++) {
        validate_ao_config(&p->ao[i], i + 1);
    }
    
    return parsed;
}

/* v32: Загрузка параметров с проверкой количества */
static int load_iter_params(const char *path, IterParams *p) {
    if (!path || !p) return -1;
    
    char bak_path[512];
    snprintf(bak_path, sizeof(bak_path), "%s.bak", path);
    
    init_iter_params(p);
    
    /* Пробуем основной файл */
    FILE *fp = fopen(path, "r");
    if (fp) {
        int parsed = parse_params_file(fp, p);
        
        if (parsed >= MIN_PARSED_PARAMS) {
            printf("Loaded %d params from %s\n", parsed, path);
            return 0;
        }
        
        fprintf(stderr, "WARNING: Only %d params in %s (min %d). Trying backup...\n", 
                parsed, path, MIN_PARSED_PARAMS);
        init_iter_params(p);  /* Сброс перед загрузкой backup */
    } else {
        fprintf(stderr, "WARNING: Cannot open %s. Trying backup...\n", path);
    }
    
    /* Пробуем backup */
    fp = fopen(bak_path, "r");
    if (fp) {
        int parsed = parse_params_file(fp, p);
        
        if (parsed >= MIN_PARSED_PARAMS) {
            printf("Loaded %d params from backup %s\n", parsed, bak_path);
            return 0;
        }
        
        fprintf(stderr, "WARNING: Only %d params in backup (min %d). Using defaults.\n", 
                parsed, MIN_PARSED_PARAMS);
    } else {
        fprintf(stderr, "WARNING: Cannot open backup %s. Using defaults.\n", bak_path);
    }
    
    /* Используем defaults */
    init_iter_params(p);
    fprintf(stderr, "ERROR: No valid config found. Using defaults.\n");
    return -1;
}

typedef enum { CONTROL_RUNNING = 0, CONTROL_STOPPED = 1 } ControlState;

static float regs_to_float(const uint16_t *regs) { 
    union { float f; uint32_t u; } conv; 
    conv.u = ((uint32_t)regs[0] << 16) | (uint32_t)regs[1]; 
    return conv.f; 
}

static void float_to_regs(float v, uint16_t *regs) { 
    union { float f; uint32_t u; } conv; 
    conv.f = v; 
    regs[0] = (uint16_t)((conv.u >> 16) & 0xFFFFu); 
    regs[1] = (uint16_t)(conv.u & 0xFFFFu); 
}

/* v29: Функция записи heartbeat */
static void write_heartbeat(void) {
    time_t now = time(NULL);
    if (now - g_last_heartbeat >= HEARTBEAT_INTERVAL) {
        FILE *f = fopen(HEARTBEAT_FILE, "w");
        if (f) { 
            fprintf(f, "%ld", (long)now); 
            fclose(f); 
        }
        g_last_heartbeat = now;
    }
}

/* v29: Функция записи статуса связи в Modbus */
static void write_connection_status(modbus_t *ctrl_ctx) {
    if (!ctrl_ctx) return;
    uint16_t regs[2];
    float_to_regs(g_connection_status, regs);
    modbus_write_registers(ctrl_ctx, STATUS_REG_ADDR, 2, regs);
}

/* v33: Расчёт времени фазы (теоретическое) */
static float calc_phase_time_ms(const IterPhase *phase) {
    if (!phase || phase->step_mV == 0) return 0.0f;
    int steps = abs((phase->end_mV - phase->start_mV) / phase->step_mV) + 1;
    /* Первый шаг выполняется сразу, ожидание period_ms только между шагами */
    return (float)((steps - 1) * phase->period_ms + phase->pause_ms);
}

/* v33: Расчёт времени всех фаз и полного цикла */
static void calc_iteration_times(const IterParams *p) {
    if (!p) return;
    g_cycle_time = 0.0f;
    for (int i = 0; i < MAX_PHASES; i++) {
        if (i < p->num_phases) {
            g_phase_times[i] = calc_phase_time_ms(&p->phases[i]);
        } else {
            g_phase_times[i] = 0.0f;
        }
        g_cycle_time += g_phase_times[i];
    }
}

/* v33: Запись параметров итерации в Modbus регистры */
static void write_iteration_status(modbus_t *ctrl_ctx, int current_phase, float time_remaining_ms) {
    if (!ctrl_ctx) return;
    
    uint16_t regs[ITER_STATUS_COUNT];
    
    /* Расчётное время цикла */
    float_to_regs(g_cycle_time, &regs[0]);
    
    /* Расчётное время каждой фазы */
    for (int i = 0; i < MAX_PHASES; i++) {
        float_to_regs(g_phase_times[i], &regs[2 + i * 2]);
    }
    
    /* Счётчик циклов */
    float_to_regs((float)g_cycle_count, &regs[12]);
    
    /* Время до конца цикла */
    float_to_regs(time_remaining_ms, &regs[14]);
    
    /* Номер текущей фазы */
    float_to_regs((float)current_phase, &regs[16]);
    
    modbus_write_registers(ctrl_ctx, ITER_STATUS_BASE, ITER_STATUS_COUNT, regs);
}

/* Функция чтения времени изменения файла */
static int read_file_mtime(const char *path, time_t *out) { 
    if (!path || !out) return -1;
    struct stat st; 
    if (stat(path, &st) == -1) return -1; 
    *out = st.st_mtime; 
    return 0; 
}

static void poll_control_commands(modbus_t *ctx, ControlState *state, int *restart_requested) {
    if (!ctx || !state || !restart_requested) return;
    
    uint16_t regs[CONTROL_REG_COUNT] = {0};
    int rc = modbus_read_registers(ctx, CONTROL_REG_ADDR, CONTROL_REG_COUNT, regs);
    
    if (rc == -1) {
        if (errno == EPIPE || errno == ECONNRESET || errno == ETIMEDOUT || errno == EBADF) {
            static time_t last_log = 0; 
            time_t now = time(NULL);
            if (now - last_log > 5) { 
                fprintf(stderr, "Lost Local Server. Reconnecting...\n"); 
                last_log = now; 
            }
            modbus_close(ctx); 
            if (modbus_connect(ctx) == -1) return;
            modbus_read_registers(ctx, CONTROL_REG_ADDR, CONTROL_REG_COUNT, regs);
        } else return;
    }
    
    float cmd = regs_to_float(regs);
    uint16_t mask = 0;
    
    if (fabsf(cmd - 1.0f) < 0.001f) mask = CMD_START; 
    else if (fabsf(cmd - 2.0f) < 0.001f) mask = CMD_STOP; 
    else if (fabsf(cmd - 3.0f) < 0.001f) mask = CMD_RESTART;
    
    if (mask != 0) {
        uint16_t zeros[2] = {0}; 
        modbus_write_registers(ctx, CONTROL_REG_ADDR, 2, zeros);
        
        if (mask & CMD_RESTART) { *restart_requested = 1; *state = CONTROL_RUNNING; }
        if (mask & CMD_STOP) { *state = CONTROL_STOPPED; }
        if (mask & CMD_START) { *state = CONTROL_RUNNING; }
        return;
    }
    
    if (regs[0] != 0) {
        modbus_write_register(ctx, CONTROL_REG_ADDR, 0);
        if (regs[0] & CMD_RESTART) { *restart_requested = 1; *state = CONTROL_RUNNING; }
        if (regs[0] & CMD_STOP) { *state = CONTROL_STOPPED; }
        if (regs[0] & CMD_START) { *state = CONTROL_RUNNING; }
    }
}

/* --- EMA Helper --- */
static float calculate_ema(float new_val, float prev_val, float alpha) {
    /* Ограничиваем Alpha [0..1] */
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    
    /* Формула: EMA = Old * Alpha + New * (1 - Alpha) */
    return prev_val * alpha + new_val * (1.0f - alpha);
}

/* --- ADAM-6224 Analog Output Functions --- */

/* Инициализация типов выходов ADAM-6224 */
static int init_adam6224_ao_types(modbus_t *ctx) {
    if (!ctx) return -1;
    
    uint16_t ao_types[4] = {
        AO_TYPE_PM5V,    /* AO0: ±5V (для итераций) */
        AO_TYPE_4_20MA,  /* AO1: 4-20 mA */
        AO_TYPE_4_20MA,  /* AO2: 4-20 mA */
        AO_TYPE_4_20MA   /* AO3: 4-20 mA */
    };
    
    if (modbus_write_registers(ctx, AO_TYPE_REG_BASE, 4, ao_types) == -1) {
        fprintf(stderr, "Failed to init AO types: %s\n", modbus_strerror(errno));
        return -1;
    }
    printf("ADAM-6224 AO types initialized: AO0=±5V, AO1-3=4-20mA\n");
    return 0;
}

/* Преобразование значения в mA (4-20) */
static float value_to_mA(float value, float min_val, float max_val) {
    /* v30: Улучшенная защита от деления на 0 */
    float range = max_val - min_val;
    if (fabsf(range) < 0.001f) return 4.0f;
    
    float ratio = (value - min_val) / range;
    
    /* Ограничение 0...1 */
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    
    return 4.0f + ratio * 16.0f;  /* 4-20 mA */
}

/* Преобразование mA в код для ADAM-6224 (4-20 mA режим) */
static uint16_t mA_to_code(float mA) {
    if (mA < 4.0f) mA = 4.0f;
    if (mA > 20.0f) mA = 20.0f;
    
    float ratio = (mA - 4.0f) / 16.0f;
    return (uint16_t)(ratio * 4095.0f + 0.5f);
}

/* Запись значения на аналоговый выход */
static void write_ao_output(modbus_t *ctx, int ao_channel, float mA) {
    if (!ctx || ao_channel < 0 || ao_channel > 3) return;
    
    uint16_t code = mA_to_code(mA);
    modbus_write_register(ctx, ao_channel, code);
}

/* Глобальные переменные для хранения последних значений химии */
static float g_last_pH = 7.0f;
static float g_last_C_filt = 0.0f;
static float g_last_R1_avg = 0.0f;
static float g_last_R2_avg = 0.0f;

/* v35: Глобальные переменные для результатов Ratio */
static float g_last_R = 1.0f;            /* v36: Соотношение токов */
static float g_last_pH_R = 7.0f;
static float g_last_C_R = 0.0f;          /* v36: Знаковая концентрация */
static float g_last_C_R_acid = 0.0f;     /* v36: Концентрация кислоты */
static float g_last_C_R_alkali = 0.0f;   /* v36: Концентрация аммиака */
static float ema_ratio_prev_ph = 0.0f;   /* v36: EMA для pH */
static int ema_ratio_initialized = 0;    /* v36: Флаг инициализации EMA */

/* v35: Суточный лог - отслеживание текущего дня */
static int g_results_log_day = -1;  /* День месяца последней записи */

/* Глобальные переменные для хранения текущих значений AO (вычисленных) */
static float g_ao0_voltage = 0.0f;
static float g_ao1_mA = 0.0f;
static float g_ao2_mA = 0.0f;
static float g_ao3_mA = 0.0f;

/* Запись вычисленных значений AO в Modbus регистры сервера (1016-1023) */
#define AO_VALUES_REG_START 1016

static void write_ao_values_to_server(modbus_t *ctrl_ctx) {
    if (!ctrl_ctx) return;
    
    uint16_t regs[2];
    
    /* AO0: Напряжение (±5V) -> регистры 1016-1017 */
    float_to_regs(g_ao0_voltage, regs);
    modbus_write_registers(ctrl_ctx, AO_VALUES_REG_START, 2, regs);
    
    /* AO1: Ток (4-20 mA) -> регистры 1018-1019 */
    float_to_regs(g_ao1_mA, regs);
    modbus_write_registers(ctrl_ctx, AO_VALUES_REG_START + 2, 2, regs);
    
    /* AO2: Ток (4-20 mA) -> регистры 1020-1021 */
    float_to_regs(g_ao2_mA, regs);
    modbus_write_registers(ctrl_ctx, AO_VALUES_REG_START + 4, 2, regs);
    
    /* AO3: Ток (4-20 mA) -> регистры 1022-1023 */
    float_to_regs(g_ao3_mA, regs);
    modbus_write_registers(ctrl_ctx, AO_VALUES_REG_START + 6, 2, regs);
}

/* Вывод параметров на AO1-AO3 и сохранение вычисленных значений */
static void update_analog_outputs(modbus_t *ctx, const IterParams *par) {
    if (!ctx || !par) return;
    
    /* v35: Расширен до 8 источников (0-7) */
    float params[9] = {
        0.0f,               /* 0: OFF */
        g_last_pH,          /* 1: pH (старый метод) */
        g_last_C_filt,      /* 2: C (старый метод) */
        g_last_R1_avg,      /* 3: Redox 1 */
        g_last_R2_avg,      /* 4: Redox 2 */
        g_last_pH_R,        /* 5: pH_R (метод Ratio) */
        g_last_C_R,         /* 6: C_R (знаковая концентрация, метод Ratio) */
        g_last_C_R_acid,    /* 7: C_acid (метод Ratio) */
        g_last_R            /* 8: R соотношение токов (метод Ratio) */
    };
    float ao_mA[3] = {0.0f, 0.0f, 0.0f};
    
    for (int i = 0; i < 3; i++) {
        int src = (int)(par->ao[i].source + 0.5f);
        int ao_channel = i + 1;
        
        /* v30: Проверка валидности source */
        if (src == AO_SRC_OFF || src < 0 || src > AO_SRC_MAX) {
            ao_mA[i] = 0.0f;
            write_ao_output(ctx, ao_channel, 0.0f);
        } else {
            float val = params[src];
            float mA = value_to_mA(val, par->ao[i].min_val, par->ao[i].max_val);
            ao_mA[i] = mA;
            write_ao_output(ctx, ao_channel, mA);
        }
    }
    
    g_ao1_mA = ao_mA[0];
    g_ao2_mA = ao_mA[1];
    g_ao3_mA = ao_mA[2];
}

/* --- MAIN MATH --- */
static void PerformChemistryCalculation(IterParams *par, modbus_t *ctrl_ctx) {
    if (!par) return;
    
    /* === 1. pH (Channel 1 sum) === */
    if (par->num_phases >= 2) {
        float I_ph1 = current_cycle_snapshots[0][1];
        float I_ph2 = current_cycle_snapshots[1][1];
        float C_raw = (I_ph1 * par->tok1_k + I_ph2 * par->tok2_k) * par->calc_k_sum + par->calc_b_sum;

        /* EMA Filter */
        if (!ema_initialized) {
            ema_prev_c = C_raw;
        } else {
            ema_prev_c = calculate_ema(C_raw, ema_prev_c, par->calc_alpha_c);
        }
        float C_filt = ema_prev_c;

        float C_acid = 0.0f, C_alkali = 0.0f, pH = par->calc_ph_neutral;
        
        if (C_filt < -fabsf(par->calc_deadband_acid)) {
            C_acid = fabsf(C_filt);
            float C_log_arg = C_acid / 10.0f;
            if (C_log_arg > 0.000001f) 
                pH = par->calc_k_acid * log10f(C_log_arg) + par->calc_b_acid;
        } else if (C_filt > fabsf(par->calc_deadband_alkali)) {
            C_alkali = C_filt;
            float C_log_arg = C_alkali / 100.0f;
            if (C_log_arg > 0.000001f) 
                pH = par->calc_k_alkali * log10f(C_log_arg) + par->calc_b_alkali;
        }

        /* v35: Санитизация значений перед записью в Modbus */
        C_raw = sanitize_float(C_raw, 0.0f);
        C_filt = sanitize_float(C_filt, 0.0f);
        C_acid = sanitize_float(C_acid, 0.0f);
        C_alkali = sanitize_float(C_alkali, 0.0f);
        pH = sanitize_float(pH, par->calc_ph_neutral);

        g_last_pH = pH;
        g_last_C_filt = C_filt;

        if (ctrl_ctx) {
            uint16_t regs[10]; 
            union { float f; uint32_t u; } c;
            c.f = C_raw; regs[0]=c.u>>16; regs[1]=c.u&0xFFFF;
            c.f = C_filt; regs[2]=c.u>>16; regs[3]=c.u&0xFFFF;
            c.f = C_acid; regs[4]=c.u>>16; regs[5]=c.u&0xFFFF;
            c.f = C_alkali; regs[6]=c.u>>16; regs[7]=c.u&0xFFFF;
            c.f = pH; regs[8]=c.u>>16; regs[9]=c.u&0xFFFF;
            modbus_write_registers(ctrl_ctx, CHEM_RESULTS_ADDR, 10, regs);
        }
    } else {
        printf("[WARN] Chemistry skipped! Need >= 2 phases, got %d.\n", par->num_phases);
    }

    /* === 2. REDOX (Channels 2 & 3) === */
    if (par->num_phases > 0) {
        int last_ph = par->num_phases - 1;
        float r1_raw = current_cycle_snapshots[last_ph][2];
        float r2_raw = current_cycle_snapshots[last_ph][3];

        if (!ema_initialized) {
            ema_prev_redox1 = r1_raw;
            ema_prev_redox2 = r2_raw;
            ema_initialized = 1;
        } else {
            ema_prev_redox1 = calculate_ema(r1_raw, ema_prev_redox1, par->calc_alpha_redox1);
            ema_prev_redox2 = calculate_ema(r2_raw, ema_prev_redox2, par->calc_alpha_redox2);
        }
        
        float r1_avg = ema_prev_redox1;
        float r2_avg = ema_prev_redox2;

        /* v35: Санитизация значений Redox */
        r1_raw = sanitize_float(r1_raw, 0.0f);
        r1_avg = sanitize_float(r1_avg, 0.0f);
        r2_raw = sanitize_float(r2_raw, 0.0f);
        r2_avg = sanitize_float(r2_avg, 0.0f);

        g_last_R1_avg = r1_avg;
        g_last_R2_avg = r2_avg;

        if (ctrl_ctx) {
            uint16_t regs[8]; 
            union { float f; uint32_t u; } c;
            c.f = r1_raw; regs[0]=c.u>>16; regs[1]=c.u&0xFFFF;
            c.f = r1_avg; regs[2]=c.u>>16; regs[3]=c.u&0xFFFF;
            c.f = r2_raw; regs[4]=c.u>>16; regs[5]=c.u&0xFFFF;
            c.f = r2_avg; regs[6]=c.u>>16; regs[7]=c.u&0xFFFF;
            modbus_write_registers(ctrl_ctx, CHEM_RESULTS_ADDR + 10, 8, regs);
        }
        printf("Redox1: %.3f/%.3f  Redox2: %.3f/%.3f\n", r1_raw, r1_avg, r2_raw, r2_avg);
    }
}

/* v36: Расчёт методом Ratio с раздельными формулами для кислоты/аммиака */
static void PerformRatioCalculation(IterParams *par, modbus_t *ctrl_ctx) {
    if (!par || par->num_phases < 2) return;
    
    /* Фаза 1 = катод, Фаза 2 = анод */
    float I_cat = current_cycle_snapshots[0][1];  /* AI1 фаза 1 */
    float I_an  = current_cycle_snapshots[1][1];  /* AI1 фаза 2 */
    
    /* Порог валидности сигнала: 0.01 мА */
    #define CURRENT_THRESHOLD 0.01f
    
    /* Проверка валидности сигнала */
    if (fabsf(I_cat) < CURRENT_THRESHOLD || fabsf(I_an) < CURRENT_THRESHOLD) {
        /* Сигнал невалиден — датчик отключен или слишком слабый */
        float pH = par->calc_ph_neutral;
        float R = 1.0f;
        float C = 0.0f;
        float C_acid = 0.0f;
        float C_alkali = 0.0f;
        
        /* Сохраняем для AO */
        g_last_R = R;
        g_last_pH_R = pH;
        g_last_C_R = C;
        g_last_C_R_acid = C_acid;
        g_last_C_R_alkali = C_alkali;
        
        /* Запись в регистры 4100-4111 */
        if (ctrl_ctx) {
            uint16_t regs[12];
            union { float f; uint32_t u; } c;
            c.f = R;        regs[0]=c.u>>16; regs[1]=c.u&0xFFFF;
            c.f = pH;       regs[2]=c.u>>16; regs[3]=c.u&0xFFFF;  /* pH_raw */
            c.f = pH;       regs[4]=c.u>>16; regs[5]=c.u&0xFFFF;  /* pH filtered */
            c.f = C;        regs[6]=c.u>>16; regs[7]=c.u&0xFFFF;
            c.f = C_acid;   regs[8]=c.u>>16; regs[9]=c.u&0xFFFF;
            c.f = C_alkali; regs[10]=c.u>>16; regs[11]=c.u&0xFFFF;
            modbus_write_registers(ctrl_ctx, RATIO_RESULTS_ADDR, 12, regs);
        }
        
        printf("Ratio: INVALID (I_cat=%.4f, I_an=%.4f < %.2f mA)\n", I_cat, I_an, CURRENT_THRESHOLD);
        return;
    }
    
    /* Шаг 1: Отношение токов с защитой от нуля (ε = 0.001) */
    float I_cat_abs = fabsf(I_cat) + 0.001f;
    float I_an_abs = fabsf(I_an) + 0.001f;
    float R = I_an_abs / I_cat_abs;
    float log_R = log10f(R);
    
    /* Шаг 2: Расчёт pH по области (определяется по log_R) */
    float pH_raw;
    float delta = par->ratio_log_delta;
    
    if (log_R < -delta) {
        /* КИСЛОТА: R < 10^(-delta) */
        pH_raw = par->ratio_k_acid * log_R + par->ratio_b_acid;
    } else if (log_R > +delta) {
        /* АММИАК: R > 10^(+delta) */
        pH_raw = par->ratio_k_alkali * log_R + par->ratio_b_alkali;
    } else {
        /* НЕЙТРАЛЬ */
        pH_raw = par->calc_ph_neutral;
    }
    
    /* Шаг 3: EMA фильтр pH */
    float pH;
    if (!ema_ratio_initialized) {
        ema_ratio_prev_ph = pH_raw;
        ema_ratio_initialized = 1;
        pH = pH_raw;
    } else {
        pH = calculate_ema(pH_raw, ema_ratio_prev_ph, par->ratio_alpha_ph);
        ema_ratio_prev_ph = pH;
    }
    
    /* Шаг 4: Обратный расчёт концентрации из pH */
    float C = 0.0f;
    float C_acid = 0.0f;
    float C_alkali = 0.0f;
    
    if (log_R < -delta) {
        /* КИСЛОТА: C_acid = 10 × 10^((pH - b_acid) / k_acid) */
        if (fabsf(par->calc_k_acid) > 0.0001f) {
            float exponent = (pH - par->calc_b_acid) / par->calc_k_acid;
            C_acid = 10.0f * powf(10.0f, exponent);
        }
        C = -C_acid;  /* Знаковая: отрицательная для кислоты */
    } else if (log_R > +delta) {
        /* АММИАК: C_alkali = 100 × 10^((pH - b_alkali) / k_alkali) */
        if (fabsf(par->calc_k_alkali) > 0.0001f) {
            float exponent = (pH - par->calc_b_alkali) / par->calc_k_alkali;
            C_alkali = 100.0f * powf(10.0f, exponent);
        }
        C = +C_alkali;  /* Знаковая: положительная для аммиака */
    }
    /* Иначе: нейтраль, C = 0 */
    
    /* Санитизация */
    R = sanitize_float(R, 1.0f);
    pH_raw = sanitize_float(pH_raw, par->calc_ph_neutral);
    pH = sanitize_float(pH, par->calc_ph_neutral);
    C = sanitize_float(C, 0.0f);
    C_acid = sanitize_float(C_acid, 0.0f);
    C_alkali = sanitize_float(C_alkali, 0.0f);
    
    /* Сохраняем для AO и логов */
    g_last_R = R;
    g_last_pH_R = pH;
    g_last_C_R = C;
    g_last_C_R_acid = C_acid;
    g_last_C_R_alkali = C_alkali;
    
    /* Запись в регистры 4100-4111 */
    if (ctrl_ctx) {
        uint16_t regs[12];
        union { float f; uint32_t u; } conv;
        conv.f = R;        regs[0]=conv.u>>16;  regs[1]=conv.u&0xFFFF;
        conv.f = pH_raw;   regs[2]=conv.u>>16;  regs[3]=conv.u&0xFFFF;
        conv.f = pH;       regs[4]=conv.u>>16;  regs[5]=conv.u&0xFFFF;
        conv.f = C;        regs[6]=conv.u>>16;  regs[7]=conv.u&0xFFFF;
        conv.f = C_acid;   regs[8]=conv.u>>16;  regs[9]=conv.u&0xFFFF;
        conv.f = C_alkali; regs[10]=conv.u>>16; regs[11]=conv.u&0xFFFF;
        modbus_write_registers(ctrl_ctx, RATIO_RESULTS_ADDR, 12, regs);
    }
    
    printf("Ratio v36: R=%.4f, pH=%.2f (raw %.2f), C=%.3f (acid=%.3f, alk=%.3f)\n", 
           R, pH, pH_raw, C, C_acid, C_alkali);
}

/* v35: Проверка необходимости ротации суточного лога */
static int check_results_log_rotation(void) {
    time_t now = time(NULL);
    struct tm *tm_now = localtime(&now);
    int current_day = tm_now->tm_mday;
    
    /* Первый запуск - инициализация дня */
    if (g_results_log_day < 0) {
        g_results_log_day = current_day;
        return 0;
    }
    
    /* Проверка смены дня (полночь) */
    if (current_day != g_results_log_day) {
        g_results_log_day = current_day;
        return 1;
    }
    
    /* Проверка размера файла */
    struct stat st;
    if (stat(RESULTS_LOG_CURRENT, &st) == 0) {
        if (st.st_size > RESULTS_LOG_MAX_SIZE) {
            return 1;
        }
    }
    
    return 0;
}

/* v35: Ротация суточного лога */
static void rotate_results_log(void) {
    remove(RESULTS_LOG_PREVIOUS);
    rename(RESULTS_LOG_CURRENT, RESULTS_LOG_PREVIOUS);
    printf("Results log rotated: %s -> %s\n", RESULTS_LOG_CURRENT, RESULTS_LOG_PREVIOUS);
}

/* v35: Запись строки в суточный лог результатов */
static void WriteResultsLog(IterParams *par) {
    if (!par) return;
    
    /* Проверка и ротация */
    if (check_results_log_rotation()) {
        rotate_results_log();
    }
    
    /* Открытие файла (append) */
    int need_header = 0;
    struct stat st;
    if (stat(RESULTS_LOG_CURRENT, &st) != 0 || st.st_size == 0) {
        need_header = 1;
    }
    
    FILE *fp = fopen(RESULTS_LOG_CURRENT, "a");
    if (!fp) {
        fprintf(stderr, "Cannot open results log: %s\n", RESULTS_LOG_CURRENT);
        return;
    }
    
    /* Заголовок если файл новый */
    if (need_header) {
        fprintf(fp, "timestamp_ms;date;time;"
                    "pH;C_filt;"
                    "Redox1_avg;Redox2_avg;"
                    "R;pH_R;C_R;C_R_acid;C_R_alkali");
        /* Сырые данные всех фаз */
        for (int ph = 0; ph < par->num_phases && ph < MAX_PHASES; ph++) {
            for (int ch = 0; ch < CHANNELS; ch++) {
                fprintf(fp, ";ph%d_AI%d", ph + 1, ch);
            }
        }
        fprintf(fp, "\n");
    }
    
    /* Время */
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    long long timestamp_ms = (long long)ts.tv_sec * 1000LL + ts.tv_nsec / 1000000LL;
    
    time_t now = ts.tv_sec;
    struct tm *tm_now = localtime(&now);
    char date_buf[16], time_buf[16];
    strftime(date_buf, sizeof(date_buf), "%Y-%m-%d", tm_now);
    strftime(time_buf, sizeof(time_buf), "%H:%M:%S", tm_now);
    
    /* Основные данные */
    fprintf(fp, "%lld;%s;%s;", timestamp_ms, date_buf, time_buf);
    
    /* Старый метод */
    fprintf(fp, "%.4f;%.4f;", g_last_pH, g_last_C_filt);
    
    /* Redox */
    fprintf(fp, "%.4f;%.4f;", g_last_R1_avg, g_last_R2_avg);
    
    /* Ratio v36 */
    fprintf(fp, "%.4f;%.4f;%.4f;%.4f;%.4f", g_last_R, g_last_pH_R, g_last_C_R, g_last_C_R_acid, g_last_C_R_alkali);
    
    /* Сырые данные всех фаз (AI0-AI7) */
    for (int ph = 0; ph < par->num_phases && ph < MAX_PHASES; ph++) {
        for (int ch = 0; ch < CHANNELS; ch++) {
            fprintf(fp, ";%.6f", current_cycle_snapshots[ph][ch]);
        }
    }
    fprintf(fp, "\n");
    
    fflush(fp);
    fclose(fp);
}

/* v30: Безопасный reconnect к ADAM-6224 */
static int reconnect_adam6224(modbus_t *ctx) {
    if (!ctx) return -1;
    
    int attempts = 0;
    
    while (!g_stop && attempts < RECONNECT_MAX_ATTEMPTS) {
        modbus_close(ctx);
        sleep(RECONNECT_DELAY_SEC);
        attempts++;
        
        fprintf(stderr, "ADAM-6224 reconnect attempt %d/%d...\n", attempts, RECONNECT_MAX_ATTEMPTS);
        
        if (modbus_connect(ctx) == 0) {
            g_connection_status = STATUS_OK;
            printf("ADAM-6224 reconnected successfully.\n");
            return 0;
        }
    }
    
    fprintf(stderr, "ADAM-6224 unreachable after %d attempts.\n", attempts);
    g_connection_status = STATUS_ADAM6224;
    return -1;
}

int main(void) {
    /* Установка обработчиков сигналов */
    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);
    
    /* v35: Ротация логов при старте если превышен размер */
    rotate_logs_if_needed();
    
    IterParams par; 
    if (load_iter_params(ITER_PARAMS_FILE, &par) != 0) {
        return -1;
    }
    calc_iteration_times(&par);  /* v33: расчёт времени фаз */
    
    time_t params_mtime = 0; 
    read_file_mtime(ITER_PARAMS_FILE, &params_mtime);

    /* Открытие ADAM IO */
    int io_retry = 0;
    while (!g_stop) {
        int ret = AdamIO_Open(&g_fd_io);
        if (ret >= 0) { 
            printf("ADAM IO Driver Open Success (fd=%d)\n", g_fd_io); 
            break; 
        }
        if (io_retry++ % 5 == 0) 
            fprintf(stderr, "Waiting for ADAM IO driver (libadamapi)...\n");
        sleep(1);
    }
    
    if (g_stop) {
        cleanup_resources();
        return 0;
    }
    
    AI_SetAutoFilterEnabled(g_fd_io, 0x00, 0); 
    AI_SetIntegrationMode(g_fd_io, 0xA0);

    /* Подключение к ADAM-6224 */
    g_ctx_adam = modbus_new_tcp(par.rs485_ip, par.rs485_port);
    if (!g_ctx_adam) {
        fprintf(stderr, "FATAL: Cannot create Modbus context for ADAM-6224 (%s:%d).\n", 
                par.rs485_ip, par.rs485_port);
        cleanup_resources();
        return -1;
    }
    
    modbus_set_slave(g_ctx_adam, par.rs485_slave);
    modbus_set_response_timeout(g_ctx_adam, 2, 0);
    
    int retry = 0;
    while (!g_stop) {
        if (modbus_connect(g_ctx_adam) == 0) { 
            printf("AO Connected to %s:%d.\n", par.rs485_ip, par.rs485_port);
            /* v35: Включаем TCP KeepAlive */
            enable_tcp_keepalive(g_ctx_adam);
            break; 
        }
        if (retry++ % 5 == 0) 
            fprintf(stderr, "AO Wait (connecting to %s:%d)...\n", par.rs485_ip, par.rs485_port);
        sleep(1);
    }
    
    if (g_stop) {
        cleanup_resources();
        return 0;
    }

    /* Инициализация типов выходов ADAM-6224 */
    init_adam6224_ao_types(g_ctx_adam);

    /* Подключение к локальному серверу */
    g_ctx_ctrl = modbus_new_tcp(MODBUS_CTRL_IP, MODBUS_CTRL_PORT);
    if (g_ctx_ctrl) { 
        modbus_set_slave(g_ctx_ctrl, MODBUS_CTRL_SLAVE); 
        if (modbus_connect(g_ctx_ctrl) == 0) {
            /* v35: Включаем TCP KeepAlive */
            enable_tcp_keepalive(g_ctx_ctrl);
        }
        modbus_set_response_timeout(g_ctx_ctrl, 1, 0); 
    }

    ControlState ctrl_state = CONTROL_RUNNING;
    int restart_requested = 0;

    while (!g_stop) {
        write_heartbeat();
        
        if (restart_requested) { 
            load_iter_params(ITER_PARAMS_FILE, &par); 
            calc_iteration_times(&par);  /* v33 */
            printf("Restarted (Command).\n"); 
            restart_requested = 0; 
            read_file_mtime(ITER_PARAMS_FILE, &params_mtime);
        } else {
            /* Автоматическая перезагрузка параметров при изменении файла */
            time_t current_mtime = 0;
            if (read_file_mtime(ITER_PARAMS_FILE, &current_mtime) == 0) {
                if (current_mtime != params_mtime) {
                    printf("Params file changed. Reloading...\n");
                    load_iter_params(ITER_PARAMS_FILE, &par);
                    calc_iteration_times(&par);  /* v33 */
                    params_mtime = current_mtime;
                }
            }
        }
        
        struct timespec t0; 
        clock_gettime(CLOCK_MONOTONIC, &t0); 
        struct timespec t_set = t0;
        float prev_ai[8] = {0};
        long cycle = 0; 
        int abort_loops = 0;

        printf("Starting loop...\n");

        /* Сброс фильтров перед новой серией измерений */
        ema_initialized = 0;
        ema_prev_c = 0.0f;
        ema_prev_redox1 = 0.0f;
        ema_prev_redox2 = 0.0f;

        for (; (par.repeats == 0 || cycle < par.repeats) && !g_stop && !abort_loops; ++cycle) {
            write_heartbeat();
            write_connection_status(g_ctx_ctrl);
            
            /* v35: Сброс t_set на текущее время в начале каждого цикла */
            clock_gettime(CLOCK_MONOTONIC, &t_set);
            
            poll_control_commands(g_ctx_ctrl, &ctrl_state, &restart_requested);
            if (restart_requested || ctrl_state == CONTROL_STOPPED) break;

            /* Rotate log file for this cycle */
            if (g_log_file) { 
                fflush(g_log_file);
                fclose(g_log_file); 
                g_log_file = NULL; 
            }
            g_log_file = fopen(LOG_CURRENT, "w");
            if (g_log_file) {
                if (dup2(fileno(g_log_file), STDOUT_FILENO) == -1) {
                    fprintf(stderr, "Failed to redirect stdout to log file\n");
                }
                setvbuf(stdout, NULL, _IOLBF, 0);
            }

            /* Открытие CSV файла */
            if (g_csv_file) {
                fflush(g_csv_file);
                fclose(g_csv_file);
                g_csv_file = NULL;
            }
            g_csv_file = fopen(FILE_CURRENT, "w");
            if (g_csv_file) {
                fprintf(g_csv_file, "cycle;phase;idx;time_ms;iter_mV;ao_V;AI0;AI1;AI2;AI3;AI4;AI5;AI6;AI7;"
                        "Calc0;Calc1;Calc2;Calc3;Calc4;Calc5;Calc6;Calc7\n");
                fflush(g_csv_file);
            }

            int cycle_success = 1;

            for (int ph = 0; ph < par.num_phases && !g_stop && !abort_loops; ++ph) {
                poll_control_commands(g_ctx_ctrl, &ctrl_state, &restart_requested);
                if (restart_requested || ctrl_state == CONTROL_STOPPED) { 
                    cycle_success = 0; 
                    break; 
                }

                IterPhase *phase = &par.phases[ph];
                int iter_mV = phase->start_mV;
                int idx = 0;
                int phase_had_steps = 0;
                int last_step_valid = 0;
                int reached_end = 0;
                
                float last_calc[8] = {0};
                time_t last_print_time = 0;
                
                /* v30: Корректная обработка случая start_mV == end_mV */
                int is_single_point = (phase->start_mV == phase->end_mV);
                
                while (!g_stop && ctrl_state == CONTROL_RUNNING && !restart_requested && !reached_end) {
                    write_heartbeat();
                    
                    poll_control_commands(g_ctx_ctrl, &ctrl_state, &restart_requested);
                    if (restart_requested || ctrl_state == CONTROL_STOPPED) { 
                        cycle_success = 0; 
                        break; 
                    }

                    if (phase_had_steps != 0) {
                        timespec_add_ms(&t_set, phase->period_ms);
                    }
                    
                    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t_set, NULL);
                    phase_had_steps = 1;

                    uint16_t code = voltage_to_code((double)iter_mV / 1000.0);
                    g_ao0_voltage = (float)iter_mV / 1000.0f;
                    
                    /* v30: Безопасная запись в ADAM-6224 */
                    int write_ok = 0;
                    while (!g_stop && !write_ok) {
                        if (modbus_write_register(g_ctx_adam, AO0_REG_ADDR, code) != -1) {
                            g_connection_status = STATUS_OK;
                            write_ok = 1;
                        } else {
                            if (errno == EPIPE || errno == ECONNRESET || 
                                errno == ETIMEDOUT || errno == EBADF || errno == EIO) {
                                
                                g_connection_status = STATUS_ADAM6224;
                                write_connection_status(g_ctx_ctrl);
                                
                                struct timespec ts_start, ts_end; 
                                clock_gettime(CLOCK_MONOTONIC, &ts_start);
                                
                                if (reconnect_adam6224(g_ctx_adam) != 0) {
                                    /* Не удалось переподключиться */
                                    cleanup_resources();
                                    exit(1);  /* Watchdog перезапустит */
                                }
                                
                                clock_gettime(CLOCK_MONOTONIC, &ts_end);
                                double delta = (double)(ts_end.tv_sec - ts_start.tv_sec) * 1000.0 + 
                                              (double)(ts_end.tv_nsec - ts_start.tv_nsec) / 1e6;
                                int d_ms = (int)delta; 
                                if (d_ms > 0) { 
                                    timespec_add_ms(&t_set, d_ms); 
                                    timespec_add_ms(&t0, d_ms); 
                                }
                            } else { 
                                abort_loops = 1; 
                                cycle_success = 0; 
                                break; 
                            }
                        }
                    }
                    
                    if (abort_loops || g_stop) { 
                        cycle_success = 0; 
                        break; 
                    }

                    /* Ожидание стабилизации */
                    struct timespec t_meas = t_set; 
                    timespec_add_ms(&t_meas, phase->settle_ms);
                    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t_meas, NULL);

                    /* Чтение AI */
                    float ai[8]; 
                    for (int i = 0; i < 8; i++) { 
                        unsigned char st; 
                        if (AI_GetFloatValue(g_fd_io, i, &ai[i], &st) != 0) 
                            ai[i] = prev_ai[i]; 
                        else 
                            prev_ai[i] = ai[i]; 
                    }

                    /* Расчёт и запись результатов */
                    float calc[8]; 
                    uint16_t res_regs[16];
                    for (int i = 0; i < 8; i++) {
                        calc[i] = ai[i] * par.ch_k[i] + par.ch_b[i];
                        union { float f; uint32_t u; } conv; 
                        conv.f = calc[i];
                        res_regs[i * 2] = (conv.u >> 16) & 0xFFFF; 
                        res_regs[i * 2 + 1] = conv.u & 0xFFFF;
                        last_calc[i] = calc[i];
                    }
                    
                    if (g_ctx_ctrl) 
                        modbus_write_registers(g_ctx_ctrl, RESULTS_ADDR, 16, res_regs);

                    struct timespec t_now; 
                    clock_gettime(CLOCK_MONOTONIC, &t_now);
                    double t_ms = timespec_to_ms(&t_now) - timespec_to_ms(&t0);
                    
                    /* v35: Запись в CSV БЕЗ fflush в цикле (защита SD-карты) */
                    if (g_csv_file) {
                        fprintf(g_csv_file, "%ld;%d;%d;%.3f;%d;%.3f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;"
                                "%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f\n",
                            cycle + 1, ph + 1, idx, t_ms, iter_mV, code_to_voltage(code),
                            ai[0], ai[1], ai[2], ai[3], ai[4], ai[5], ai[6], ai[7],
                            calc[0], calc[1], calc[2], calc[3], calc[4], calc[5], calc[6], calc[7]);
                        /* fflush убран - буфер сбрасывается в конце фазы */
                    }

                    /* Ограничение частоты вывода (раз в секунду) */
                    time_t now_print = time(NULL);
                    if (now_print > last_print_time) {
                        printf("c=%ld p=%d i=%d mV=%d AI0=%.4f\n", cycle + 1, ph + 1, idx, iter_mV, ai[0]);
                        fflush(stdout);
                        last_print_time = now_print;
                    }

                    last_step_valid = 1;
                    idx++;
                    
                    /* v30: Проверка достижения конечной точки */
                    if (iter_mV == phase->end_mV) {
                        reached_end = 1;
                    } else if (is_single_point) {
                        /* Для случая start == end: одна итерация уже выполнена */
                        reached_end = 1;
                    } else {
                        int next_mV = iter_mV + phase->step_mV;
                        
                        if ((phase->step_mV > 0 && next_mV > phase->end_mV) ||
                            (phase->step_mV < 0 && next_mV < phase->end_mV)) {
                            iter_mV = phase->end_mV;
                        } else {
                            iter_mV = next_mV;
                        }
                    }
                }
                
                if (restart_requested || ctrl_state == CONTROL_STOPPED || abort_loops) { 
                    cycle_success = 0; 
                    break; 
                }

                /* Сохранение снимка фазы */
                if (last_step_valid) {
                    for (int i = 0; i < 8; i++) { 
                        current_cycle_snapshots[ph][i] = last_calc[i]; 
                    }
                }

                /* v33.2: Обработка паузы - снапшот в СЕРЕДИНЕ паузы (Вариант A) */
                if (phase->pause_ms > 0 && last_step_valid) {
                    int half_pause = phase->pause_ms / 2;
                    int remaining_pause = phase->pause_ms - half_pause;
                    
                    /* Ждём первую половину паузы */
                    wait_with_pause(&t_set, half_pause);
                    
                    /* СНАПШОТ в середине паузы */
                    float ai_mid[8]; 
                    for (int i = 0; i < 8; i++) { 
                        unsigned char st; 
                        if (AI_GetFloatValue(g_fd_io, i, &ai_mid[i], &st) != 0) 
                            ai_mid[i] = prev_ai[i]; 
                        else 
                            prev_ai[i] = ai_mid[i]; 
                    }

                    for (int i = 0; i < 8; i++) {
                        float val = ai_mid[i] * par.ch_k[i] + par.ch_b[i];
                        current_cycle_snapshots[ph][i] = val; 
                    }

                    float calc_mid[8]; 
                    uint16_t phase_res_regs[16];
                    for (int i = 0; i < 8; i++) {
                        calc_mid[i] = current_cycle_snapshots[ph][i];
                        union { float f; uint32_t u; } conv; 
                        conv.f = calc_mid[i];
                        phase_res_regs[i * 2] = (conv.u >> 16) & 0xFFFF; 
                        phase_res_regs[i * 2 + 1] = conv.u & 0xFFFF;
                    }
                    
                    if (g_ctx_ctrl) {
                        int addr = PHASE_RESULTS_BASE + (ph * 16);
                        modbus_write_registers(g_ctx_ctrl, addr, 16, phase_res_regs);
                    }

                    struct timespec t_mid_now; 
                    clock_gettime(CLOCK_MONOTONIC, &t_mid_now);
                    double t_mid_ms = timespec_to_ms(&t_mid_now) - timespec_to_ms(&t0);
                    
                    if (g_csv_file) {
                        /* v35: Записываем end_mV вместо 0 */
                        fprintf(g_csv_file, "%ld;%d;%d;%.3f;%d;%.3f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;"
                                "%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f\n",
                            cycle + 1, ph + 1, idx, t_mid_ms, phase->end_mV, code_to_voltage(voltage_to_code((double)phase->end_mV / 1000.0)),
                            ai_mid[0], ai_mid[1], ai_mid[2], ai_mid[3], 
                            ai_mid[4], ai_mid[5], ai_mid[6], ai_mid[7],
                            calc_mid[0], calc_mid[1], calc_mid[2], calc_mid[3], 
                            calc_mid[4], calc_mid[5], calc_mid[6], calc_mid[7]);
                        fflush(g_csv_file);
                    }
                    
                    /* Ждём вторую половину паузы */
                    struct timespec t_after_snap;
                    clock_gettime(CLOCK_MONOTONIC, &t_after_snap);
                    wait_with_pause(&t_after_snap, remaining_pause);
                } else {
                    if (g_csv_file) fflush(g_csv_file);
                }
                
                /* v33: Обновляем параметры итерации после завершения фазы */
                if (g_ctx_ctrl && !g_stop && ctrl_state == CONTROL_RUNNING) {
                    float time_remaining = 0.0f;
                    for (int i = ph + 1; i < par.num_phases; i++) {
                        time_remaining += g_phase_times[i];
                    }
                    write_iteration_status(g_ctx_ctrl, ph + 1, time_remaining);
                }
            }
            
            /* Завершение цикла */
            if (cycle_success && !g_stop && !abort_loops) {
                g_cycle_count++;  /* v33: инкремент счётчика циклов */
                
                if (g_csv_file) { 
                    fflush(g_csv_file);
                    fclose(g_csv_file); 
                    g_csv_file = NULL; 
                }
                rename(FILE_CURRENT, FILE_PREVIOUS);
                
                if (g_log_file) { 
                    fflush(g_log_file); 
                    fclose(g_log_file); 
                    g_log_file = NULL; 
                }
                rename(LOG_CURRENT, LOG_PREVIOUS);
                
                PerformChemistryCalculation(&par, g_ctx_ctrl);
                PerformRatioCalculation(&par, g_ctx_ctrl);  /* v35: Параллельный расчёт */
                WriteResultsLog(&par);  /* v35: Суточный лог результатов */
                update_analog_outputs(g_ctx_adam, &par);
                write_ao_values_to_server(g_ctx_ctrl);
                
                /* v33: Обновляем статус - цикл завершён */
                if (g_ctx_ctrl) {
                    write_iteration_status(g_ctx_ctrl, 0, 0.0f);
                }
            } else {
                if (g_csv_file) { 
                    fflush(g_csv_file);
                    fclose(g_csv_file); 
                    g_csv_file = NULL; 
                }
            }

            load_iter_params(ITER_PARAMS_FILE, &par);
            calc_iteration_times(&par);  /* v33 */
        }
        
        if (restart_requested || ctrl_state == CONTROL_STOPPED) {
            if (ctrl_state == CONTROL_STOPPED) { 
                struct timespec ts = {0, 100000000}; 
                nanosleep(&ts, NULL); 
            }
            continue;
        }
        break;
    }

    cleanup_resources();
    return 0;
}
